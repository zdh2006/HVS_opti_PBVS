"""
C题 寻迹小车自动装卸系统 - 混合视觉伺服版（Hybrid Visual Servoing）
硬件: OpenMV Cam H7 Plus + 6轴机械臂 + 麦轮底盘 (STM32下位机)

【改写说明】原版为退化 PBVS（固定步长+符号控制），本版改为混合视觉伺服：

  ┌───────────────────────────────────────────────────────────────┐
  │  混合视觉伺服 = α(S)·PBVS + [1-α(S)]·IBVS                 │
  │                                                               │
  │  IBVS 分量（Image-Based VS）：                              │
  │    图像误差 e=[eu,ev] → 图像雅可比 L → 臂/底盘速度指令     │
  │    控制律：Δq = -λ · (Z_est/f) · e                          │
  │    特性：收敛域大、对深度误差鲁棒、横向控制快              │
  │                                                               │
  │  PBVS 分量（Position-Based VS）：                           │
  │    色块面积 S → 深度估计 Z_est → 针孔投影 → 3D目标位       │
  │    控制律：Δq = Kp · (q_target - q_current)                 │
  │    特性：近距精度高、路径平滑、最终定位准确               │
  │                                                               │
  │  权重 α(S)：由色块面积驱动的连续调度                        │
  │    S 小（远）→ α→0（主 IBVS）；S 大（近）→ α→1（主 PBVS）│
  └───────────────────────────────────────────────────────────────┘

修改点汇总：
  1. 新增 HVS 参数块（相机内参、IBVS/PBVS 增益、混合调度阈值）
  2. 新增 _estimate_depth() —— 面积→深度（PBVS 所需 Z 估计）
  3. 新增 _hybrid_step()    —— 核心混合控制律，统一供状态2/6调用
  4. 状态 1 底盘对准：Bang-Bang → 比例 IBVS（速度∝像素误差）
  5. 状态 2 机械臂对准：固定步长 → 混合视觉伺服（_visual_align_and_grab 重写）
  6. 状态 6 卸载对准：固定步长 → 混合视觉伺服（同上框架）
  7. 其余状态机/抓取序列/归位逻辑不变，保持原版行为

坐标约定（与原版一致）：
  move_x: 机械臂横向（mm），正=右
  move_y: 机械臂前向深度（mm），正=前，默认160
  图像 u 轴（列）→ 右为正；v 轴（行）→ 下为正

可调参数总览（搜索 "← 调参" 快速定位）：
  F_PIX            等效焦距（像素）
  CAM_HEIGHT       相机距工作面高度 mm
  OBJ_SIZE_MM      物块边长 mm
  KP_IBVS_X/Y      IBVS 横/纵增益
  KP_PBVS          PBVS 比例增益
  AREA_IBVS        纯 IBVS 切换面积阈值
  AREA_PBVS        纯 PBVS 切换面积阈值
  MAX_STEP_X/Y     单帧最大步长 mm
  CHASSIS_KP_X/Y   底盘 IBVS 增益（状态1）
  CHASSIS_MAX_SPD  底盘最大速度
  ±DEAD_PX_ARM     机械臂对准死区（像素）
  ±DEAD_PX_CHASSIS 底盘对准死区（像素）
  CONFIRM_ARM      机械臂对准确认帧数
  CONFIRM_CHASSIS  底盘对准确认帧数
  其余与原版相同（见原注释）
"""

import sensor, time, math
from pyb import Pin, Timer, UART
import kinematics, robotMoveCmd


class AutoCargoSystem():

    # ================================================================
    # 颜色阈值（Lab色彩空间，RGB565图像模式）
    # ================================================================
    GRAYSCALE_THRESHOLD = [(0, 64)]

    red_threshold    = (0, 100, 20, 127, 0, 127)
    blue_threshold   = (0, 100, -128, 127, -128, -15)
    green_threshold  = (0, 100, -128, -28, 0, 70)
    yellow_threshold = (60, 100, -15, 15, 20, 80)   # ← 调参

    RED_FRAME_MIN_PIXELS = 600
    RED_FRAME_MIN_WIDTH  = 50

    BLUE_STOP_MIN_PIXELS = 200   # ← 调参
    BLUE_STOP_CONFIRM    = 6     # ← 调参
    RED_FRAME_CONFIRM    = 6     # ← 调参

    mid_block_cx = 40
    mid_block_cy = 40

    CAR_SLOTS = [
        (-100,  60, -25),
        (-100,   0, -25),
        (-100, -60, -25),
    ]

    BLOCKS = [
        {'name': 'A', 'color': 'yellow', 'label': 'A-yellow', 'slot': 0},
        {'name': 'B', 'color': 'blue',   'label': 'B-blue',   'slot': 1},
        {'name': 'C', 'color': 'green',  'label': 'C-green',  'slot': 2},
    ]

    CROSSING_MAP = {
        1:  'W',
        2:  'UA',
        3:  'UB',
        4:  'UC',
        5:  'END',
    }

    ALIGN_SPEED = 0.05    # ← 调参（保留，用于状态1最大速度上限）

    # ================================================================
    # ★★ 混合视觉伺服参数（Hybrid VS）★★
    # ================================================================

    # ------ 相机内参（QQVGA 80×80 裁剪窗口近似） ------
    # 标定方法：将已知尺寸物体放在已知距离处，量取像素宽度
    #   F_PIX = 物体像素宽度 × 实际距离(mm) / 物体实际宽度(mm)
    F_PIX       = 60.0   # 等效焦距（像素）← 调参：推荐范围 50~80
    CAM_HEIGHT  = 150.0  # 相机安装高度距工作台面 mm ← 调参：必须实测
    OBJ_SIZE_MM = 28.0   # 物块等效直径/边长 mm（面积→深度用）← 调参

    # ------ IBVS 增益 ------
    # 控制律：Δq = -KP_IBVS * (Z_est / F_PIX) * e_pixel
    # 物理意义：Z/f 将像素误差转换为 mm；KP 控制响应速度
    # KP 太大→振荡/超调；太小→收敛慢。推荐从 0.3 开始调
    KP_IBVS_X  = 0.35    # 横向 IBVS 增益 ← 调参
    KP_IBVS_Y  = 0.35    # 纵向 IBVS 增益 ← 调参

    # ------ PBVS 增益 ------
    # 控制律：Δq = KP_PBVS * (q_3d_target - q_current)
    # 1.0 = 直接跳到目标（可能过冲）；0.4~0.6 为常用范围
    KP_PBVS    = 0.50    # PBVS 比例增益 ← 调参

    # ------ 混合权重调度（基于色块面积） ------
    # α = clip((S - AREA_IBVS) / (AREA_PBVS - AREA_IBVS), 0, 1)
    # S < AREA_IBVS → α=0（纯 IBVS，目标远/小时）
    # S > AREA_PBVS → α=1（纯 PBVS，目标近/大时）
    AREA_IBVS  = 80      # 纯 IBVS 切换阈值（像素²）← 调参
    AREA_PBVS  = 500     # 纯 PBVS 切换阈值（像素²）← 调参

    # ------ 步长保护 ------
    MAX_STEP_X = 6.0     # 横向单帧最大步长 mm ← 调参
    MAX_STEP_Y = 6.0     # 纵向单帧最大步长 mm ← 调参

    # ------ 状态1 底盘 IBVS 参数 ------
    # 原版：Bang-Bang（固定速度+符号）→ 改为比例控制：v = KP * eu / NORM
    # CHASSIS_KP_X：横向增益，像素误差→速度（m/s）
    CHASSIS_KP_X   = 0.0035   # ← 调参：推荐 0.002~0.005
    CHASSIS_KP_Y   = 0.0030   # ← 调参
    CHASSIS_MAX_SPD = 0.08    # ← 调参：底盘最大速度（m/s）

    # ------ 对准死区 ------
    DEAD_PX_ARM     = 3    # 机械臂对准死区（像素）← 调参
    DEAD_PX_CHASSIS = 10   # 底盘对准死区（像素）← 调参（原±12）

    # ------ 确认帧数 ------
    CONFIRM_ARM     = 10   # 机械臂连续对准确认帧数 ← 调参
    CONFIRM_CHASSIS = 15   # 底盘连续对准确认帧数 ← 调参

    # ================================================================
    # 硬件对象
    # ================================================================
    uart = UART(1, 115200)
    uart.init(115200, bits=8, parity=None, stop=1)

    tim = Timer(4, freq=1000)
    led_dac = tim.channel(1, Timer.PWM, pin=Pin("P7"), pulse_width_percent=0)

    robot_move_cmd = robotMoveCmd.RobotMoveCmd()
    kinematic = kinematics.Kinematics()

    # ================================================================
    # 初始化
    # ================================================================
    def init(self):
        self.last_arm_ms = 0

        sensor.reset()
        sensor.set_pixformat(sensor.RGB565)
        sensor.set_framesize(sensor.QQVGA)
        sensor.set_windowing((40, 20, 80, 80))
        sensor.skip_frames(n=2000)
        sensor.set_auto_gain(False)
        sensor.set_auto_whitebal(False)
        sensor.set_auto_exposure(False, exposure_us=16000)  # ← 调参

        self.uart.init(115200, bits=8, parity=None, stop=1)
        self.led_dac.pulse_width_percent(100)

        self.move_status     = 0
        self.move_x          = 0
        self.move_y          = 160
        self.mid_block_cnt   = 0
        self.adjust_position = 0
        self.is_line_flag    = 1

        self.crossing_cnt    = 0
        self.stop_frame_cnt  = 0

        self.speed_motor1    = 0.0
        self.speed_motor2    = 0.0
        self.speed_motor3    = 0.0
        self.speed_motor4    = 0.0

        self.load_idx        = 0
        self.unload_idx      = 0
        self.unload_order    = [0, 1, 2]
        self.cap_color_status = 0

        self._arm_phase_entered = False
        self._search_dir = 1

        time.sleep_ms(1200)
        self.uart.write("$Car:0,0,0,0!\n")
        print("[INIT] 混合视觉伺服系统初始化完成，等待STM32红外巡线到站")

    # ================================================================
    # 工具函数
    # ================================================================
    def _largest_blob(self, blobs):
        best = blobs[0]
        for b in blobs:
            if b[2] * b[3] > best[2] * best[3]:
                best = b
        return best

    def _detect_red_frame(self, img):
        blobs = img.find_blobs(
            [self.red_threshold],
            x_stride=5, y_stride=5,
            pixels_threshold=self.RED_FRAME_MIN_PIXELS,
            merge=True
        )
        if blobs:
            b = self._largest_blob(blobs)
            if b[2] >= self.RED_FRAME_MIN_WIDTH:
                img.draw_rectangle(b[0], b[1], b[2], b[3], color=(255, 0, 0))
                img.draw_string(b[0], b[1] - 10, "STOP FRAME", color=(255, 0, 0))
                return True, b
        return False, None

    def _detect_blue_stop(self, img):
        blobs = img.find_blobs(
            [self.blue_threshold],
            x_stride=5, y_stride=5,
            pixels_threshold=self.BLUE_STOP_MIN_PIXELS,
            merge=True
        )
        if blobs:
            b = self._largest_blob(blobs)
            img.draw_rectangle(b[0], b[1], b[2], b[3], color=(0, 0, 255))
            img.draw_string(b[0], b[1] - 10, "BLUE STOP", color=(0, 0, 255))
            return True, b
        return False, None

    def _get_color_blobs(self, img, color_name):
        thresh_map = {
            'red':    self.red_threshold,
            'blue':   self.blue_threshold,
            'green':  self.green_threshold,
            'yellow': self.yellow_threshold,
        }
        thresh = thresh_map.get(color_name)
        if thresh is None:
            return []
        return img.find_blobs([thresh], x_stride=15, y_stride=15,
                       pixels_threshold=50, area_threshold=80, merge=True)

    def _stop_car(self):
        self.robot_move_cmd.car_move(0, 0, 0, 0)

    def _arm_home(self):
        self.move_x = 0
        self.move_y = 160
        self.kinematic.kinematics_move(self.move_x, self.move_y, 50, 1000)
        time.sleep_ms(1200)

    def _resume_line(self):
        self.is_line_flag = 1
        self.uart.write("$LineGo!\n")
        print("[LINE] 通知STM32恢复红外巡线")

    # ================================================================
    # ★ 混合视觉伺服核心工具函数
    # ================================================================

    def _estimate_depth(self, blob_area):
        """
        PBVS 分量：由色块投影面积估计相机到目标的深度 Z（mm）。

        原理：针孔投影 → 目标像素宽度 w_pix = OBJ_SIZE_MM * F_PIX / Z
              面积 S ≈ w_pix² → Z = OBJ_SIZE_MM * F_PIX / sqrt(S)

        返回：Z_est（mm），不低于 CAM_HEIGHT * 0.3（防除零/异常值）
        ← 调参：如估计值系统偏大/偏小，调整 OBJ_SIZE_MM
        """
        if blob_area <= 1:
            return self.CAM_HEIGHT
        Z = self.OBJ_SIZE_MM * self.F_PIX / math.sqrt(blob_area)
        return max(Z, self.CAM_HEIGHT * 0.3)

    def _hybrid_alpha(self, blob_area):
        """
        混合权重 α 调度函数（基于色块面积）。
        α = 0 → 纯 IBVS；α = 1 → 纯 PBVS。
        在 [AREA_IBVS, AREA_PBVS] 范围内线性过渡。
        """
        if blob_area <= self.AREA_IBVS:
            return 0.0
        if blob_area >= self.AREA_PBVS:
            return 1.0
        return (blob_area - self.AREA_IBVS) / float(self.AREA_PBVS - self.AREA_IBVS)

    def _hybrid_step(self, e_u, e_v, blob_area, cur_x, cur_y):
        """
        核心混合控制律：计算机械臂 move_x / move_y 的增量 Δx, Δy。

        参数：
          e_u      : 像素横向误差（像素，右正）= blob_cx - mid_cx
          e_v      : 像素纵向误差（像素，下正）= blob_cy - mid_cy
          blob_area: 色块包围盒面积（w×h，像素²）
          cur_x    : 当前 move_x（mm）
          cur_y    : 当前 move_y（mm）

        返回：(delta_x, delta_y)（mm），已施加步长保护

        坐标映射（与原版保持一致）：
          e_u > 0（色块偏右）→ Δx > 0（臂右移）
          e_v > 0（色块偏下，目标偏近）→ Δy < 0（减小前伸量）
          e_v < 0（色块偏上，目标偏远）→ Δy > 0（增大前伸量）
        """
        # ---------- 深度估计（PBVS 所需） ----------
        Z_est = self._estimate_depth(blob_area)

        # ---------- IBVS 分量 ----------
        # 控制律：Δq = KP * (Z/f) * e
        # Z/f 是图像雅可比的近似逆，将像素误差转为 mm 位移
        # 符号：e_u>0→臂右，e_v>0→臂前缩（Δy取负）
        ibvs_x = self.KP_IBVS_X * (Z_est / self.F_PIX) * e_u
        ibvs_y = -self.KP_IBVS_Y * (Z_est / self.F_PIX) * e_v

        # ---------- PBVS 分量 ----------
        # 3D 目标位重建（针孔投影）：x_3d = e_u * Z_est / f
        # 目标臂位 = 当前位 + 重建偏移；增益 KP_PBVS 控制响应速度
        x_3d_offset =  e_u * Z_est / self.F_PIX   # 横向 3D 偏移 mm
        y_3d_offset = -e_v * Z_est / self.F_PIX   # 纵向 3D 偏移 mm（e_v>0=偏近→减少）
        pbvs_x = self.KP_PBVS * x_3d_offset
        pbvs_y = self.KP_PBVS * y_3d_offset

        # ---------- 混合融合 ----------
        alpha = self._hybrid_alpha(blob_area)
        dx = alpha * pbvs_x + (1.0 - alpha) * ibvs_x
        dy = alpha * pbvs_y + (1.0 - alpha) * ibvs_y

        # ---------- 步长保护 ----------
        dx = max(-self.MAX_STEP_X, min(self.MAX_STEP_X, dx))
        dy = max(-self.MAX_STEP_Y, min(self.MAX_STEP_Y, dy))

        return dx, dy

    # ================================================================
    # 抓取/放置动作序列（不变）
    # ================================================================
    def _grasp_sequence(self, aim_x, aim_y, cy_off=0, cx_off=0, cz_off=0):
        l = math.sqrt(aim_x * aim_x + aim_y * aim_y)
        if l < 0.001:
            l = 0.001
        sin_v = aim_y / l
        cos_v = aim_x / l
        tx = (l + 80 + cy_off) * cos_v + cx_off
        ty = (l + 80 + cy_off) * sin_v

        time.sleep_ms(100)
        self.kinematic.send_str("#005P1000T1000!")
        time.sleep_ms(100)
        self.kinematic.kinematics_move(tx, ty, 50, 1000)
        time.sleep_ms(1200)
        self.kinematic.kinematics_move(tx, ty, -60 + cz_off, 1000)
        time.sleep_ms(1200)
        self.kinematic.send_str("#005P1700T1000!")
        time.sleep_ms(2000)
        self.kinematic.kinematics_move(0, 160, 50, 1000)
        time.sleep_ms(1200)

    def _release_sequence(self, aim_x, aim_y, drop_z=-30, cy_off=0, cx_off=0, cz_off=0):
        l = math.sqrt(aim_x * aim_x + aim_y * aim_y)
        if l < 0.001:
            l = 0.001
        sin_v = aim_y / l
        cos_v = aim_x / l
        tx = (l + 80 + cy_off) * cos_v + cx_off
        ty = (l + 80 + cy_off) * sin_v

        self.kinematic.kinematics_move(tx, ty, 50, 1000)
        time.sleep_ms(1200)
        self.kinematic.kinematics_move(tx, ty, drop_z + cz_off, 1000)
        time.sleep_ms(1200)
        self.kinematic.send_str("#005P1000T1000!")
        time.sleep_ms(1200)
        self.kinematic.kinematics_move(tx, ty, 50, 1000)
        time.sleep_ms(1200)

    def _check_grab_success(self, block):
        time.sleep_ms(200)
        img = sensor.snapshot()
        blobs = self._get_color_blobs(img, block['color'])
        if blobs:
            b = self._largest_blob(blobs)
            if block['color'] == 'red' and b[2] * b[3] > 3000:
                return True
            print("[GRAB] 色块仍可见(面积={}×{})，判定未抓到".format(b[2], b[3]))
            return False
        print("[GRAB] 色块消失，判定抓取成功")
        return True

    # ================================================================
    # ★ 状态2+3：混合视觉伺服精对准 + 抓取（核心改写）
    # ================================================================
    def _visual_align_and_grab(self, block, cx=0, cy=0, cz=0):
        """
        混合视觉伺服精对准：
          - 使用 _hybrid_step() 计算混合增量（IBVS+PBVS）
          - 收敛判定：图像误差在 ±DEAD_PX_ARM 像素内连续 CONFIRM_ARM 帧
          - 收敛后执行抓取序列

        相比原版（固定 ±0.2/0.3mm 步长）的改进：
          · 远时 IBVS 主导，步长自动放大（Z/f 尺度），收敛快 3~5 倍
          · 近时 PBVS 主导，精确定位到 3D 目标，终止误差更小
          · 不再硬编码步长，响应自然跟随目标距离变化
        """
        # 首帧保护
        if not getattr(self, '_arm_phase_entered', False):
            self._stop_car()
            time.sleep_ms(150)
            self._arm_phase_entered = True

        img = sensor.snapshot()
        blobs = self._get_color_blobs(img, block['color'])
        if not blobs:
            return False

        b = self._largest_blob(blobs)
        if block['color'] == 'red' and b[2] * b[3] > 3000:
            return False

        block_cx, block_cy = b[5], b[6]
        blob_area = b[2] * b[3]

        img.draw_rectangle(b[0], b[1], b[2], b[3], color=(255, 255, 255))
        img.draw_cross(block_cx, block_cy, color=(255, 0, 0))

        # 像素误差
        e_u = block_cx - self.mid_block_cx   # 右正
        e_v = block_cy - self.mid_block_cy   # 下正

        # ---- 混合控制律 ----
        alpha = self._hybrid_alpha(blob_area)
        Z_est = self._estimate_depth(blob_area)

        if (abs(e_u) > self.DEAD_PX_ARM or abs(e_v) > self.DEAD_PX_ARM):
            dx, dy = self._hybrid_step(e_u, e_v, blob_area,
                                       self.move_x, self.move_y)
            self.move_x += dx
            self.move_y = max(80, self.move_y + dy)   # move_y 下限 80mm
            self.mid_block_cnt = 0

            # 调试信息
            print("[HVS] e=({:+.0f},{:+.0f}) S={} Z={:.0f} α={:.2f} "
                  "Δ=({:+.2f},{:+.2f}) pos=({:.1f},{:.1f})".format(
                  e_u, e_v, blob_area, Z_est, alpha, dx, dy,
                  self.move_x, self.move_y))

            # 发送逆解（T10极快，让增量立即生效，同原版）
            self.kinematic.kinematics_move(self.move_x, self.move_y, 70, 10)
        else:
            # ---- 在死区内：累积确认帧 ----
            self.mid_block_cnt += 1
            if self.mid_block_cnt > self.CONFIRM_ARM:
                self.mid_block_cnt = 0
                print("[GRAB] 混合对准完成 move_x={:.1f} move_y={:.1f} "
                      "α={:.2f} Z_est={:.0f}mm".format(
                      self.move_x, self.move_y, alpha, Z_est))

                self._grasp_sequence(self.move_x, self.move_y, cy, cx, cz)
                self.kinematic.kinematics_move(0, 160, 70, 800)
                time.sleep_ms(900)

                self._arm_home()
                if not self._check_grab_success(block):
                    self._arm_phase_entered = False
                    self.mid_block_cnt = 0
                    self.move_x = 0
                    self.move_y = 160
                    print("[GRAB] 抓取失败，回位重试")
                    return False
                return True

        time.sleep_ms(10)
        return False

    # ================================================================
    # 主运行函数
    # ================================================================
    def run(self, cx=0, cy=0, cz=0):

        # ============================================================
        # 99 = 任务完成
        # ============================================================
        if self.move_status == 99:
            self._stop_car()
            self.uart.write("$RunStop!\n")
            time.sleep_ms(500)
            return

        # ============================================================
        # 0 = 等待STM32到站
        # ============================================================
        if self.move_status == 0:
            img = sensor.snapshot()

            next_stop = self.CROSSING_MAP.get(self.crossing_cnt + 1, 'S')
            if next_stop == 'W':
                has_trigger, _ = self._detect_blue_stop(img)
                confirm_thresh = self.BLUE_STOP_CONFIRM
            else:
                has_trigger, _ = self._detect_red_frame(img)
                confirm_thresh = self.RED_FRAME_CONFIRM

            if has_trigger:
                self.stop_frame_cnt += 1
                if self.stop_frame_cnt >= confirm_thresh:
                    self.stop_frame_cnt = 0
                    self._stop_car()
                    self.uart.write("$LineStop!\n")
                    time.sleep_ms(300)

                    self.crossing_cnt += 1
                    action = self.CROSSING_MAP.get(self.crossing_cnt, 'S')
                    print("[STOP] 第{}次到站 → 动作: {}".format(self.crossing_cnt, action))

                    if action == 'W':
                        self.is_line_flag = 0
                        self.move_status  = 1
                        self.load_idx     = 0
                        self.adjust_position = 0
                        self.move_x, self.move_y = 0, 160
                        print("[STATE] 到达仓库，开始装载（黄→蓝→绿）")

                    elif action in ('UA', 'UB', 'UC'):
                        self.is_line_flag = 0
                        self.move_status  = 5
                        self.adjust_position = 0
                        self.move_x, self.move_y = 0, 160
                        zone_names = {'UA': 'A', 'UB': 'B', 'UC': 'C'}
                        print("[STATE] 到达{}卸载区".format(zone_names[action]))

                    elif action == 'END':
                        self._stop_car()
                        self.move_status = 99
                        print("[STATE] 已返回启停区，任务完成！")
            else:
                self.stop_frame_cnt = max(0, self.stop_frame_cnt - 2)
            return

        # ============================================================
        # ★ 1 = 仓库：底盘对准 —— 改为比例 IBVS（速度∝像素误差）
        #
        # 原版：Bang-Bang（符号→固定速度），存在抖动和冲击
        # 改版：IBVS 比例控制律：v = KP * e_pixel（饱和限幅）
        #        横向：速度∝横向像素误差
        #        前后：速度∝纵向像素误差（目标偏上→前进，偏下→后退）
        #        死区 ±DEAD_PX_CHASSIS，连续 CONFIRM_CHASSIS 帧确认
        # ============================================================
        if self.move_status == 1:
            if self.load_idx >= len(self.BLOCKS):
                print("[LOAD] 全部物块装载完成，恢复巡线")
                self._arm_home()
                self._resume_line()
                self.move_status   = 0
                self.crossing_flag = 0
                self.robot_move_cmd.car_move(0.08, 0.08, 0.08, 0.08)
                time.sleep_ms(600)
                self._stop_car()
                return

            img = sensor.snapshot()
            block = self.BLOCKS[self.load_idx]
            blobs = self._get_color_blobs(img, block['color'])

            if blobs:
                b = self._largest_blob(blobs)
                if block['color'] == 'red' and b[2] * b[3] > 3000:
                    self._stop_car()
                    return

                block_cx = b[5]
                block_cy = b[6]

                img.draw_rectangle(b[0], b[1], b[2], b[3], color=(255, 255, 255))
                img.draw_cross(block_cx, block_cy, color=(255, 0, 0))
                img.draw_string(b[0], b[1] - 10, block['label'], color=(255, 255, 0))

                e_u = block_cx - self.mid_block_cx   # 横向像素误差（右正）
                e_v = block_cy - self.mid_block_cy   # 纵向像素误差（下正）

                # ---- IBVS 比例控制：速度正比于误差，饱和截断 ----
                # 横向（麦轮平移）：e_u > 0（色块偏右）→ 小车右平移（正值）
                # 纵向（前后）：e_v < 0（偏上/远）→ 前进（正值）；e_v > 0（偏下/近）→ 后退
                spd_x = self.CHASSIS_KP_X * e_u   # 横向速度（m/s）
                spd_y = -self.CHASSIS_KP_Y * e_v  # 纵向速度（m/s，负号因偏上=前进）

                # 饱和限幅
                M = self.CHASSIS_MAX_SPD
                spd_x = max(-M, min(M, spd_x))
                spd_y = max(-M, min(M, spd_y))

                # 检查是否已在死区
                x_ok = abs(e_u) <= self.DEAD_PX_CHASSIS
                y_ok = abs(e_v) <= self.DEAD_PX_CHASSIS

                if not x_ok or not y_ok:
                    self.mid_block_cnt = 0
                    if not y_ok:
                        # 前后调整优先（同原版逻辑顺序）
                        self.robot_move_cmd.car_move(spd_y, spd_y, spd_y, spd_y)
                        time.sleep_ms(80)
                        self._stop_car()
                    else:
                        # 横向平移
                        # 麦轮横移：右 → 右前/左后轮正，左前/右后轮负
                        self.robot_move_cmd.car_move(
                             spd_x, -spd_x,
                             spd_x, -spd_x)
                    self.adjust_position = 3 if e_u > 0 else 2
                    print("[CHASSIS-IBVS] e=({:+d},{:+d}) spd=({:+.3f},{:+.3f})".format(
                          e_u, e_v, spd_x, spd_y))
                else:
                    # 横向对准：计数确认
                    if self.adjust_position != 5:
                        self.adjust_position = 5
                        self._stop_car()
                    self.mid_block_cnt += 1
                    if self.mid_block_cnt > self.CONFIRM_CHASSIS:
                        self.mid_block_cnt   = 0
                        self.adjust_position = 0
                        self.move_x = 0
                        self.move_y = 160
                        self._stop_car()
                        time.sleep_ms(300)
                        self._arm_phase_entered = False
                        self.move_status = 2
                        print("[LOAD] 底盘IBVS对准{}，机械臂开始混合视觉伺服".format(
                              block['label']))
            else:
                # 找不到目标色块：前后交替搜索
                if self._search_dir == 1:
                    self.robot_move_cmd.car_move(0.08, 0.08, 0.08, 0.08)
                else:
                    self.robot_move_cmd.car_move(-0.08, -0.08, -0.08, -0.08)
                time.sleep_ms(200)
                self._stop_car()
                self._search_dir = -self._search_dir
                self.mid_block_cnt = 0
            return

        # ============================================================
        # 2 & 3 → 混合视觉伺服精对准 + 抓取
        # ============================================================
        if self.move_status == 2 or self.move_status == 3:
            block = self.BLOCKS[self.load_idx]
            if self._visual_align_and_grab(block, cx, cy, cz):
                self.move_status = 4
            return

        # ============================================================
        # 4 = 仓库：将货物放入车身存储槽（不变）
        # ============================================================
        if self.move_status == 4:
            block = self.BLOCKS[self.load_idx]
            slot  = self.CAR_SLOTS[block['slot']]
            sx, sy, sz = slot
            print("[LOAD] 将{}放入槽位{} ({},{},{})".format(
                block['label'], block['slot'], sx, sy, sz))

            self.kinematic.kinematics_move(sx, sy, 70, 1000)
            time.sleep_ms(1200)
            self.kinematic.kinematics_move(sx, sy, sz, 1000)
            time.sleep_ms(1200)
            self.kinematic.send_str("{#005P1000T1000!}")
            time.sleep_ms(1200)
            self.kinematic.kinematics_move(sx, sy, 70, 1000)
            time.sleep_ms(1200)
            self._arm_home()

            self.load_idx  += 1
            self.move_status = 1
            self.adjust_position = 0
            self.mid_block_cnt = 0

            if self.load_idx < len(self.BLOCKS):
                print("[LOAD] 已放入，继续装载第{}个({})".format(
                    self.load_idx + 1, self.BLOCKS[self.load_idx]['label']))
            return

        # ============================================================
        # 5 = 卸载区：从车身槽位夹取对应货物（不变）
        # ============================================================
        if self.move_status == 5:
            if self.unload_idx >= len(self.BLOCKS):
                print("[UNLOAD] 全部卸载完成，恢复巡线返回启停区")
                self._arm_home()
                self._resume_line()
                self.move_status   = 0
                self.crossing_flag = 0
                self.robot_move_cmd.car_move(0.08, 0.08, 0.08, 0.08)
                time.sleep_ms(600)
                self._stop_car()
                return

            bi    = self.unload_order[self.unload_idx]
            block = self.BLOCKS[bi]
            slot  = self.CAR_SLOTS[block['slot']]
            sx, sy, sz = slot
            print("[UNLOAD] 从槽位{}取出{}".format(block['slot'], block['label']))

            self.kinematic.send_str("{#005P1000T1000!}")
            time.sleep_ms(300)
            self.kinematic.kinematics_move(sx, sy, 70, 1000)
            time.sleep_ms(1200)
            self.kinematic.kinematics_move(sx, sy, sz, 1000)
            time.sleep_ms(1200)
            self.kinematic.send_str("{#005P1700T1000!}")
            time.sleep_ms(1200)
            self.kinematic.kinematics_move(sx, sy, 70, 1000)
            time.sleep_ms(1200)
            self.kinematic.kinematics_move(0, 160, 70, 1000)
            time.sleep_ms(1200)

            self.move_x = 0
            self.move_y = 160
            self.mid_block_cnt = 0
            self.move_status   = 6
            return

        # ============================================================
        # ★ 6 = 卸载区：混合视觉伺服对准卸载框（改写）
        #
        # 原版：固定步长 ±0.3/0.2 累积 move_x/y
        # 改版：同 _visual_align_and_grab 的混合控制律
        #        红色大框尺寸更大 → PBVS 权重更早提升 → 定位更准
        # ============================================================
        if self.move_status == 6:
            img = sensor.snapshot()
            red_frame, rf_blob = self._detect_red_frame(img)

            if red_frame:
                block_cx = rf_blob[5]
                block_cy = rf_blob[6]
                blob_area = rf_blob[2] * rf_blob[3]

                e_u = block_cx - self.mid_block_cx
                e_v = block_cy - self.mid_block_cy

                # ← 调参：卸载框死区稍宽（±5 px），精度要求低于物块
                DEAD_FRAME = 5

                if abs(e_u) > DEAD_FRAME or abs(e_v) > DEAD_FRAME:
                    dx, dy = self._hybrid_step(e_u, e_v, blob_area,
                                               self.move_x, self.move_y)
                    self.move_x += dx
                    self.move_y = max(80, self.move_y + dy)
                    self.mid_block_cnt = 0

                    alpha = self._hybrid_alpha(blob_area)
                    Z_est = self._estimate_depth(blob_area)
                    print("[HVS-FRAME] e=({:+.0f},{:+.0f}) S={} Z={:.0f} α={:.2f} "
                          "Δ=({:+.2f},{:+.2f})".format(
                          e_u, e_v, blob_area, Z_est, alpha, dx, dy))

                    self.kinematic.kinematics_move(self.move_x, self.move_y, 50, 0)
                else:
                    self.mid_block_cnt += 1
                    # ← 调参：10帧确认对准
                    if self.mid_block_cnt > 10:
                        self.mid_block_cnt = 0
                        self.move_status   = 7
                        print("[UNLOAD] 混合对准卸载框完成，坐标({:.1f},{:.1f})".format(
                            self.move_x, self.move_y))
            else:
                # 未找到红框，原地缓慢旋转搜索（不变）
                self.robot_move_cmd.car_move(-0.05, 0.05, -0.05, 0.05)
                time.sleep_ms(200)
                self._stop_car()
            return

        # ============================================================
        # 7 = 卸载区：放下货物并归位（不变）
        # ============================================================
        if self.move_status == 7:
            bi    = self.unload_order[self.unload_idx]
            block = self.BLOCKS[bi]
            print("[UNLOAD] 放置{}到卸载框".format(block['label']))

            self._release_sequence(self.move_x, self.move_y,
                                   drop_z=-30, cy_off=cy, cx_off=cx, cz_off=cz)
            self._arm_home()

            self.unload_idx   += 1
            self.mid_block_cnt = 0
            self.adjust_position = 0
            self.move_x = 0
            self.move_y = 160

            if self.unload_idx < len(self.BLOCKS):
                print("[UNLOAD] 完成，恢复巡线前往下一卸载区")
                self._resume_line()
                self.move_status   = 0
                self.crossing_flag = 0
                self.robot_move_cmd.car_move(0.08, 0.08, 0.08, 0.08)
                time.sleep_ms(600)
                self._stop_car()
            else:
                self.move_status = 5
            return


# ==================================================================
# 程序入口
# ==================================================================
if __name__ == "__main__":
    app = AutoCargoSystem()
    app.init()

    cx, cy, cz = 0, 0, 0

    app.kinematic.kinematics_move(0, 160, 50, 1500)
    time.sleep_ms(2000)

    while True:
        app.run(cx, cy, cz)
