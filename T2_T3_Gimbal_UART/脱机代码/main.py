# 庐山派 Lite-K230D  二自由度云台 —— 串口控制 + 红色识别自动跟随
#
# 串口（串口2，115200，8N1，每条指令必须以回车/换行结尾）：
#   A            进入自动跟随（看红色物体）
#   M            回到手动模式
#   P120         手动：水平到 120
#   T60          手动：俯仰到 60
#   90,45 / A90,45  手动：同时设置
#   C            回中
#   Q            查询当前角度
#   S            保存一张照片到 TF 卡 /sdcard/snap.jpg（调阈值用）
#   回复：OK P=xx T=xx   /   ERR   /   AUTO  /  MANUAL
#
# 2026-12-16 修改：去掉 print()，全部走串口2，避免 USB 串口未连接时卡死；加异常保护
# 2026-12-17 修改：加安装方向补偿 PAN_OFFSET / TILT_OFFSET
# 2026-12-18 修改：加摄像头红色识别 + 自动跟随；保留手动串口指令

import time
from machine import FPIOA, PWM, UART
from media.sensor import *
from media.display import *
from media.media import *

# ================= 引脚配置 =================
PAN_GPIO,  PAN_CH  = 59, 5    # 水平舵机：排针第 33 脚 GPIO59 -> PWM5
TILT_GPIO, TILT_CH = 60, 0    # 俯仰舵机：排针第 35 脚 GPIO60 -> PWM0
TX_GPIO,   RX_GPIO = 11, 12   # 串口2：GH1.25 座子
BAUD = 115200

# ================= 角度限位（防止支架撞到）=================
PAN_MIN,  PAN_MAX  = 10, 110     # 加 +62 补偿后，110 已到舵机 180 上限
TILT_MIN, TILT_MAX = 90, 160     # 加 -90 补偿后，90 已到舵机 0 下限
CENTER = 90

# ================= 安装方向补偿 =================
# 从舵机三根线引出那一侧看：水平共逆时针 62°，竖直共顺时针 90°
PAN_OFFSET  = 62
TILT_OFFSET = -90

# ================= 摄像头 =================
CAM_W, CAM_H = 320, 240                      # 降低分辨率，处理更快
SENSOR_ID = 2                                # CSI2 默认摄像头（GC2093）

# LAB 红色阈值： (L_min, L_max, A_min, A_max, B_min, B_max)
# 根据 2026-12-18 拍摄的 snap.jpg 实测标定：
#   红色区域: L 23~76, A 13~63, B -2~36
#   非红像素 A 的 99% 分位只有 22，所以 A_min 取 25 能把背景排除
RED_THRESHOLD = [(20, 90, 25, 80, -10, 45)]
BLOB_MIN = 150                               # 小于这个面积(像素)的色块忽略

# ================= 跟随参数 =================
TRACK_KP   = 0.06      # 比例：像素误差 -> 角度
TRACK_DEAD = 10        # 死区：误差小于这个像素数就不动
TRACK_STEP = 3.0       # 每帧最多转多少度
PAN_SIGN   = -1        # 方向：实测左右追反了，改成 -1
TILT_SIGN  = -1        # 方向：实测上下追反了，改成 -1

# ================= 引脚复用 & 串口 =================
fpioa = FPIOA()
fpioa.set_function(PAN_GPIO,  getattr(FPIOA, "PWM%d" % PAN_CH))
fpioa.set_function(TILT_GPIO, getattr(FPIOA, "PWM%d" % TILT_CH))
fpioa.set_function(TX_GPIO, FPIOA.UART2_TXD)
fpioa.set_function(RX_GPIO, FPIOA.UART2_RXD)

uart = UART(UART.UART2, baudrate=BAUD)


# ================= 舵机 PWM =================
def to_us(deg):
    """角度 -> 脉宽：0°=500us，180°=2500us"""
    return 500 + deg * 2000 / 180


def pwm_open(ch):
    try:
        return PWM(ch, freq=50, duty_u16=int(to_us(CENTER) * 65535 / 20000))  # 新固件
    except TypeError:
        return PWM(ch, 50, to_us(CENTER) / 200, enable=True)                   # 旧固件


def pwm_write(p, deg):
    us = to_us(deg)
    try:
        p.duty_u16(int(us * 65535 / 20000))
    except AttributeError:
        p.duty(us / 200)


pwm_pan  = pwm_open(PAN_CH)
pwm_tilt = pwm_open(TILT_CH)
pan, tilt = CENTER, CENTER


def clamp(v, lo, hi):
    return lo if v < lo else hi if v > hi else v


def set_angle(p, t):
    """设置角度（自动限位 + 安装补偿）"""
    global pan, tilt
    pan  = clamp(p, PAN_MIN,  PAN_MAX)
    tilt = clamp(t, TILT_MIN, TILT_MAX)
    pwm_write(pwm_pan,  clamp(pan  + PAN_OFFSET,   0, 180))
    pwm_write(pwm_tilt, clamp(tilt + TILT_OFFSET,  0, 180))


# ================= 状态 =================
MODE   = "A"        # "A" = 自动跟随, "M" = 手动
SAVE   = False      # 收到 S 指令后保存一张图
last_report = 0
last_blob = None    # 最近一次识别到的色块: (cx, cy, w, h, area)


# ================= 指令解析 =================
def handle(cmd):
    global MODE, SAVE
    c = cmd[0].lower()

    if c == "a" and len(cmd) == 1:          # A -> 自动模式
        MODE = "A"
        uart.write("AUTO\r\n")
        return
    if c == "m":                            # M -> 手动模式
        MODE = "M"
        uart.write("MANUAL\r\n")
        return
    if c == "s":                            # 保存一张图
        SAVE = True
        return

    MODE = "M"                              # 其它位置指令都当手动
    try:
        if   c == "c": p, t = CENTER, CENTER
        elif c == "q": p, t = pan, tilt
        elif c == "p": p, t = float(cmd[1:]), tilt
        elif c == "t": p, t = pan, float(cmd[1:])
        else:
            if c == "a":
                cmd = cmd[1:]
            a, b = cmd.split(",")
            p, t = float(a), float(b)
    except ValueError:
        uart.write("ERR\r\n")
        return
    set_angle(p, t)
    uart.write("OK P=%d T=%d\r\n" % (pan, tilt))


# ================= 摄像头启动 =================
cam_ok = False
sensor = None
try:
    sensor = Sensor(id=SENSOR_ID)
    sensor.reset()
    sensor.set_framesize(width=CAM_W, height=CAM_H, chn=CAM_CHN_ID_0)
    sensor.set_pixformat(Sensor.RGB565, chn=CAM_CHN_ID_0)
    MediaManager.init()
    sensor.run()
    cam_ok = True
    uart.write("CAM OK\r\n")
except Exception as e:
    cam_ok = False
    uart.write("CAM ERR %s\r\n" % e)


# ================= 红色跟随 =================
def track(img):
    global last_blob
    blobs = img.find_blobs(RED_THRESHOLD, area_threshold=BLOB_MIN,
                           pixels_threshold=BLOB_MIN, merge=True)
    if not blobs:
        last_blob = None
        return

    best = blobs[0]
    for b in blobs:
        if b.area() > best.area():
            best = b

    last_blob = (best.cx(), best.cy(), best.w(), best.h(), best.area())
    ex = best.cx() - CAM_W // 2      # 物体在画面中心右边为正
    ey = best.cy() - CAM_H // 2      # 物体在画面中心下边为正

    dp = 0.0
    dt = 0.0
    if abs(ex) > TRACK_DEAD:
        dp = clamp(PAN_SIGN * ex * TRACK_KP, -TRACK_STEP, TRACK_STEP)
    if abs(ey) > TRACK_DEAD:
        dt = clamp(TILT_SIGN * ey * TRACK_KP, -TRACK_STEP, TRACK_STEP)

    if dp != 0 or dt != 0:
        set_angle(pan + dp, tilt + dt)


# ================= 主循环 =================
set_angle(CENTER, CENTER)
uart.write("Gimbal ready\r\n")
buf = b""

try:
    while True:
        # ---- 读串口指令 ----
        data = uart.read()
        if data:
            buf += data.replace(b"\r", b"\n")
            while b"\n" in buf:
                line, buf = buf.split(b"\n", 1)
                line = line.strip()
                if line:
                    try:
                        handle(line.decode())
                    except Exception:
                        uart.write("ERR\r\n")
            if len(buf) > 64:
                buf = b""

        # ---- 摄像头 / 追踪 ----
        img = None
        if cam_ok:
            try:
                img = sensor.snapshot(chn=CAM_CHN_ID_0)
            except Exception:
                img = None
            if img is not None:
                if SAVE:
                    SAVE = False
                    try:
                        img.save("/sdcard/snap.jpg")
                        uart.write("SAVED\r\n")
                    except Exception as e:
                        uart.write("SAVE ERR %s\r\n" % e)
                if MODE == "A":
                    try:
                        track(img)
                    except Exception:
                        pass

        # ---- 每秒回报一次状态 ----
        t = time.ticks_ms()
        if time.ticks_diff(t, last_report) >= 1000:
            last_report = t
            if last_blob is None:
                uart.write("%s P=%d T=%d B=none\r\n" % (MODE, pan, tilt))
            else:
                uart.write("%s P=%d T=%d B=(%d,%d) A=%d\r\n" % (
                    MODE, pan, tilt, last_blob[0], last_blob[1], last_blob[4]))

except KeyboardInterrupt:
    pass
finally:
    pwm_pan.deinit()
    pwm_tilt.deinit()
    try:
        if cam_ok:
            sensor.stop()
        MediaManager.deinit()
    except Exception:
        pass
