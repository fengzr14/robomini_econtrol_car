# 庐山派 Lite-K230D  二自由度舵机云台 —— 串口指令控制（CanMV MicroPython）
# 指令（以 \n 或 \r\n 结尾）：
#   90,45 / A90,45  同时设置水平、俯仰
#   P120            只改水平
#   T60             只改俯仰
#   C               回中
#   Q               查询
# 回复：OK P=90 T=45      格式错误：ERR
#
# 2026-12-16 修改：
#   1) 删掉了 print()，改成全部走串口2。板子自带的 USB 串口没被电脑识别时，
#      print 可能阻塞，导致脚本卡死（第一条指令正常、第二条没反应就是它）。
#   2) 加了解码/解析的异常保护，收到乱码不会再让脚本退出。
#
# 2026-12-17 修改：
#   3) 加了安装方向补偿：水平 +62°、竖直 -90°（从舵机三线引出侧看：水平逆时针、竖直顺时针）

import time
from machine import FPIOA, PWM, UART

# ================= 引脚配置（依据立创官方 Lite-K230D 40Pin 引脚表）=================
PAN_GPIO,  PAN_CH  = 59, 5    # 水平舵机：排针第 33 脚 GPIO59 -> PWM5
TILT_GPIO, TILT_CH = 60, 0    # 俯仰舵机：排针第 35 脚 GPIO60 -> PWM0（与板载风扇调速共用）
TX_GPIO,   RX_GPIO = 11, 12   # 串口2：板上标“串口2”的 GH1.25 座子（5V/RXD/TXD/GND）
BAUD = 115200

# ================= 角度限位（防止支架撞到）=================
PAN_MIN,  PAN_MAX  = 10, 110     # 加 +62 补偿后，118 是舵机 180 上限
TILT_MIN, TILT_MAX = 90, 160     # 加 -90 补偿后，90 是舵机 0 下限
CENTER = 90

# ================= 安装方向补偿 =================
# 从舵机三根线引出那一侧看：水平共逆时针 62°，竖直共顺时针 90°
# 如果发 C 之后反而偏得更远，把两个数的符号反过来
PAN_OFFSET  = 62
TILT_OFFSET = -90

# ================= 引脚复用 =================
fpioa = FPIOA()
fpioa.set_function(PAN_GPIO,  getattr(FPIOA, "PWM%d" % PAN_CH))
fpioa.set_function(TILT_GPIO, getattr(FPIOA, "PWM%d" % TILT_CH))
fpioa.set_function(TX_GPIO, FPIOA.UART2_TXD)
fpioa.set_function(RX_GPIO, FPIOA.UART2_RXD)

uart = UART(UART.UART2, baudrate=BAUD)


# ================= 舵机 PWM（兼容新旧两版 CanMV 固件）=================
def to_us(deg):
    """角度 -> 脉宽：0°=500us，180°=2500us"""
    return 500 + deg * 2000 / 180


def pwm_open(ch):
    try:
        return PWM(ch, freq=50, duty_u16=int(to_us(CENTER) * 65535 / 20000))  # 新固件
    except TypeError:
        return PWM(ch, 50, to_us(CENTER) / 200, enable=True)                   # 旧固件（占空比%）


def pwm_write(p, deg):
    us = to_us(deg)
    try:
        p.duty_u16(int(us * 65535 / 20000))   # 新固件：0~65535 对应 0~20ms
    except AttributeError:
        p.duty(us / 200)                      # 旧固件：百分比 = us / 20000 * 100


pwm_pan  = pwm_open(PAN_CH)
pwm_tilt = pwm_open(TILT_CH)
pan, tilt = CENTER, CENTER


def clamp(v, lo, hi):
    return lo if v < lo else hi if v > hi else v


def set_angle(p, t):
    """设置角度（自动限位）"""
    global pan, tilt
    pan  = clamp(p, PAN_MIN,  PAN_MAX)
    tilt = clamp(t, TILT_MIN, TILT_MAX)
    pwm_write(pwm_pan,  clamp(pan  + PAN_OFFSET,   0, 180))
    pwm_write(pwm_tilt, clamp(tilt + TILT_OFFSET,  0, 180))


# ================= 指令解析 =================
def handle(cmd):
    c = cmd[0].lower()
    try:
        if   c == "c": p, t = CENTER, CENTER       # 回中
        elif c == "q": p, t = pan, tilt            # 查询
        elif c == "p": p, t = float(cmd[1:]), tilt # 只改水平
        elif c == "t": p, t = pan, float(cmd[1:])  # 只改俯仰
        else:                                      # "90,45" 或 "A90,45"
            if c == "a":
                cmd = cmd[1:]
            a, b = cmd.split(",")                  # 不是正好两个数会抛 ValueError
            p, t = float(a), float(b)
    except ValueError:
        uart.write("ERR\r\n")
        return
    set_angle(p, t)
    uart.write("OK P=%d T=%d\r\n" % (pan, tilt))


# ================= 主循环 =================
set_angle(CENTER, CENTER)
uart.write("Gimbal ready\r\n")
buf = b""
try:
    while True:
        data = uart.read()
        if data:
            buf += data.replace(b"\r", b"\n")
            while b"\n" in buf:                    # 取出每一行完整指令
                line, buf = buf.split(b"\n", 1)
                line = line.strip()
                if line:
                    try:
                        text = line.decode()
                    except Exception:
                        continue                   # 乱码直接丢，别让脚本死
                    try:
                        handle(text)
                    except Exception:
                        uart.write("ERR\r\n")
            if len(buf) > 64:                      # 太长没换行，丢掉
                buf = b""
        time.sleep_ms(5)
finally:
    pwm_pan.deinit()                               # 停止运行时关掉 PWM
    pwm_tilt.deinit()
