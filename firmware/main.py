# main.py v15.0 — Rover14: СӨЖ №3, 14-нұсқа (DWA және TEB), 4 дөңгелекті робот
#
# Жабдық: ESP32 (кеңейту платасы), L298N + 4 × DC мотор (сол жақ жұбы / оң жақ жұбы параллель),
#         алдыңғы SG90 үстінде VL53L0X лазер датчигі (радар), MPU-6050 гироскоп, 2 × 18650.
# Жұмыс: робот радарымен айналаны сканерлеп, телеметрияны сайтқа жібереді (10 Гц). Сайт DWA немесе TEB
#        арқылы (v, ω) есептеп қайтарады, робот оны сол / оң моторлардың PWM-іне айналдырады.
#        Бұрылу дәлдігі үшін ω гироскоппен түзетіледі (PI реттегіш).
#
# Жүктеу:  python -m mpremote connect COM10 cp vl53l0x.py :vl53l0x.py
#          python -m mpremote connect COM10 cp rover_main.py :main.py
#          python -m mpremote connect COM10 reset
import time
import math
import json
import os
import machine
from machine import Pin, PWM, I2C
try:
    import uasyncio as asyncio
except ImportError:
    import asyncio

# ======================= БАПТАУ =======================
LINK = "ble"             # "ble" — сайт Bluetooth арқылы | "wifi" — пульт + /bridge | "both" — екеуі де
BLE_NAME = "Rover14"
WIFI_NAME = "Rover14"
WIFI_PASS = "rover1234"
WIFI_TXPOWER = 8

# --- Моторлар (rover_test.py тексеруінен: сол жақ — L298N B каналы, оң жақ — A каналы) ---
L_EN, L_IN1, L_IN2 = 13, 32, 33
R_EN, R_IN1, R_IN2 = 25, 26, 27
L_INV, R_INV = False, True       # бір жақ кері айналса — True (сайттан да өзгертуге болады). Тексеру: оң жақ кері
PWM_FREQ = 1000

# --- Кинематика және жылдамдық моделі (сайттағы «Баптау және калибровка» панелінен өзгереді) ---
B_EFF = 0.17             # тиімді жол ені (skid-steer), м
VMAX = 0.25              # автономды режимдегі ең жоғары жылдамдық, м/с
VMIN = -0.10
WMAX = 2.0               # рад/с
AV, AW = 0.6, 4.0        # үдеу шегі: м/с², рад/с²
VFULL = 0.5              # PWM 100% кездегі дөңгелек жылдамдығы, м/с   <- калибровкадан
DEAD = 0.35              # моторлар қозғала бастайтын PWM үлесі       <- калибровкадан
BAL = 0.0                # сол/оң теңгерім: + оң жақты күшейтеді
TURN_K = 1.0             # бұрылу коэффициенті (skid-steer сырғанауы)
TMIN = 0.6               # орнында бұрылғанда әр жақтың ең аз PWM-і (4 дөңгелек сырғанап бұрылуы үшін күш керек)
SPEED_F = {1: 0.4, 2: 0.7, 3: 1.0}

# --- Радар: SG90 + VL53L0X ---
SERVO_PIN = 23
R_SPAN = 60              # ± градус
R_STEP = 15              # градус
R_TRIM = 0               # серво ортасын түзету, градус
R_SIGN = 1               # +бұрыш = СОЛҒА
R_SETTLE = 25            # серво бұрылғаннан кейін күту, мс
TOF_RMAX = 1.2           # көру қашықтығы, м
TOF_RMIN = 0.03          # одан жақынын елемеу, м

# --- LM393 энкодерлері (әр жақта біреу). GPIO 34/35 тек кіріс, VCC 3.3V ---
ENC_L, ENC_R = 34, 35
ENC_N = 20               # дискідегі тесік саны
WHEEL_D = 0.065          # дөңгелек диаметрі, м

# --- Артқы HC-SR04 (артқа жүргенде соқпау үшін). GPIO 21/22 — I2C, оларға ҚОСУҒА БОЛМАЙДЫ ---
REAR_TRIG, REAR_ECHO = 18, 19    # ECHO -> кернеу бөлгіш (1 кОм / 2 кОм) арқылы
REAR_STOP = 0.15                 # артында осыдан жақын зат болса, артқа жүрмейді, м
REAR_RMAX = 0.8

# --- I2C: VL53L0X (0x29) + MPU-6050 (0x68) ---
I2C_SDA, I2C_SCL = 21, 22
MPU_ADDR = 0x68
YAW_SIGN = +1
ZUPT_LIMIT = 3.0
ZUPT_ALPHA = 0.02
W_KP, W_KI = 0.6, 2.0    # ω гироскоп реттегіші
FRONT_STOP = 0.12        # роботтың өз қорғанысы: алдында (±20°) осыдан жақын зат болса, алға жүрмейді, м
FW_VERSION = "15.0"


def log(msg):
    try:
        try:
            if os.stat("boot.log")[6] > 3000:
                os.remove("boot.log")
        except OSError:
            pass
        with open("boot.log", "a") as f:
            f.write(msg + "\n")
    except Exception:
        pass


log("--- boot rover v%s, reset_cause=%d" % (FW_VERSION, machine.reset_cause()))


def clamp(v, a, b):
    return a if v < a else b if v > b else v


def sleep_ms(ms):
    if hasattr(asyncio, "sleep_ms"):
        return asyncio.sleep_ms(ms)
    return asyncio.sleep(ms / 1000)


# ======================= КҮЙ =======================
speed = 2
mode = "idle"            # idle | manual | auto | act
manual_k = "S"
action = None
cmd_v = cmd_w = 0.0
last_cmd = time.ticks_ms()
X, Y, TH = 0.35, 0.35, 0.0
v_now = w_now = 0.0
pl_now = pr_now = 0.0
gz_now = 0.0
gyro_ok = False
tof_ok = False
us = [TOF_RMAX]
ra_now = 0
rs_buf = []
scan_req = False
scan_par = (-90, 90, 10)
scan_done = [False]
gyro_req = [False]
telemetry_line = "{}"
MANUAL_WATCHDOG = 900
AUTO_WATCHDOG = 400
front_block = 0           # алдыңғы кедергі көрінген уақыт (ms)
outbox = []               # сайтқа жіберілетін бір реттік хабарлар (телеметриямен араласпау үшін)

# ======================= МОТОРЛАР =======================
pwm_l = PWM(Pin(L_EN), freq=PWM_FREQ)
pwm_r = PWM(Pin(R_EN), freq=PWM_FREQ)
l1, l2 = Pin(L_IN1, Pin.OUT, value=0), Pin(L_IN2, Pin.OUT, value=0)
r1, r2 = Pin(R_IN1, Pin.OUT, value=0), Pin(R_IN2, Pin.OUT, value=0)
pwm_l.duty_u16(0)
pwm_r.duty_u16(0)


def side(p, a, b, u, inv):
    if inv:
        u = -u
    a.value(1 if u > 0 else 0)
    b.value(1 if u < 0 else 0)
    p.duty_u16(int(min(1.0, abs(u)) * 65535))


def motors(ul, ur):
    global pl_now, pr_now
    side(pwm_l, l1, l2, ul, L_INV)
    side(pwm_r, r1, r2, ur, R_INV)
    pl_now, pr_now = ul * 100, ur * 100


def wheel_limit(v, w):
    s = abs(v) + abs(w) * B_EFF / 2
    if s > VMAX:
        k = VMAX / s
        v, w = v * k, w * k
    return v, w


def to_pwm(vs):
    """Дөңгелек жылдамдығы (м/с) -> PWM үлесі (өлі аймақпен). Шекті жылдамдықты да қайтарады."""
    a = abs(vs)
    if a < 0.004:
        return 0.0, 0.0
    u = DEAD + (1 - DEAD) * a / VFULL
    if u > 1.0:
        u, a = 1.0, VFULL
    return (u if vs > 0 else -u), (a if vs > 0 else -a)


# ======================= MPU-6050 =======================
i2c = I2C(0, sda=Pin(I2C_SDA), scl=Pin(I2C_SCL), freq=400000)
gz_bias = 0.0
gz_calibrated = False


def mpu_wake():
    try:
        if MPU_ADDR not in i2c.scan():
            return False
        i2c.writeto_mem(MPU_ADDR, 0x6B, b"\x00")
        i2c.writeto_mem(MPU_ADDR, 0x1A, b"\x03")
        i2c.writeto_mem(MPU_ADDR, 0x1B, b"\x00")
        return True
    except Exception:
        return False


def read_gz_raw():
    b = i2c.readfrom_mem(MPU_ADDR, 0x47, 2)
    v = (b[0] << 8) | b[1]
    if v > 32767:
        v -= 65536
    return v / 131.0


def gyro_calibrate(n=200):
    global gz_bias, gz_calibrated, gyro_ok
    s = 0.0
    for _ in range(n):
        s += read_gz_raw()
        time.sleep_ms(3)
    gz_bias, gz_calibrated, gyro_ok = s / n, True, True


def mpu_init():
    if not mpu_wake():
        log("MPU-6050 табылмады")
        print("MPU-6050 табылмады — гироскопсыз жүремін, кейін қайта іздеймін")
        return
    try:
        time.sleep_ms(100)
        gyro_calibrate()
        print("MPU-6050 дайын, gz_bias = %.2f °/с" % gz_bias)
    except Exception as e:
        log("MPU қате: %s" % e)
        print("MPU қате:", e)


# ======================= ҚОЗҒАЛЫС =======================
def manual_target():
    f = SPEED_F.get(speed, 0.7)
    return {"F": (VMAX * f, 0.0), "B": (VMIN * max(f, 0.6), 0.0), "L": (0.0, WMAX * f * 0.8),
            "R": (0.0, -WMAX * f * 0.8)}.get(manual_k, (0.0, 0.0))


act_t0 = 0
act_th = 0.0
act_turned = 0.0


def action_target(now):
    """Әрекеттер: SPIN — 360° айналу, EIGHT — сегіздік, SCAN — тұрып 180° сканерлеу, GYRO — гироскоп нөлі."""
    global action, mode
    el = time.ticks_diff(now, act_t0) / 1000
    if action == "SPIN":
        if (gyro_ok and act_turned >= 2 * math.pi) or el > 2 * math.pi / 1.2 * 1.6:
            action, mode = None, "idle"
            return 0.0, 0.0
        return 0.0, 1.2
    if action == "EIGHT":
        T = 2 * math.pi / 0.9
        if el > 2 * T:
            action, mode = None, "idle"
            return 0.0, 0.0
        return 0.15, (0.9 if el < T else -0.9)
    if action == "SCAN":
        if scan_done[0] or el > 4.0:                          # сканерлеу бітісімен бос
            action, mode = None, "idle"
        return 0.0, 0.0
    if action == "GYRO":
        if el > 3.0:
            action, mode = None, "idle"
        return 0.0, 0.0
    action, mode = None, "idle"
    return 0.0, 0.0


w_int = 0.0


async def motion_loop():
    """50 Гц: режимнен мақсатты (v, ω), үдеу шегі, гироскоппен ω түзету, PWM."""
    global v_now, w_now, mode, cmd_v, cmd_w, w_int
    last = time.ticks_ms()
    while True:
        await sleep_ms(20)
        now = time.ticks_ms()
        dt = time.ticks_diff(now, last) / 1000
        last = now
        idle_for = time.ticks_diff(now, last_cmd)
        if mode == "auto":
            if idle_for > AUTO_WATCHDOG:
                mode, cmd_v, cmd_w = "idle", 0.0, 0.0
            tv, tw = cmd_v, cmd_w
        elif mode == "manual":
            if idle_for > MANUAL_WATCHDOG:
                mode = "idle"
            tv, tw = manual_target()
        elif mode == "act":
            tv, tw = action_target(now)
        else:
            tv, tw = 0.0, 0.0
        # өз қорғанысы: сайт кешіксе де, алдыңғы кедергіге соқпау үшін алға жүруді тоқтатамыз (бұрылуға, артқа жүруге болады)
        if tv > 0 and time.ticks_diff(now, front_block) < 400:
            tv = 0.0
        if tv < 0 and rear_d < REAR_STOP:
            tv = 0.0
        tv, tw = wheel_limit(tv, tw)
        v_now = clamp(tv, v_now - AV * dt, v_now + AV * dt)
        w_now = clamp(tw, w_now - AW * dt, w_now + AW * dt)
        if abs(v_now) < 1e-3 and abs(tv) < 1e-3:
            v_now = 0.0
        if abs(w_now) < 1e-3 and abs(tw) < 1e-3:
            w_now = 0.0
        # гироскоппен ω түзету: нақты бұрылу жылдамдығы командаға жетсін
        w_ctl = w_now
        if gyro_ok and (v_now != 0 or w_now != 0):
            err = w_now - gz_now
            w_int = clamp(w_int + W_KI * err * dt, -1.5, 1.5)
            w_ctl = w_now + W_KP * err + w_int
        else:
            w_int = 0.0
        vl = v_now - w_ctl * TURN_K * B_EFF / 2
        vr = v_now + w_ctl * TURN_K * B_EFF / 2
        ul, _ = to_pwm(vl)
        ur, _ = to_pwm(vr)
        if abs(v_now) < 0.03 and abs(w_ctl) > 0.05:          # орнында бұрылу: әр жаққа жеткілікті күш
            if ul:
                ul = (1 if ul > 0 else -1) * max(abs(ul), TMIN)
            if ur:
                ur = (1 if ur > 0 else -1) * max(abs(ur), TMIN)
        ul *= (1 - BAL / 2)
        ur *= (1 + BAL / 2)
        motors(clamp(ul, -1, 1), clamp(ur, -1, 1))


# ======================= РАДАР: SG90 + VL53L0X =======================
servo = PWM(Pin(SERVO_PIN), freq=50)
tof = None


def servo_set(ang):
    a = clamp(90 + R_SIGN * ang + R_TRIM, 0, 180)
    servo.duty_u16(int((500 + a * 2000 / 180) / 20000 * 65535))


def radar_seq():
    n = max(1, int(R_SPAN / R_STEP + 0.5))
    a = [round(i * R_SPAN / n) for i in range(-n, n + 1)]
    return a + a[-2:0:-1]


RADAR_SEQ = [radar_seq()]


def tof_init():
    global tof, tof_ok
    try:
        from vl53l0x import VL53L0X
        tof = VL53L0X(i2c)
        tof_ok = True
        print("VL53L0X дайын")
    except Exception as e:
        tof_ok = False
        log("VL53L0X қате: %s" % e)
        print("VL53L0X қате:", e, "— 2 с сайын қайта іздеймін")


async def tof_measure():
    """Күтпейтін өлшеу: бастау, ~30 мс күту, дайын болғанда оқу. Метр немесе TOF_RMAX."""
    tof.start()
    await sleep_ms(28)
    for _ in range(10):
        if tof.ready():
            mm = tof.result()
            if mm is None:
                return TOF_RMAX
            d = mm / 1000
            return TOF_RMAX if d < TOF_RMIN else min(d, TOF_RMAX)
        await sleep_ms(4)
    raise OSError("VL53L0X жауап бермеді")


async def radar_loop():
    global ra_now, tof_ok, scan_req
    seq, k = RADAR_SEQ[0], 0
    last_try = time.ticks_ms()
    while True:
        if not tof_ok:
            await sleep_ms(100)
            if time.ticks_diff(time.ticks_ms(), last_try) > 2000:
                last_try = time.ticks_ms()
                tof_init()
            continue
        try:
            if scan_req:                                     # сайт сұраған сканерлеу (робот тұрады): a0..a1, қадам s
                scan_req = False
                a0, a1, st = scan_par
                first = True
                for ang in range(a0, a1 + 1, st):
                    servo_set(ang)
                    await sleep_ms(300 if first else 20 + 2 * st)
                    first = False
                    d = await tof_measure()
                    ra_now, us[0] = ang, d
                    rs_buf.append([ang, round(d, 3)])
                scan_done[0] = True
                seq, k = RADAR_SEQ[0], 0
            if seq is not RADAR_SEQ[0]:
                seq, k = RADAR_SEQ[0], 0
            ang = seq[k % len(seq)]
            k += 1
            servo_set(ang)
            await sleep_ms(R_SETTLE)
            d = await tof_measure()
            ra_now, us[0] = ang, d
            rs_buf.append([ang, round(d, 3)])
            if abs(ang) <= 20 and d < FRONT_STOP:
                front_block_set()
            if len(rs_buf) > 16:
                rs_buf.pop(0)
        except Exception as e:
            print("Радар қате:", e)
            tof_ok = False
            await sleep_ms(50)


# ======================= LM393 ЭНКОДЕРЛЕРІ =======================
enc = [0, 0]              # импульс саны (бағыты PWM таңбасынан)
enc_t = [0, 0]
enc_ok = False
enc_last_pulse = 0


def _enc_irq(i):
    def h(pin):
        global enc_last_pulse
        now = time.ticks_us()
        if time.ticks_diff(now, enc_t[i]) < 1500:            # дірілден сақтану (1,5 мс)
            return
        enc_t[i] = now
        enc[i] += 1 if (pl_now if i == 0 else pr_now) >= 0 else -1
        enc_last_pulse = time.ticks_ms()
    return h


try:
    _el = Pin(ENC_L, Pin.IN)
    _er = Pin(ENC_R, Pin.IN)
    _el.irq(trigger=Pin.IRQ_RISING, handler=_enc_irq(0))
    _er.irq(trigger=Pin.IRQ_RISING, handler=_enc_irq(1))
except Exception as e:
    print("Энкодер қатесі:", e)


# ======================= АРТҚЫ HC-SR04 =======================
rear_d = REAR_RMAX
enc_prev = [0, 0]
drive_t = 0.0
rear_ok = False
try:
    rear_trig = Pin(REAR_TRIG, Pin.OUT, value=0)
    rear_echo = Pin(REAR_ECHO, Pin.IN)
    rear_ok = True
except Exception:
    pass


async def rear_loop():
    global rear_d
    hist = [REAR_RMAX] * 3
    while True:
        await sleep_ms(110)
        if not rear_ok:
            continue
        try:
            rear_trig.value(0)
            time.sleep_us(2)
            rear_trig.value(1)
            time.sleep_us(10)
            rear_trig.value(0)
            t = machine.time_pulse_us(rear_echo, 1, int(REAR_RMAX / 0.0001715) + 300)
            d = REAR_RMAX if t < 0 else min(REAR_RMAX, t * 0.0001715)
            if d < 0.02:
                d = REAR_RMAX
            hist = hist[1:] + [d]
            rear_d = sorted(hist)[1]                        # 3 өлшемнің медианасы
        except Exception:
            pass


# ======================= ОДОМЕТРИЯ =======================
async def odom_loop():
    """50 Гц: θ — гироскоптан (робот тұрғанда нөлі түзетіледі), жол — PWM моделінен."""
    global X, Y, TH, gz_now, gyro_ok, gz_bias, act_turned, enc_prev, enc_ok, drive_t
    last = time.ticks_us()
    last_try = time.ticks_ms()
    while True:
        await sleep_ms(20)
        now = time.ticks_us()
        dt = time.ticks_diff(now, last) / 1e6
        last = now
        still = v_now == 0 and w_now == 0
        if gyro_req[0] and still:
            gyro_req[0] = False
            try:
                if mpu_wake():
                    gyro_calibrate(150)
                    reply({"log": "Гироскоп нөлі қайта өлшенді: %.2f °/с" % gz_bias})
                else:
                    reply({"log": "Гироскоп табылмады"})
            except Exception:
                reply({"log": "Гироскоп қатесі"})
            last = time.ticks_us()
            continue
        if gyro_ok:
            try:
                raw = read_gz_raw()
                gz = (raw - gz_bias) * YAW_SIGN
                if still and abs(gz) < ZUPT_LIMIT:
                    gz_bias += ZUPT_ALPHA * (raw - gz_bias)
                    gz = 0.0
                elif abs(gz) < 0.6:
                    gz = 0.0
                gz_now = math.radians(gz)
            except Exception:
                gyro_ok = False
                gz_now = 0.0
                log("MPU байланысы үзілді")
        if not gyro_ok:
            gz_now = w_now
            if time.ticks_diff(time.ticks_ms(), last_try) > 2000:
                last_try = time.ticks_ms()
                if mpu_wake() and gz_calibrated:
                    gyro_ok = True
        TH += gz_now * dt
        act_turned += abs(gz_now) * dt
        TH = (TH + math.pi) % (2 * math.pi) - math.pi
        # жүрілген жол: энкодер жұмыс істесе — энкодерден, әйтпесе PWM моделінен
        el, er = enc[0], enc[1]
        dl, dr = el - enc_prev[0], er - enc_prev[1]
        enc_prev = [el, er]
        driving = abs(pl_now) > DEAD * 100 + 5 or abs(pr_now) > DEAD * 100 + 5
        if driving:
            drive_t += dt
            if drive_t > 0.8:
                enc_ok = time.ticks_diff(time.ticks_ms(), enc_last_pulse) < 800
        else:
            drive_t = 0.0
        if enc_ok:
            ds = (dl + dr) / 2 * math.pi * WHEEL_D / ENC_N
        else:
            _, vl = to_pwm(v_now - w_now * B_EFF / 2)
            _, vr = to_pwm(v_now + w_now * B_EFF / 2)
            ds = (vl + vr) / 2 * dt
        X += ds * math.cos(TH)
        Y += ds * math.sin(TH)


# ======================= КОМАНДАЛАР =======================
def handle_cmd(line):
    global mode, manual_k, cmd_v, cmd_w, last_cmd, speed, action, X, Y, TH, act_t0, act_turned, scan_req, scan_par
    try:
        d = json.loads(line)
    except Exception:
        return
    c = d.get("c")
    now = time.ticks_ms()
    if c == "vw":
        if mode == "act":
            return
        mode = "auto"
        cmd_v = clamp(float(d.get("v", 0)), VMIN, VMAX)
        cmd_w = clamp(float(d.get("w", 0)), -WMAX, WMAX)
        last_cmd = now
    elif c == "m":
        k = d.get("k", "S")
        if k in ("F", "B", "L", "R", "S"):
            mode, manual_k, last_cmd, action = "manual", k, now, None
    elif c == "spd":
        if d.get("v") in (1, 2, 3):
            speed = d["v"]
    elif c == "act":
        k = d.get("k")
        if k in ("SPIN", "EIGHT", "SCAN", "GYRO"):
            mode, action, act_t0, act_turned = "act", k, now, 0.0
            if k == "SCAN":
                a0 = int(clamp(int(d.get("a0", -90)), -90, 90))
                a1 = int(clamp(int(d.get("a1", 90)), a0, 90))
                scan_par = (a0, a1, int(clamp(int(d.get("s", 10)), 2, 45)))
                scan_done[0] = False
                scan_req = True
            if k == "GYRO":
                gyro_req[0] = True                  # odom_loop ішінде орындалады (робот тоқтағанда)
    elif c == "pose":
        X, Y, TH = float(d.get("x", 0)), float(d.get("y", 0)), float(d.get("th", 0))
    elif c == "usr":
        apply_cfg({"rmax": d.get("r", 1.2)})
    elif c == "cfg":
        ok = apply_cfg(d.get("v", {}))
        reply({"log": "Баптау роботта сақталды" if ok else "Баптауды сақтау қатесі", "cfg": get_cfg()})
    elif c == "getcfg":
        reply({"cfg": get_cfg()})
    elif c == "stop":
        mode, manual_k, cmd_v, cmd_w, action = "idle", "S", 0.0, 0.0, None


def get_cfg():
    return {"rmax": TOF_RMAX, "rmin": TOF_RMIN, "span": R_SPAN, "rstep": R_STEP, "trim": R_TRIM, "rsign": R_SIGN,
            "settle": R_SETTLE, "vmax": VMAX, "wmax": WMAX, "vfull": VFULL, "dead": DEAD, "tmin": TMIN, "bal": BAL,
            "turn": TURN_K, "yaw": YAW_SIGN, "linv": int(L_INV), "rinv": int(R_INV)}


def apply_cfg(d, save=True):
    global TOF_RMAX, TOF_RMIN, R_SPAN, R_STEP, R_TRIM, R_SIGN, R_SETTLE, VMAX, WMAX, VFULL, DEAD, TMIN, BAL, TURN_K, YAW_SIGN, L_INV, R_INV
    try:
        if "rmax" in d:
            TOF_RMAX = clamp(float(d["rmax"]), 0.3, 2.0)
        if "rmin" in d:
            TOF_RMIN = clamp(float(d["rmin"]), 0.0, 0.3)
        if "span" in d:
            R_SPAN = int(clamp(float(d["span"]), 10, 90))
        if "rstep" in d:
            R_STEP = int(clamp(float(d["rstep"]), 5, 45))
        if "trim" in d:
            R_TRIM = int(clamp(float(d["trim"]), -40, 40))
        if "rsign" in d:
            R_SIGN = -1 if int(d["rsign"]) < 0 else 1
        if "settle" in d:
            R_SETTLE = int(clamp(float(d["settle"]), 10, 200))
        RADAR_SEQ[0] = radar_seq()
        if "vmax" in d:
            VMAX = clamp(float(d["vmax"]), 0.05, 1.0)
        if "wmax" in d:
            WMAX = clamp(float(d["wmax"]), 0.3, 6.0)
        if "vfull" in d:
            VFULL = clamp(float(d["vfull"]), 0.1, 2.0)
        if "dead" in d:
            DEAD = clamp(float(d["dead"]), 0.0, 0.8)
        if "tmin" in d:
            TMIN = clamp(float(d["tmin"]), 0.0, 1.0)
        if "bal" in d:
            BAL = clamp(float(d["bal"]), -0.3, 0.3)
        if "turn" in d:
            TURN_K = clamp(float(d["turn"]), 0.3, 4.0)
        if "yaw" in d:
            YAW_SIGN = -1 if int(d["yaw"]) < 0 else 1
        if "linv" in d:
            L_INV = bool(d["linv"])
        if "rinv" in d:
            R_INV = bool(d["rinv"])
        if save:
            with open("cfg.json", "w") as f:
                f.write(json.dumps(get_cfg()))
        return True
    except Exception as e:
        log("cfg қате: %s" % e)
        return False


def load_cfg():
    try:
        with open("cfg.json") as f:
            apply_cfg(json.loads(f.read()), save=False)
        print("Баптау жүктелді:", get_cfg())
    except OSError:
        pass
    except Exception as e:
        log("cfg.json оқу қатесі: %s" % e)


def reply(obj):
    outbox.append(json.dumps(obj))           # telemetry_loop жібереді (BLE пакеттері араласпасын)


def front_block_set():
    global front_block
    front_block = time.ticks_ms()


def take_rs():
    out = rs_buf[:]
    del rs_buf[:]
    return out


def make_telemetry():
    return json.dumps({"x": round(X, 3), "y": round(Y, 3), "th": round(TH, 3), "v": round(v_now, 3), "w": round(w_now, 3),
                       "rs": take_rs(), "ra": ra_now, "us": [round(us[0], 3)], "pl": round(pl_now), "pr": round(pr_now), "rb": round(rear_d, 3), "el": enc[0], "er": enc[1], "enc": int(enc_ok),
                       "gz": round(gz_now, 3), "mode": mode, "imu": int(gyro_ok), "tof": int(tof_ok), "fw": FW_VERSION})


# ======================= BLUETOOTH LE (Nordic UART) =======================
ble_uart = None


class BLEUART:
    _NUS = "6E400001-B5A3-F393-E0A9-E50E24DCCA9E"
    _RX = "6E400002-B5A3-F393-E0A9-E50E24DCCA9E"     # сайт -> робот
    _TX = "6E400003-B5A3-F393-E0A9-E50E24DCCA9E"     # робот -> сайт

    def __init__(self, name):
        import bluetooth
        self.bt = bluetooth
        self.ble = bluetooth.BLE()
        self.ble.active(True)
        try:
            self.ble.config(mtu=247)
        except Exception:
            pass
        self.ble.irq(self._irq)
        F = bluetooth
        svc = (F.UUID(self._NUS), ((F.UUID(self._TX), F.FLAG_NOTIFY | F.FLAG_READ),
                                   (F.UUID(self._RX), F.FLAG_WRITE | F.FLAG_WRITE_NO_RESPONSE)))
        ((self.h_tx, self.h_rx),) = self.ble.gatts_register_services((svc,))
        try:
            self.ble.gatts_set_buffer(self.h_rx, 256, True)
        except Exception:
            pass
        self.conns = set()
        self.mtu = 23
        self.buf = b""
        self.name = name
        self.advertise()

    def _adv_payload(self):
        n = self.name.encode()
        p = bytearray(b"\x02\x01\x06")
        p += bytes((len(n) + 1, 0x09)) + n
        return p

    def advertise(self):
        self.ble.gap_advertise(100000, adv_data=self._adv_payload())

    def _irq(self, event, data):
        if event == 1:                                  # қосылды
            self.conns.add(data[0])
            print("BLE: қосылды")
        elif event == 2:                                # ажырады
            self.conns.discard(data[0])
            print("BLE: ажырады")
            handle_cmd('{"c":"stop"}')
            self.advertise()
        elif event == 3:                                # жазу келді
            self.buf += self.ble.gatts_read(self.h_rx)
            while b"\n" in self.buf:
                line, self.buf = self.buf.split(b"\n", 1)
                if line.strip():
                    handle_cmd(line.decode())
            if len(self.buf) > 512:
                self.buf = b""
        elif event == 21:                               # MTU келісілді
            self.mtu = data[1]

    def send(self, text):
        if not self.conns:
            return
        data = (text + "\n").encode()
        n = max(20, self.mtu - 3)
        for c in self.conns:
            for i in range(0, len(data), n):
                try:
                    self.ble.gatts_notify(c, self.h_tx, data[i:i + n])
                except Exception:
                    pass


async def telemetry_loop():
    global telemetry_line
    while True:
        telemetry_line = make_telemetry()
        if ble_uart:
            while outbox:
                ble_uart.send(outbox.pop(0))
            ble_uart.send(telemetry_line)
        else:
            del outbox[:]
        await sleep_ms(100)


# ======================= Wi-Fi: пульт + сайтқа көпір =======================
ICON = {
    "up": '<polyline points="6 15 12 9 18 15"/>', "down": '<polyline points="6 9 12 15 18 9"/>',
    "l": '<path d="M3 12a9 9 0 1 0 3-6.7"/><polyline points="3 3 3 9 9 9"/>',
    "r": '<path d="M21 12a9 9 0 1 1-3-6.7"/><polyline points="21 3 21 9 15 9"/>',
    "stop": '<rect x="6" y="6" width="12" height="12" rx="2" fill="currentColor"/>',
}


def svg(name):
    return ('<svg viewBox="0 0 24 24" width="30" height="30" fill="none" stroke="currentColor" stroke-width="2.2" '
            'stroke-linecap="round" stroke-linejoin="round">' + ICON[name] + '</svg>')


PAGE = """<!doctype html><html><head><meta charset="utf-8">
<meta name="viewport" content="width=device-width,initial-scale=1,user-scalable=no"><title>Rover14</title><style>
*{box-sizing:border-box;-webkit-user-select:none;user-select:none;touch-action:manipulation}
body{margin:0;font-family:system-ui,sans-serif;background:#0b1020;color:#e6ebf5;display:flex;flex-direction:column;align-items:center;padding:16px}
h1{font-size:19px;margin:4px 0 2px}#st{font-size:13px;color:#8b97b3;margin-bottom:12px}
.pad{display:grid;grid-template-columns:repeat(3,88px);grid-template-rows:repeat(3,88px);gap:10px}
button{border:1px solid #24304d;border-radius:16px;background:#18223a;color:#fff;display:grid;place-items:center;font:600 14px system-ui}
button:active,button.on{background:#4f8cff}.stop{background:#3b1520;color:#ff8b8b}
.row{display:flex;gap:8px;margin-top:14px;width:284px}.row button{flex:1;height:48px}
.sel{background:#24345e}.us{display:flex;gap:10px;margin-top:16px;font:13px ui-monospace,monospace;color:#9fb0d0}
</style></head><body><h1>Rover14</h1><div id="st">қосылуда…</div>
<div class="pad"><span></span><button data-m="F">%UP%</button><span></span>
<button data-m="L">%L%</button><button class="stop" data-m="S">%STOP%</button><button data-m="R">%R%</button>
<span></span><button data-m="B">%DOWN%</button><span></span></div>
<div class="row"><button data-s="1">Баяу</button><button data-s="2">Орташа</button><button data-s="3">Жылдам</button></div>
<div class="row"><button data-a="SPIN">360°</button><button data-a="EIGHT">Сегіздік</button></div>
<div class="row"><button data-a="SCAN">Радар 180°</button><button data-a="GYRO">Гироскоп нөлі</button></div>
<div class="us"><span id="ul">VL53L0X: —</span><span id="ur">бұрыш: —</span><span id="th">θ: —</span></div>
<script>
var st=document.getElementById('st'),held=null,timer=null;
function cmd(o){return fetch('/cmd?j='+encodeURIComponent(JSON.stringify(o))).then(function(){st.textContent='байланыс бар';st.style.color='#5ee69a'}).catch(function(){st.textContent='байланыс жоқ';st.style.color='#ff8b8b'})}
function go(m,b){if(held===m)return;held=m;b.classList.add('on');cmd({c:'m',k:m});clearInterval(timer);if(m!=='S')timer=setInterval(function(){cmd({c:'m',k:m})},300)}
function stop(){if(held===null)return;held=null;clearInterval(timer);document.querySelectorAll('.on').forEach(function(x){x.classList.remove('on')});cmd({c:'m',k:'S'})}
document.querySelectorAll('[data-m]').forEach(function(b){b.addEventListener('pointerdown',function(e){e.preventDefault();b.setPointerCapture(e.pointerId);go(b.dataset.m,b)});['pointerup','pointercancel','lostpointercapture'].forEach(function(ev){b.addEventListener(ev,stop)})});
document.querySelectorAll('[data-s]').forEach(function(b){b.onclick=function(){document.querySelectorAll('[data-s]').forEach(function(x){x.classList.toggle('sel',x===b)});cmd({c:'spd',v:+b.dataset.s})}});
document.querySelectorAll('[data-a]').forEach(function(b){b.onclick=function(){cmd({c:'act',k:b.dataset.a})}});
setInterval(function(){fetch('/tel').then(function(r){return r.json()}).then(function(t){document.getElementById('ul').textContent='VL53L0X: '+Math.round(t.us[0]*100)+' см';document.getElementById('ur').textContent='бұрыш: '+t.ra+'°';document.getElementById('th').textContent='θ: '+Math.round(t.th*57.3)+'°'}).catch(function(){})},400);
document.addEventListener('visibilitychange',function(){if(document.hidden)stop()});
</script></body></html>""".replace("%UP%", svg("up")).replace("%DOWN%", svg("down")).replace("%L%", svg("l")).replace("%R%", svg("r")).replace("%STOP%", svg("stop"))

BRIDGE = """<!doctype html><html><head><meta charset="utf-8"><title>Rover14 көпір</title>
<style>body{margin:0;font:14px system-ui;background:#0b1020;color:#e6ebf5;display:grid;place-items:center;height:100vh;text-align:center}b{color:#5ee69a}</style>
</head><body><div><b id="s">Сайтпен байланыс бар</b><br><small>Бұл терезені жаппаңыз</small></div><script>
var o=window.opener,busy=false;
function post(m){if(o&&!o.closed)o.postMessage(m,'*')}
post({type:'ready'});
setInterval(function(){if(busy)return;busy=true;fetch('/tel').then(function(r){return r.text()}).then(function(t){post({type:'msg',line:t})}).catch(function(){document.getElementById('s').textContent='Робот жауап бермейді'}).then(function(){busy=false})},100);
window.addEventListener('message',function(e){if(e.data&&e.data.type==='cmd')fetch('/cmd?j='+encodeURIComponent(e.data.line))});
window.addEventListener('beforeunload',function(){post({type:'closed'})});
</script></body></html>"""


def unquote(s):
    out, i = bytearray(), 0
    s = s.replace("+", " ")
    while i < len(s):
        ch = s[i]
        if ch == "%" and i + 3 <= len(s):
            try:
                out.append(int(s[i + 1:i + 3], 16))
                i += 3
                continue
            except ValueError:
                pass
        out += ch.encode()
        i += 1
    return out.decode()


def query(path):
    q = {}
    if "?" in path:
        for part in path.split("?", 1)[1].split("&"):
            if "=" in part:
                k, v = part.split("=", 1)
                q[k] = unquote(v)
    return q


async def handle_http(reader, writer):
    try:
        line = await reader.readline()
        while True:
            h = await reader.readline()
            if not h or h == b"\r\n":
                break
        parts = line.decode().split(" ")
        path = parts[1] if len(parts) > 1 else "/"
        route = path.split("?")[0]
        q = query(path)
        ctype, body = "text/plain", "ok"
        if route == "/":
            ctype, body = "text/html; charset=utf-8", PAGE
        elif route == "/bridge":
            ctype, body = "text/html; charset=utf-8", BRIDGE
        elif route == "/tel":
            ctype, body = "application/json", telemetry_line
        elif route == "/cmd":
            handle_cmd(q.get("j", "{}"))
        data = body.encode()
        writer.write(("HTTP/1.1 200 OK\r\nContent-Type: %s\r\nContent-Length: %d\r\nCache-Control: no-store\r\n"
                      "Access-Control-Allow-Origin: *\r\nConnection: close\r\n\r\n" % (ctype, len(data))).encode())
        writer.write(data)
        await writer.drain()
    except Exception as e:
        print("http қате:", e)
    finally:
        try:
            writer.close()
            await writer.wait_closed()
        except Exception:
            pass


def start_wifi():
    import network
    ap = network.WLAN(network.AP_IF)
    ap.active(True)
    try:
        ap.config(ssid=WIFI_NAME, key=WIFI_PASS, authmode=getattr(network, "AUTH_WPA_WPA2_PSK", 4))
    except Exception:
        ap.config(essid=WIFI_NAME, password=WIFI_PASS, authmode=4)
    while not ap.active():
        time.sleep_ms(100)
    try:
        ap.config(txpower=WIFI_TXPOWER)
    except Exception as e:
        log("txpower қате: %s" % e)
    log("wifi ok")
    print("Wi-Fi:", WIFI_NAME, " құпиясөз:", WIFI_PASS, " пульт: http://" + ap.ifconfig()[0])


# ======================= ІСКЕ ҚОСУ =======================
async def main():
    global ble_uart
    motors(0, 0)
    servo_set(0)
    load_cfg()
    mpu_init()                              # робот осы кезде қозғалмай тұруы керек
    tof_init()
    if LINK in ("ble", "both"):
        try:
            ble_uart = BLEUART(BLE_NAME)
            print("Bluetooth:", BLE_NAME)
        except Exception as e:
            log("ble қате: %s" % e)
            print("BLE қате:", e)
    if LINK in ("wifi", "both"):
        start_wifi()
        await asyncio.start_server(handle_http, "0.0.0.0", 80)
    asyncio.create_task(radar_loop())
    asyncio.create_task(odom_loop())
    asyncio.create_task(rear_loop())
    asyncio.create_task(telemetry_loop())
    await motion_loop()


if __name__ == "__main__":
    try:
        asyncio.run(main())
    except KeyboardInterrupt:
        motors(0, 0)
        pwm_l.deinit()
        pwm_r.deinit()
        servo.deinit()
        print("Тоқтатылды")
