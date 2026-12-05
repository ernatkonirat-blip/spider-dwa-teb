# main.py v4.0 — SpiderBot: СӨЖ №3, 14-нұсқа (DWA және TEB)
#
# v4.0: екі тұрақты HC-SR04 орнына кеудедегі РАДАР — SG90 сервосы (GPIO 23) үстінде бір HC-SR04
#       (TRIG 18 / ECHO 19). Серво -60..+60 градус аралығында 20 градус қадаммен ары-бері бұрылады,
#       әр бұрышта бір өлшем (~10 Гц). Телеметрияда "rs": [[бұрыш, қашықтық], ...]
#
# Не жаңа (v2-мен салыстырғанда):
#   * MPU-6050 гироскопы — роботтың бағытын (theta) дәл есептеу үшін
#   * (v, w) командасын қабылдайды: сол/оң аяқтардың қадамы әртүрлі -> доғамен бұрылу
#   * Одометрия: x, y, theta (гироскоп + қадам циклдары)
#   * Bluetooth LE (Nordic UART) — сайт осы арқылы басқарады: ernatkonirat-blip.github.io/spider-dwa-teb
#   * Wi-Fi (қаласаң): ескі пульт беті + сайтқа арналған /bridge беті
#   * Телеметрия 10 Гц: {"x","y","th","v","w","rs":[[град, м],..],"ra","us":[м],"sl","sr","gz"}
#
# Аяқтар: FL = алдыңғы сол, FR = алдыңғы оң, BL = артқы сол, BR = артқы оң (алдыңғы жақ = USB жақ)

import asyncio
import time
import math
import json
import machine
import os
from machine import Pin, PWM, I2C

# ======================= БАПТАУ =======================
LINK = "ble"             # "ble" — сайт Bluetooth арқылы | "wifi" — пульт + /bridge | "both" — екеуі де
BLE_NAME = "SpiderBot"
WIFI_NAME = "SpiderBot"
WIFI_PASS = "spider123"
WIFI_TXPOWER = 8         # dBm, батареяны аяу үшін аз

#        аяқ:  (hip_pin, knee_pin, hip_forward_sign, knee_up_sign)
LEGS = {
    "FL": (13, 14, +1, +1),
    "FR": (27, 26, -1, -1),
    "BL": (25, 33, +1, +1),
    "BR": (32, 4, -1, -1),
}
TRIM = {13: 0, 14: 0, 27: 0, 26: 0, 25: 0, 33: 0, 32: 0, 4: 0}
LEFT = ("FL", "BL")

HIP_SWING = 20           # ең үлкен қадам, градус
KNEE_LIFT = 30
SIT_LIFT = 50
TICKS = 8                # бір фазаның бөліктері
SPEED_MS = {1: 28, 2: 15, 3: 7}

# --- (v, w) моделі: сайттағы параметрлермен бірдей болуы керек ---
B_LEGS = 0.12            # сол және оң табан аралығы, м
VMAX = 0.08              # толық қадамдағы жылдамдық (автономды режим), м/с
VMIN = -0.03
WMAX = 1.2
STEP_M = 0.045           # толық қадаммен (20°) бір толық циклде робот жүретін жол, м  <- ӨЛШЕП ТҮЗЕТ
TURN_K = 1.0             # бұрылу коэффициенті (гироскоп жоқ кезде ғана маңызды)

# --- Радар: SG90 + HC-SR04 (кеудеде, алдыңғы ортада) ---
US_TRIG, US_ECHO = 18, 19       # HC-SR04. ECHO -> кернеу бөлгіш (1 кОм / 2 кОм) арқылы!
RADAR_PIN = 23                  # радар сервосының сигнал сымы (ескі оң ECHO сымын алып тастау керек)
R_SPAN = 60                     # сканерлеу шегі, ± градус
R_STEP = 20                     # серво қадамы, градус
R_TRIM = 0                      # серво ортасын түзету: сенсор тура алға қарауы керек, градус
R_SIGN = 1                      # +бұрыш = СОЛҒА. Сол жақтағы зат сайтта оң жақта шықса, -1 қой
R_SETTLE = 60                   # серво бұрылғаннан кейін өлшеуге дейін күту, мс
US_RMAX = 0.8                   # көру қашықтығы, м: одан алыс эхо есептелмейді (сайттан өзгертуге болады)
US_RMIN = 0.03                  # одан жақын эхо елемейді (өз аяғын / сымын көрмеу үшін), м
US_TIMEOUT = int(US_RMAX / 0.0001715) + 300     # мкс

# --- MPU-6050 ---
I2C_SDA, I2C_SCL = 21, 22
MPU_ADDR = 0x68
YAW_SIGN = +1            # роботты қолмен СОЛҒА бұрғанда theta өспесе, -1 қой
ZUPT_LIMIT = 3.0         # °/с: робот тұрғанда осыдан баяу айналу — дрейф деп есептеледі
ZUPT_ALPHA = 0.02        # нөлдік ауытқуды жаңарту жылдамдығы (50 Гц-те ~1 с)
FW_VERSION = "4.0"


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


log("--- boot v3, reset_cause=%d" % machine.reset_cause())


def clamp(v, a, b):
    return a if v < a else b if v > b else v


def sleep_ms(ms):
    if hasattr(asyncio, "sleep_ms"):
        return asyncio.sleep_ms(ms)
    return asyncio.sleep(ms / 1000)


# ======================= СЕРВОЛАР =======================
def angle_to_duty(a):
    a = max(0, min(180, a))
    return int((500 + a * 2000 / 180) / 20000 * 65535)


servos = {}
current = {}
for leg, (hp, kp, _, _) in LEGS.items():
    for p in (hp, kp):
        servos[p] = PWM(Pin(p), freq=50)
        current[p] = 90 + TRIM[p]
        servos[p].duty_u16(angle_to_duty(current[p]))
        time.sleep_ms(150)


async def move_to(target, ticks=TICKS, ms=None):
    ms = SPEED_MS[speed] if ms is None else ms
    start = {p: current[p] for p in target}
    for i in range(1, ticks + 1):
        for p, a in target.items():
            servos[p].duty_u16(angle_to_duty(start[p] + (a - start[p]) * i / ticks))
        await sleep_ms(int(ms))
    for p, a in target.items():
        current[p] = a


def hip_amt(leg, amount):
    """amount > 0 — аяқ алға, < 0 — артқа (градус)."""
    hp, _, fwd, _ = LEGS[leg]
    return hp, 90 + TRIM[hp] + fwd * amount


def hip_raw(leg, amount):
    hp = LEGS[leg][0]
    return hp, 90 + TRIM[hp] + amount


def knee(leg, lift):
    _, kp, _, usign = LEGS[leg]
    return kp, 90 + TRIM[kp] + usign * lift


def all_legs(hip_amt_=0, lift=0):
    t = {}
    for leg in LEGS:
        t.update([hip_raw(leg, hip_amt_), knee(leg, lift)])
    return t


# ======================= КҮЙ =======================
speed = 2
mode = "idle"            # idle | manual | auto
manual_k = "S"
action = None
pose = "stand"
cmd_v = cmd_w = 0.0
last_cmd = time.ticks_ms()
X, Y, TH = 0.3, 0.3, 0.0          # одометрия
v_now = w_now = 0.0               # нақты орындалып жатқан жылдамдық
sl_now = sr_now = 0.0             # сол/оң қадам, градус
us = [US_RMAX]                    # соңғы радар өлшемі, м
ra_now = 0                        # радардың қазіргі бұрышы, градус (+ солға)
rs_buf = []                       # соңғы телеметриядан бергі өлшемдер [[град, м], ...]
gz_now = 0.0
gyro_ok = False
telemetry_line = "{}"
MANUAL_WATCHDOG = 900
AUTO_WATCHDOG = 600


def leg_limit(v, w):
    s = abs(v) + abs(w) * B_LEGS / 2
    if s > VMAX:
        k = VMAX / s
        v, w = v * k, w * k
    return v, w


def strides_from_vw(v, w):
    """(v, w) -> сол және оң аяқтардың қадамы (градус)."""
    k = HIP_SWING / VMAX
    return (clamp((v - w * B_LEGS / 2) * k, -HIP_SWING, HIP_SWING),
            clamp((v + w * B_LEGS / 2) * k, -HIP_SWING, HIP_SWING))


def cycle_time(ms):
    return 6 * TICKS * ms / 1000.0


def realized_vw(sl, sr, ms):
    """Қадам бұрыштары мен цикл уақытынан нақты жылдамдықты табу (одометрия үшін)."""
    tc = cycle_time(ms)
    vl = sl / HIP_SWING * STEP_M / tc
    vr = sr / HIP_SWING * STEP_M / tc
    return (vl + vr) / 2, TURN_K * (vr - vl) / B_LEGS


AUTO_MS = STEP_M / VMAX * 1000 / (6 * TICKS)    # толық қадам = VMAX болатын фаза уақыты


def target_gait():
    """Ағымдағы командадан (sl, sr, ms) табу. Қозғалыс жоқ болса None."""
    global mode, manual_k
    now = time.ticks_ms()
    if mode == "manual":
        if manual_k != "S" and time.ticks_diff(now, last_cmd) > MANUAL_WATCHDOG:
            manual_k = "S"
        g = {"F": (HIP_SWING, HIP_SWING), "B": (-HIP_SWING, -HIP_SWING),
             "L": (-HIP_SWING, HIP_SWING), "R": (HIP_SWING, -HIP_SWING)}.get(manual_k)
        return (g[0], g[1], SPEED_MS[speed]) if g else None
    if mode == "auto":
        if time.ticks_diff(now, last_cmd) > AUTO_WATCHDOG:      # сайттан команда келмей қалды -> тоқта
            return None
        sl, sr = strides_from_vw(cmd_v, cmd_w)
        if abs(sl) < 1.5 and abs(sr) < 1.5:
            return None
        return sl, sr, AUTO_MS
    return None


# ======================= ҚИМЫЛДАР =======================
async def stand():
    global pose
    await move_to(all_legs(0, 0))
    pose = "stand"


async def sit():
    global pose
    await move_to(all_legs(0, SIT_LIFT), ticks=TICKS * 2)
    pose = "sit"


async def gait_cycle(sl, sr, ms):
    """Диагональды трот: FL+BR, сосын FR+BL. Сол аяқтар sl, оң аяқтар sr градус қадам жасайды."""
    a, b = ("FL", "BR"), ("FR", "BL")
    amt = lambda l: sl if l in LEFT else sr
    phases = [
        dict(knee(l, KNEE_LIFT) for l in a),
        dict([hip_amt(l, amt(l)) for l in a] + [hip_amt(l, -amt(l)) for l in b]),
        dict(knee(l, 0) for l in a),
        dict(knee(l, KNEE_LIFT) for l in b),
        dict([hip_amt(l, amt(l)) for l in b] + [hip_amt(l, -amt(l)) for l in a]),
        dict(knee(l, 0) for l in b),
    ]
    for ph in phases:
        if action or target_gait() is None:
            return
        await move_to(ph, ms=ms)


async def wave():
    await stand()
    await move_to(dict([knee("BL", 20), knee("BR", 20), hip_raw("FL", 0)]))
    await move_to(dict([knee("FL", 80)]))
    for _ in range(3):
        await move_to(dict([hip_raw("FL", 25)]), ticks=5)
        await move_to(dict([hip_raw("FL", -25)]), ticks=5)
    await move_to(dict([hip_raw("FL", 0)]), ticks=5)
    await stand()


async def dance():
    await stand()
    for _ in range(2):
        await move_to(dict([knee("FL", 35), knee("BR", 35), knee("FR", 0), knee("BL", 0)]))
        await move_to(dict([knee("FL", 0), knee("BR", 0), knee("FR", 35), knee("BL", 35)]))
    for _ in range(2):
        await move_to(all_legs(18, 0))
        await move_to(all_legs(-18, 0))
    for _ in range(2):
        await move_to(all_legs(0, 35), ticks=6)
        await move_to(all_legs(0, 0), ticks=6)
    await stand()


async def motion_loop():
    global action, v_now, w_now, sl_now, sr_now, mode
    await stand()
    moved = False
    while True:
        if action:
            a, action = action, None
            v_now = w_now = sl_now = sr_now = 0.0
            if a == "W":
                await wave()
            elif a == "D":
                await dance()
            elif a == "Z":
                await sit()
            elif a == "U":
                await stand()
            continue
        g = target_gait()
        if g is None:
            v_now = w_now = sl_now = sr_now = 0.0
            if moved and pose == "stand":           # жүріп болған соң аяқтарды түзу қоямыз
                await stand()
                moved = False
            await sleep_ms(20)
            continue
        if pose != "stand":
            await stand()
        sl_now, sr_now, ms = g
        v_now, w_now = realized_vw(sl_now, sr_now, ms)
        await gait_cycle(sl_now, sr_now, ms)
        moved = True


# ======================= РАДАР: SG90 + HC-SR04 =======================
us_trig = Pin(US_TRIG, Pin.OUT, value=0)
us_echo = Pin(US_ECHO, Pin.IN)
radar = PWM(Pin(RADAR_PIN), freq=50)
radar.duty_u16(angle_to_duty(90 + R_TRIM))


def us_ping():
    us_trig.value(0)
    time.sleep_us(2)
    us_trig.value(1)
    time.sleep_us(10)
    us_trig.value(0)
    t = machine.time_pulse_us(us_echo, 1, US_TIMEOUT)
    if t < 0:
        return US_RMAX
    d = t * 0.0001715                                # 343 м/с / 2
    if d < US_RMIN:                                  # тым жақын: өз аяғы немесе сым — елемейміз
        return US_RMAX
    return min(d, US_RMAX)


async def us_measure():
    """Бір бұрышта 3 қысқа өлшеудің медианасы — кездейсоқ секірулерді алып тастайды."""
    h = []
    for _ in range(3):
        h.append(us_ping())
        await sleep_ms(8)                            # аяқтар осы кезде де қозғала береді
    h.sort()
    return h[1]


def radar_seq():
    n = max(1, int(R_SPAN / R_STEP + 0.5))
    a = [round(i * R_SPAN / n) for i in range(-n, n + 1)]
    return a + a[-2:0:-1]                            # -60 .. +60 .. -40 (ары-бері)


def radar_set(ang):
    radar.duty_u16(angle_to_duty(90 + R_SIGN * ang + R_TRIM))


async def radar_loop():
    global ra_now
    seq, k, last = radar_seq(), 0, None
    while True:
        t0 = time.ticks_ms()
        try:
            if seq is not RADAR_SEQ[0]:              # сайттан шегі / қадамы өзгерді
                seq, k = RADAR_SEQ[0], 0
            ang = seq[k % len(seq)]
            k += 1
            radar_set(ang)
            await sleep_ms(R_SETTLE)
            d = await us_measure()
            ra_now = ang
            us[0] = d
            rs_buf.append([ang, round(d, 3)])
            if len(rs_buf) > 12:
                rs_buf.pop(0)
        except Exception as e:
            print("Радар қате:", e)
        await sleep_ms(max(5, 100 - time.ticks_diff(time.ticks_ms(), t0)))


RADAR_SEQ = [radar_seq()]


# ======================= MPU-6050 =======================
i2c = None
gz_bias = 0.0


def mpu_wake():
    """MPU-6050-ді табу және баптау. Табылса True."""
    global i2c
    try:
        if i2c is None:
            i2c = I2C(0, sda=Pin(I2C_SDA), scl=Pin(I2C_SCL), freq=100000)
        if MPU_ADDR not in i2c.scan():
            return False
        i2c.writeto_mem(MPU_ADDR, 0x6B, b"\x00")     # оятамыз
        i2c.writeto_mem(MPU_ADDR, 0x1A, b"\x03")     # төмен жиілікті сүзгі ~44 Гц (діріл азаяды)
        i2c.writeto_mem(MPU_ADDR, 0x1B, b"\x00")     # гироскоп +-250 °/с
        return True
    except Exception:
        return False


gz_calibrated = False


def mpu_init():
    """Іске қосылғанда: табу + нөлдік ауытқуды өлшеу (робот қозғалмай тұруы керек)."""
    global gyro_ok, gz_bias, gz_calibrated
    if not mpu_wake():
        log("MPU-6050 табылмады")
        print("MPU-6050 табылмады (SDA=%d, SCL=%d) — кейін қайта іздеймін" % (I2C_SDA, I2C_SCL))
        return
    try:
        time.sleep_ms(100)
        s = 0.0
        for _ in range(200):
            s += read_gz_raw()
            time.sleep_ms(3)
        gz_bias = s / 200
        gz_calibrated = True
        gyro_ok = True
        log("MPU-6050 ok, bias=%.2f" % gz_bias)
        print("MPU-6050 дайын, gz_bias = %.2f °/с" % gz_bias)
    except Exception as e:
        log("MPU қате: %s" % e)
        print("MPU қате:", e)


def read_gz_raw():
    b = i2c.readfrom_mem(MPU_ADDR, 0x47, 2)
    v = (b[0] << 8) | b[1]
    if v > 32767:
        v -= 65536
    return v / 131.0                                 # °/с


async def odom_loop():
    """50 Гц: гироскоптан бағыт, қадамнан жол — одометрия. MPU жоғалса, 2 с сайын қайта іздейді."""
    global X, Y, TH, gz_now, gyro_ok, gz_bias, gz_calibrated
    last = time.ticks_us()
    last_try = time.ticks_ms()
    while True:
        await sleep_ms(20)
        now = time.ticks_us()
        dt = time.ticks_diff(now, last) / 1e6
        last = now
        if gyro_ok:
            try:
                raw = read_gz_raw()
                gz = (raw - gz_bias) * YAW_SIGN
                still = v_now == 0 and w_now == 0 and action is None and pose == "stand"
                if still and abs(gz) < ZUPT_LIMIT:
                    # ZUPT: робот тұр -> гироскопты интегралдамаймыз, нөлдік ауытқуды жаңартамыз
                    gz_bias += ZUPT_ALPHA * (raw - gz_bias)
                    gz = 0.0
                elif abs(gz) < 0.6:                  # өте кіші дрейфті елемейміз
                    gz = 0.0
                gz_now = math.radians(gz)
                TH += gz_now * dt
            except Exception:
                gyro_ok = False
                gz_now = 0.0
                log("MPU байланысы үзілді")
                print("MPU байланысы үзілді — одометрияға ауыстым, қайта іздеймін")
        if not gyro_ok:
            TH += w_now * dt
            if time.ticks_diff(time.ticks_ms(), last_try) > 2000:
                last_try = time.ticks_ms()
                if mpu_wake():
                    if not gz_calibrated and v_now == 0 and w_now == 0:
                        s = 0.0
                        for _ in range(100):
                            s += read_gz_raw()
                            time.sleep_ms(2)
                        gz_bias, gz_calibrated = s / 100, True
                    if gz_calibrated:
                        gyro_ok = True
                        log("MPU қайта табылды")
                        print("MPU қайта табылды")
        TH = (TH + math.pi) % (2 * math.pi) - math.pi
        X += v_now * math.cos(TH) * dt
        Y += v_now * math.sin(TH) * dt


# ======================= КОМАНДАЛАР =======================
def handle_cmd(line):
    """Сайттан немесе пульттен келген JSON команда."""
    global mode, manual_k, cmd_v, cmd_w, last_cmd, speed, action, X, Y, TH
    try:
        d = json.loads(line)
    except Exception:
        return
    c = d.get("c")
    now = time.ticks_ms()
    if c == "vw":
        mode = "auto"
        cmd_v, cmd_w = leg_limit(clamp(float(d.get("v", 0)), VMIN, VMAX), clamp(float(d.get("w", 0)), -WMAX, WMAX))
        last_cmd = now
    elif c == "m":
        k = d.get("k", "S")
        if k in ("F", "B", "L", "R", "S"):
            mode, manual_k, last_cmd = "manual", k, now
    elif c == "spd":
        if d.get("v") in (1, 2, 3):
            speed = d["v"]
    elif c == "act":
        if d.get("k") in ("W", "D", "Z", "U"):
            mode, manual_k, action = "idle", "S", d["k"]
    elif c == "pose":
        X, Y, TH = float(d.get("x", 0)), float(d.get("y", 0)), float(d.get("th", 0))
    elif c == "usr":
        set_us_range(float(d.get("r", 0.8)))
        apply_cfg({})
    elif c == "cfg":
        ok = apply_cfg(d.get("v", {}))
        reply({"log": "Баптау роботта сақталды" if ok else "Баптауды сақтау қатесі", "cfg": get_cfg()})
    elif c == "getcfg":
        reply({"cfg": get_cfg()})
    elif c == "stop":
        mode, manual_k, cmd_v, cmd_w = "idle", "S", 0.0, 0.0


CFG_KEYS = ("rmax", "rmin", "span", "rstep", "trim", "rsign", "settle", "step", "turn", "yaw", "vmax", "wmax")


def get_cfg():
    return {"rmax": US_RMAX, "rmin": US_RMIN, "span": R_SPAN, "rstep": R_STEP, "trim": R_TRIM, "rsign": R_SIGN,
            "settle": R_SETTLE, "step": STEP_M,
            "turn": TURN_K, "yaw": YAW_SIGN, "vmax": VMAX, "wmax": WMAX}


def apply_cfg(d, save=True):
    """Сайттан келген баптауды қолдану және cfg.json-ға сақтау (робот қайта қосылса да есінде қалады)."""
    global US_RMIN, STEP_M, TURN_K, YAW_SIGN, VMAX, WMAX, AUTO_MS, R_SPAN, R_STEP, R_TRIM, R_SIGN, R_SETTLE
    try:
        if "rmax" in d:
            set_us_range(float(d["rmax"]))
        if "rmin" in d:
            US_RMIN = clamp(float(d["rmin"]), 0.0, 0.3)
        if "span" in d:
            R_SPAN = int(clamp(float(d["span"]), 10, 90))
        if "rstep" in d:
            R_STEP = int(clamp(float(d["rstep"]), 5, 45))
        if "trim" in d:
            R_TRIM = int(clamp(float(d["trim"]), -40, 40))
        if "rsign" in d:
            R_SIGN = -1 if int(d["rsign"]) < 0 else 1
        if "settle" in d:
            R_SETTLE = int(clamp(float(d["settle"]), 20, 200))
        RADAR_SEQ[0] = radar_seq()
        if "step" in d:
            STEP_M = clamp(float(d["step"]), 0.005, 0.2)
        if "turn" in d:
            TURN_K = clamp(float(d["turn"]), 0.1, 5.0)
        if "yaw" in d:
            YAW_SIGN = -1 if int(d["yaw"]) < 0 else 1
        if "vmax" in d:
            VMAX = clamp(float(d["vmax"]), 0.01, 0.3)
        if "wmax" in d:
            WMAX = clamp(float(d["wmax"]), 0.2, 4.0)
        AUTO_MS = STEP_M / VMAX * 1000 / (6 * TICKS)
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
    """Сайтқа бір реттік хабарлама (журналға шығады)."""
    global telemetry_line
    line = json.dumps(obj)
    if ble_uart:
        ble_uart.send(line)


def set_us_range(r):
    global US_RMAX, US_TIMEOUT
    US_RMAX = clamp(r, 0.3, 2.0)
    US_TIMEOUT = int(US_RMAX / 0.0001715) + 300
    log("US range = %.2f м" % US_RMAX)


def take_rs():
    out = rs_buf[:]
    del rs_buf[:]
    return out


def make_telemetry():
    return json.dumps({"x": round(X, 3), "y": round(Y, 3), "th": round(TH, 3), "v": round(v_now, 3), "w": round(w_now, 3),
                       "rs": take_rs(), "ra": ra_now, "us": [round(us[0], 3)], "sl": round(sl_now, 1), "sr": round(sr_now, 1),
                       "gz": round(gz_now, 3), "mode": mode, "imu": int(gyro_ok), "fw": FW_VERSION})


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
            ble_uart.send(telemetry_line)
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
<meta name="viewport" content="width=device-width,initial-scale=1,user-scalable=no"><title>SpiderBot</title><style>
*{box-sizing:border-box;-webkit-user-select:none;user-select:none;touch-action:manipulation}
body{margin:0;font-family:system-ui,sans-serif;background:#0b1020;color:#e6ebf5;display:flex;flex-direction:column;align-items:center;padding:16px}
h1{font-size:19px;margin:4px 0 2px}#st{font-size:13px;color:#8b97b3;margin-bottom:12px}
.pad{display:grid;grid-template-columns:repeat(3,88px);grid-template-rows:repeat(3,88px);gap:10px}
button{border:1px solid #24304d;border-radius:16px;background:#18223a;color:#fff;display:grid;place-items:center;font:600 14px system-ui}
button:active,button.on{background:#4f8cff}.stop{background:#3b1520;color:#ff8b8b}
.row{display:flex;gap:8px;margin-top:14px;width:284px}.row button{flex:1;height:48px}
.sel{background:#24345e}.us{display:flex;gap:10px;margin-top:16px;font:13px ui-monospace,monospace;color:#9fb0d0}
</style></head><body><h1>SpiderBot</h1><div id="st">қосылуда…</div>
<div class="pad"><span></span><button data-m="F">%UP%</button><span></span>
<button data-m="L">%L%</button><button class="stop" data-m="S">%STOP%</button><button data-m="R">%R%</button>
<span></span><button data-m="B">%DOWN%</button><span></span></div>
<div class="row"><button data-s="1">Баяу</button><button data-s="2">Орташа</button><button data-s="3">Жылдам</button></div>
<div class="row"><button data-a="W">Сәлем</button><button data-a="D">Би</button></div>
<div class="row"><button data-a="Z">Отыр</button><button data-a="U">Тұр</button></div>
<div class="us"><span id="ul">радар: —</span><span id="ur">бұрыш: —</span><span id="th">θ: —</span></div>
<script>
var st=document.getElementById('st'),held=null,timer=null;
function cmd(o){return fetch('/cmd?j='+encodeURIComponent(JSON.stringify(o))).then(function(){st.textContent='байланыс бар';st.style.color='#5ee69a'}).catch(function(){st.textContent='байланыс жоқ';st.style.color='#ff8b8b'})}
function go(m,b){if(held===m)return;held=m;b.classList.add('on');cmd({c:'m',k:m});clearInterval(timer);if(m!=='S')timer=setInterval(function(){cmd({c:'m',k:m})},300)}
function stop(){if(held===null)return;held=null;clearInterval(timer);document.querySelectorAll('.on').forEach(function(x){x.classList.remove('on')});cmd({c:'m',k:'S'})}
document.querySelectorAll('[data-m]').forEach(function(b){b.addEventListener('pointerdown',function(e){e.preventDefault();b.setPointerCapture(e.pointerId);go(b.dataset.m,b)});['pointerup','pointercancel','lostpointercapture'].forEach(function(ev){b.addEventListener(ev,stop)})});
document.querySelectorAll('[data-s]').forEach(function(b){b.onclick=function(){document.querySelectorAll('[data-s]').forEach(function(x){x.classList.toggle('sel',x===b)});cmd({c:'spd',v:+b.dataset.s})}});
document.querySelectorAll('[data-a]').forEach(function(b){b.onclick=function(){cmd({c:'act',k:b.dataset.a})}});
setInterval(function(){fetch('/tel').then(function(r){return r.json()}).then(function(t){document.getElementById('ul').textContent='радар: '+Math.round(t.us[0]*100)+' см';document.getElementById('ur').textContent='бұрыш: '+t.ra+'°';document.getElementById('th').textContent='θ: '+Math.round(t.th*57.3)+'°'}).catch(function(){})},400);
document.addEventListener('visibilitychange',function(){if(document.hidden)stop()});
</script></body></html>""".replace("%UP%", svg("up")).replace("%DOWN%", svg("down")).replace("%L%", svg("l")).replace("%R%", svg("r")).replace("%STOP%", svg("stop"))

# Сайт (https) роботқа (http) тікелей қосыла алмайды, сондықтан сайт осы бетті кішкентай терезеде ашады.
BRIDGE = """<!doctype html><html><head><meta charset="utf-8"><title>SpiderBot көпір</title>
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
    log("servos ok")
    time.sleep_ms(800)                      # серволар тынышталсын
    load_cfg()                              # сайттан сақталған баптау (cfg.json)
    mpu_init()                              # робот осы кезде қозғалмай тұруы керек (гироскоп калибрленеді)
    if LINK in ("ble", "both"):
        try:
            ble_uart = BLEUART(BLE_NAME)
            log("ble ok")
            print("Bluetooth:", BLE_NAME)
        except Exception as e:
            log("ble қате: %s" % e)
            print("BLE қате:", e)
    if LINK in ("wifi", "both"):
        start_wifi()
        await asyncio.start_server(handle_http, "0.0.0.0", 80)
    asyncio.create_task(radar_loop())
    asyncio.create_task(odom_loop())
    asyncio.create_task(telemetry_loop())
    await motion_loop()


if __name__ == "__main__":
    try:
        asyncio.run(main())
    except KeyboardInterrupt:
        for s in servos.values():
            s.deinit()
        radar.deinit()
        print("Тоқтатылды")
