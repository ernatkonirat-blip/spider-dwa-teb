# rover_test.py — 14-нұсқа роботын тексеру: VL53L0X радар (SG90), 4 DC мотор (L298N), MPU-6050 (болса)
# Өзі басынан аяғына дейін жүріп, соңында қорытынды шығарады. Тоқтату: Ctrl + C
#
# Алдымен драйверді роботқа жүкте (бір рет):
#   python -m mpremote connect COM10 cp vl53l0x.py :vl53l0x.py
# Іске қосу:
#   python -m mpremote connect COM10 run rover_test.py
#
# МОТОР ТЕСТІ АЛДЫНДА РОБОТТЫ ҚОРАПТЫҢ ҮСТІНЕ ҚОЙ: дөңгелектер ауада айналсын!
import time
from machine import Pin, PWM, I2C

# ---------- Пиндер (main.py-да да осылай болады) ----------
# Тексеру нәтижесінде жақтар ауысып шықты, сондықтан СОЛ жақ — L298N-нің B каналы, ОҢ жақ — A каналы
ENA, IN1, IN2 = 13, 32, 33      # СОЛ жақ: L298N B (ENB / IN3 / IN4, OUT3/OUT4)
ENB, IN3, IN4 = 25, 26, 27      # ОҢ жақ: L298N A (ENA / IN1 / IN2, OUT1/OUT2)
SERVO = 23                      # радар сервосы SG90 (сары сым)
SDA, SCL = 21, 22               # I2C: VL53L0X (0x29) + MPU-6050 (0x68)
L_INV, R_INV = False, False     # бір жақ кері айналса — True қой (немесе мотор сымдарын ауыстыр)
TEST_SPEED = 0.6                # мотор тестінің жылдамдығы (0..1)
ENC_L, ENC_R = 34, 35           # LM393 энкодерлері (сол, оң). VCC 3.3V

res = {}


def head(t):
    print("\n========== " + t + " ==========")


# ---------- 1. I2C ----------
head("1. I2C шинасы")
i2c = I2C(0, sda=Pin(SDA), scl=Pin(SCL), freq=400000)
found = i2c.scan()
print("Табылған құрылғылар:", [hex(a) for a in found])
print("  0x29 VL53L0X:", "бар" if 0x29 in found else "ЖОҚ  -> VIN 3.3V, GND, SDA 21, SCL 22 тексер")
print("  0x68 MPU-6050:", "бар" if 0x68 in found else "жоқ (қоспаған болсаң — қалыпты)")

# ---------- 2. VL53L0X ----------
head("2. VL53L0X лазер датчигі")
tof = None
if 0x29 in found:
    try:
        from vl53l0x import VL53L0X
        tof = VL53L0X(i2c)
        vals = []
        for _ in range(10):
            mm = tof.read()
            vals.append(mm)
            time.sleep_ms(50)
        print("10 өлшем (мм):", " ".join("—" if v is None else str(v) for v in vals))
        good = sorted(v for v in vals if v is not None)
        if good:
            print("Медиана: %.1f см. Сызғышпен тексер: алдына 20 см-де кітап қой." % (good[len(good) // 2] / 10))
        res["VL53L0X"] = "ЖАҚСЫ" if good else "ЭХО ЖОҚ (алдында 2 м ішінде зат жоқ па?)"
    except ImportError:
        res["VL53L0X"] = "vl53l0x.py роботта жоқ: python -m mpremote connect COM10 cp vl53l0x.py :vl53l0x.py"
    except OSError as e:
        res["VL53L0X"] = "ҚАТЕ: %s" % e
else:
    res["VL53L0X"] = "ТАБЫЛМАДЫ"
print("VL53L0X:", res["VL53L0X"])

# ---------- 3. Радар: SG90 + VL53L0X ----------
head("3. Радар: серво сканерлеуі")
srv = PWM(Pin(SERVO), freq=50)


def servo(a):                                   # a: 0 = тура алға, + = СОЛҒА
    a = max(0, min(180, 90 + a))
    srv.duty_u16(int((500 + a * 2000 / 180) / 20000 * 65535))


print("Серво ортада (90°) — 4 секунд. Датчик тура АЛҒА қарап тұруы керек.")
print("Қарамаса: сервоның рогын шешіп, датчикті тура алға қаратып қайта кигіз.")
servo(0)
time.sleep(4)
ANG = [75, 60, 45, 30, 15, 0, -15, -30, -45, -60, -75]
print("\nСол жағына (90° сол) қолыңды ұста. Жолдың СОЛ шетіндегі сандар азаюы керек.")
print("СОЛ  " + " ".join("%4d" % a for a in ANG) + "  ОҢ  (см)")
for rep in range(3):
    row = []
    for a in (ANG if rep % 2 == 0 else ANG[::-1]):
        servo(a)
        time.sleep_ms(60)
        mm = tof.read() if tof else None
        row.append((a, mm))
    row.sort(key=lambda x: -x[0])
    print("     " + " ".join(("%4.0f" % (m / 10)) if m else " ---" for _, m in row))
servo(0)
time.sleep_ms(300)
srv.deinit()
res["Радар"] = "серво бұрылды ма, сол/оң дұрыс па — көзбен тексер"

# ---------- 4. Моторлар ----------
head("4. DC моторлар (L298N)")
print("Роботты қораптың үстіне қой — дөңгелектер ауада айналсын! 5 секундтан кейін басталады.")
for i in range(5, 0, -1):
    print(" ", i)
    time.sleep(1)

cnt = [0, 0]


def _h(i):
    def f(p):
        cnt[i] += 1
    return f


try:
    Pin(ENC_L, Pin.IN).irq(trigger=Pin.IRQ_RISING, handler=_h(0))
    Pin(ENC_R, Pin.IN).irq(trigger=Pin.IRQ_RISING, handler=_h(1))
except Exception as e:
    print("Энкодер қатесі:", e)

pa, pb = PWM(Pin(ENA), freq=1000), PWM(Pin(ENB), freq=1000)
i1, i2, i3, i4 = Pin(IN1, Pin.OUT), Pin(IN2, Pin.OUT), Pin(IN3, Pin.OUT), Pin(IN4, Pin.OUT)


def side(p, a, b, u, inv):
    if inv:
        u = -u
    a.value(1 if u > 0 else 0)
    b.value(1 if u < 0 else 0)
    p.duty_u16(int(min(1.0, abs(u)) * 65535))


def drive(ul, ur):
    side(pa, i1, i2, ul, L_INV)
    side(pb, i3, i4, ur, R_INV)


steps = [
    ("СОЛ жақтың 2 дөңгелегі АЛҒА", TEST_SPEED, 0),
    ("СОЛ жақтың 2 дөңгелегі АРТҚА", -TEST_SPEED, 0),
    ("ОҢ жақтың 2 дөңгелегі АЛҒА", 0, TEST_SPEED),
    ("ОҢ жақтың 2 дөңгелегі АРТҚА", 0, -TEST_SPEED),
    ("4 дөңгелек те АЛҒА", TEST_SPEED, TEST_SPEED),
    ("Орнында СОЛҒА бұрылу: сол артқа, оң алға", -TEST_SPEED, TEST_SPEED),
]
try:
    for name, ul, ur in steps:
        cnt[0] = cnt[1] = 0
        drive(ul, ur)
        time.sleep(2)
        drive(0, 0)
        print("-> %-45s энкодер: сол %3d, оң %3d импульс" % (name + " (2 с)", cnt[0], cnt[1]))
        time.sleep_ms(700)
    print("Энкодер: айналып тұрған жақта импульс > 0 болуы керек, тұрған жақта ~0.")
    print("        Екі жақ та 0 болса — LM393 сымдарын (D0 -> GPIO 34 / 35, VCC 3.3V, GND) тексер.")
    print("\nБаяу жүру шегі: жылдамдықты біртіндеп көтеремін. Дөңгелек қай сәтте қозғала бастағанын байқа.")
    for k in range(2, 11):
        u = k / 10
        print("  жылдамдық %.1f" % u)
        drive(u, u)
        time.sleep_ms(800)
finally:
    drive(0, 0)
    pa.deinit(); pb.deinit()
res["Моторлар"] = "бағыттарын көзбен тексер (кері болса L_INV / R_INV = True)"

# ---------- 5. MPU-6050 ----------
head("5. MPU-6050")
if 0x68 in found:
    try:
        i2c.writeto_mem(0x68, 0x6B, b"\x00")
        i2c.writeto_mem(0x68, 0x1B, b"\x00")
        s, n = 0.0, 0
        for _ in range(200):
            b = i2c.readfrom_mem(0x68, 0x47, 2)
            v = (b[0] << 8) | b[1]
            s += (v - 65536 if v > 32767 else v) / 131.0
            n += 1
            time.sleep_ms(5)
        print("gz орташа (робот тұрғанда ~0 болуы керек): %.2f °/с" % (s / n))
        res["MPU-6050"] = "ЖАҚСЫ"
    except OSError as e:
        res["MPU-6050"] = "НАШАР КОНТАКТ: %s" % e
else:
    res["MPU-6050"] = "қосылмаған"

head("ҚОРЫТЫНДЫ")
for k, v in res.items():
    print("%-10s %s" % (k, v))
print("Дайын. Нәтижені көшіріп, жібер.")
