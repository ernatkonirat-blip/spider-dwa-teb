# test_sensors.py v4 — радар (SG90 + HC-SR04) және MPU-6050 тексеру. Аяқтар қозғалмайды.
#
# Іске қосу:  python -m mpremote connect auto run spider_test.py
# Тоқтату:    Ctrl + C
#
# 1-кезең (5 с): радар сервосы 90°-қа (орта) қойылады. Осы кезде HC-SR04 тура АЛҒА қарап тұруы керек.
#                Қарамаса — қалақты (рогті) шешіп, тура алға қаратып қайта кигіз.
# 2-кезең: серво -60..+60° сканерлейді, әр бұрыштағы қашықтық бір жолға шығады:
#          сол жақ (+60) ... алдыңғы (0) ... оң жақ (-60). Қолыңды роботтың СОЛ жағына ұста —
#          жолдың СОЛ шетіндегі сан азаюы керек. Оң шетінде азайса, сайтта «Серво бағытын кері ету» қос.
import time
import machine
from machine import Pin, PWM, I2C

TRIG, ECHO, SERVO = 18, 19, 23
SDA, SCL, ADDR = 21, 22, 0x68
ANGLES = [60, 40, 20, 0, -20, -40, -60]          # сол -> оң

trig = Pin(TRIG, Pin.OUT, value=0)
echo = Pin(ECHO, Pin.IN)
srv = PWM(Pin(SERVO), freq=50)


def servo(a):                                     # a: -90..+90, 0 = тура алға
    a = max(0, min(180, 90 + a))
    srv.duty_u16(int((500 + a * 2000 / 180) / 20000 * 65535))


def dist():
    h = []
    for _ in range(3):
        trig.value(0); time.sleep_us(2)
        trig.value(1); time.sleep_us(10)
        trig.value(0)
        t = machine.time_pulse_us(echo, 1, 12000)
        h.append(999 if t < 0 else t * 0.01715)    # см
        time.sleep_ms(8)
    h.sort()
    return h[1]


i2c = I2C(0, sda=Pin(SDA), scl=Pin(SCL), freq=100000)
print("I2C құрылғылары:", [hex(a) for a in i2c.scan()])
mpu = ADDR in i2c.scan()
if mpu:
    i2c.writeto_mem(ADDR, 0x6B, b"\x00"); i2c.writeto_mem(ADDR, 0x1B, b"\x00")
    print("MPU-6050: бар")
else:
    print("MPU-6050 табылмады: SDA -> 21, SCL -> 22, VCC, GND тексер")

print("\n1-кезең: серво ортада (90°). HC-SR04 тура алға қарап тұр ма? 5 секунд…")
servo(0)
for i in range(5):
    print("  алдағы қашықтық: %5.0f см" % dist())
    time.sleep(1)

print("\n2-кезең: сканерлеу.  СОЛ +60 +40 +20 | 0 | -20 -40 -60 ОҢ   (см, '---' = эхо жоқ)")
d = 1
k = 0
seq = ANGLES + ANGLES[-2:0:-1]
row = {}
while True:
    a = seq[k % len(seq)]; k += 1
    servo(a)
    time.sleep_ms(80)
    row[a] = dist()
    if a in (60, -60) and len(row) == len(ANGLES):
        print("  " + " ".join(("%4.0f" % row[x]) if row[x] < 400 else " ---" for x in ANGLES))
