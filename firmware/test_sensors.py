# test_sensors.py — 2 x HC-SR04 және MPU-6050 қосылуын тексеру (серволар қозғалмайды)
#
# Іске қосу:  mpremote connect COM4 run test_sensors.py
# Тоқтату:    Ctrl + C
#
# Не көру керек:
#   * Қолыңды сол сенсордың алдына ұстасаң — "СОЛ" мәні азаяды, оң сенсорға — "ОҢ" азаяды
#   * Роботты үстелде қолмен СОЛҒА бұрсаң — "θ" өседі (+), оңға бұрсаң — азаяды (−)
import time
import math
import machine
from machine import Pin, I2C

US_PINS = [(18, 19), (5, 23)]      # (TRIG, ECHO): сол, оң
SDA, SCL, ADDR = 21, 22, 0x68

trig = [Pin(t, Pin.OUT, value=0) for t, _ in US_PINS]
echo = [Pin(e, Pin.IN) for _, e in US_PINS]


def dist(i):
    trig[i].value(0); time.sleep_us(2)
    trig[i].value(1); time.sleep_us(10)
    trig[i].value(0)
    t = machine.time_pulse_us(echo[i], 1, 12000)
    return None if t < 0 else t * 0.01715       # см


i2c = I2C(0, sda=Pin(SDA), scl=Pin(SCL), freq=100000)


def mpu_wake():
    try:
        if ADDR not in i2c.scan():
            return False
        i2c.writeto_mem(ADDR, 0x6B, b"\x00")
        i2c.writeto_mem(ADDR, 0x1A, b"\x03")
        i2c.writeto_mem(ADDR, 0x1B, b"\x00")
        return True
    except OSError:
        return False


print("I2C құрылғылары:", [hex(a) for a in i2c.scan()])
mpu = mpu_wake()
if mpu:
    time.sleep_ms(100)
else:
    print("MPU-6050 табылмады: SDA -> 21, SCL -> 22, VCC, GND және түйреуіштердің дәнекерін тексер")


def gz():
    b = i2c.readfrom_mem(ADDR, 0x47, 2)
    v = (b[0] << 8) | b[1]
    return (v - 65536 if v > 32767 else v) / 131.0


bias = 0.0
if mpu:
    print("Гироскоп калибрленуде, роботты қозғалтпа…")
    s, n, err = 0.0, 0, 0
    for _ in range(200):
        try:
            s += gz(); n += 1
        except OSError:
            err += 1
        time.sleep_ms(3)
    bias = s / n if n else 0.0
    print("bias = %.2f °/с  (200 оқудың %d-і сәтсіз)" % (bias, err))
    if err:
        print("!!! MPU оқу кезінде %d рет үзілді — контакт нашар (түйреуіштер дәнекерленбеген немесе сым босаған)" % err)

th, last, lost, last_try = 0.0, time.ticks_ms(), 0, time.ticks_ms()
while True:
    l = dist(0); time.sleep_ms(30)
    r = dist(1); time.sleep_ms(30)
    now = time.ticks_ms(); dt = time.ticks_diff(now, last) / 1000; last = now
    if mpu:
        try:
            w = gz() - bias
            if abs(w) > 0.6:
                th += w * dt
        except OSError:
            mpu = False
            lost += 1
            print("!!! MPU байланысы үзілді (%d-рет) — сымдарды тексер" % lost)
    elif time.ticks_diff(now, last_try) > 1000:
        last_try = now
        if mpu_wake():
            mpu = True
            print("MPU қайта табылды")
    print("СОЛ: %6s см   ОҢ: %6s см   θ: %6s   MPU: %s" % (
        "—" if l is None else "%.1f" % l, "—" if r is None else "%.1f" % r,
        "%.1f°" % th if mpu else "—", "бар" if mpu else "ЖОҚ"))
    time.sleep_ms(80)
