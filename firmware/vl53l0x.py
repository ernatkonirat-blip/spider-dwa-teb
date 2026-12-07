# vl53l0x.py — VL53L0X лазерлік қашықтық датчигінің MicroPython драйвері (ESP32)
# Pololu VL53L0X Arduino кітапханасының іске қосу ретін қайталайды. Адресі 0x29.
#
#   from vl53l0x import VL53L0X
#   tof = VL53L0X(i2c)
#   mm = tof.read()        # миллиметр; None — 2 м ішінде эхо жоқ (күтеді ~35 мс)
#   tof.start(); ...; if tof.ready(): mm = tof.result()   # күтпейтін нұсқа (asyncio үшін)
import time

SYSRANGE_START = 0x00
SYSTEM_SEQUENCE_CONFIG = 0x01
SYSTEM_INTERRUPT_CONFIG_GPIO = 0x0A
SYSTEM_INTERRUPT_CLEAR = 0x0B
RESULT_INTERRUPT_STATUS = 0x13
RESULT_RANGE_STATUS = 0x14
MSRC_CONFIG_CONTROL = 0x60
FINAL_RANGE_MIN_COUNT_RATE = 0x44
GPIO_HV_MUX_ACTIVE_HIGH = 0x84
VHV_CONFIG_PAD = 0x89
SPAD_ENABLES_REF_0 = 0xB0
REF_EN_START_SELECT = 0xB6
SPAD_REF_EN_START_OFFSET = 0x4F
SPAD_NUM_REQUESTED_REF = 0x4E

TUNING = (
    (0xFF, 0x01), (0x00, 0x00), (0xFF, 0x00), (0x09, 0x00), (0x10, 0x00), (0x11, 0x00),
    (0x24, 0x01), (0x25, 0xFF), (0x75, 0x00), (0xFF, 0x01), (0x4E, 0x2C), (0x48, 0x00),
    (0x30, 0x20), (0xFF, 0x00), (0x30, 0x09), (0x54, 0x00), (0x31, 0x04), (0x32, 0x03),
    (0x40, 0x83), (0x46, 0x25), (0x60, 0x00), (0x27, 0x00), (0x50, 0x06), (0x51, 0x00),
    (0x52, 0x96), (0x56, 0x08), (0x57, 0x30), (0x61, 0x00), (0x62, 0x00), (0x64, 0x00),
    (0x65, 0x00), (0x66, 0xA0), (0xFF, 0x01), (0x22, 0x32), (0x47, 0x14), (0x49, 0xFF),
    (0x4A, 0x00), (0xFF, 0x00), (0x7A, 0x0A), (0x7B, 0x00), (0x78, 0x21), (0xFF, 0x01),
    (0x23, 0x34), (0x42, 0x00), (0x44, 0xFF), (0x45, 0x26), (0x46, 0x05), (0x40, 0x40),
    (0x0E, 0x06), (0x20, 0x1A), (0x43, 0x40), (0xFF, 0x00), (0x34, 0x03), (0x35, 0x44),
    (0xFF, 0x01), (0x31, 0x04), (0x4B, 0x09), (0x4C, 0x05), (0x4D, 0x04), (0xFF, 0x00),
    (0x44, 0x00), (0x45, 0x20), (0x47, 0x08), (0x48, 0x28), (0x67, 0x00), (0x70, 0x04),
    (0x71, 0x01), (0x72, 0xFE), (0x76, 0x00), (0x77, 0x00), (0xFF, 0x01), (0x0D, 0x01),
    (0xFF, 0x00), (0x80, 0x01), (0x01, 0xF8), (0xFF, 0x01), (0x8E, 0x01), (0x00, 0x01),
    (0xFF, 0x00), (0x80, 0x00),
)


class VL53L0X:
    def __init__(self, i2c, addr=0x29, timeout_ms=200):
        self.i2c, self.addr, self.timeout = i2c, addr, timeout_ms
        self.stop = 0
        self._init()

    # --- регистрлер ---
    def w(self, reg, val):
        self.i2c.writeto_mem(self.addr, reg, bytes([val & 0xFF]))

    def r(self, reg):
        return self.i2c.readfrom_mem(self.addr, reg, 1)[0]

    def r16(self, reg):
        b = self.i2c.readfrom_mem(self.addr, reg, 2)
        return (b[0] << 8) | b[1]

    def w16(self, reg, val):
        self.i2c.writeto_mem(self.addr, reg, bytes([(val >> 8) & 0xFF, val & 0xFF]))

    def _wait(self, cond):
        t0 = time.ticks_ms()
        while not cond():
            if time.ticks_diff(time.ticks_ms(), t0) > self.timeout:
                raise OSError("VL53L0X: күту уақыты бітті")

    # --- іске қосу ---
    def _init(self):
        if self.r(0xC0) != 0xEE:
            raise OSError("VL53L0X табылмады (0xC0 != 0xEE)")
        self.w(VHV_CONFIG_PAD, self.r(VHV_CONFIG_PAD) | 0x01)      # 2.8 В интерфейс
        self.w(0x88, 0x00)
        self.w(0x80, 0x01); self.w(0xFF, 0x01); self.w(0x00, 0x00)
        self.stop = self.r(0x91)
        self.w(0x00, 0x01); self.w(0xFF, 0x00); self.w(0x80, 0x00)
        self.w(MSRC_CONFIG_CONTROL, self.r(MSRC_CONFIG_CONTROL) | 0x12)
        self.w16(FINAL_RANGE_MIN_COUNT_RATE, int(0.25 * 128))      # сигнал шегі 0.25 MCPS
        self.w(SYSTEM_SEQUENCE_CONFIG, 0xFF)

        count, aperture = self._spad_info()
        spad = bytearray(self.i2c.readfrom_mem(self.addr, SPAD_ENABLES_REF_0, 6))
        self.w(0xFF, 0x01)
        self.w(SPAD_REF_EN_START_OFFSET, 0x00)
        self.w(SPAD_NUM_REQUESTED_REF, 0x2C)
        self.w(0xFF, 0x00)
        self.w(REF_EN_START_SELECT, 0xB4)
        first = 12 if aperture else 0
        on = 0
        for i in range(48):
            if i < first or on == count:
                spad[i // 8] &= ~(1 << (i % 8))
            elif (spad[i // 8] >> (i % 8)) & 1:
                on += 1
        self.i2c.writeto_mem(self.addr, SPAD_ENABLES_REF_0, spad)

        for reg, val in TUNING:
            self.w(reg, val)

        self.w(SYSTEM_INTERRUPT_CONFIG_GPIO, 0x04)
        self.w(GPIO_HV_MUX_ACTIVE_HIGH, self.r(GPIO_HV_MUX_ACTIVE_HIGH) & ~0x10)
        self.w(SYSTEM_INTERRUPT_CLEAR, 0x01)
        self.w(SYSTEM_SEQUENCE_CONFIG, 0xE8)
        self.w(SYSTEM_SEQUENCE_CONFIG, 0x01)
        self._ref_cal(0x40)
        self.w(SYSTEM_SEQUENCE_CONFIG, 0x02)
        self._ref_cal(0x00)
        self.w(SYSTEM_SEQUENCE_CONFIG, 0xE8)

    def _spad_info(self):
        self.w(0x80, 0x01); self.w(0xFF, 0x01); self.w(0x00, 0x00)
        self.w(0xFF, 0x06); self.w(0x83, self.r(0x83) | 0x04)
        self.w(0xFF, 0x07); self.w(0x81, 0x01)
        self.w(0x80, 0x01)
        self.w(0x94, 0x6B); self.w(0x83, 0x00)
        self._wait(lambda: self.r(0x83) != 0x00)
        self.w(0x83, 0x01)
        tmp = self.r(0x92)
        self.w(0x81, 0x00); self.w(0xFF, 0x06)
        self.w(0x83, self.r(0x83) & ~0x04)
        self.w(0xFF, 0x01); self.w(0x00, 0x01)
        self.w(0xFF, 0x00); self.w(0x80, 0x00)
        return tmp & 0x7F, (tmp >> 7) & 1

    def _ref_cal(self, vhv):
        self.w(SYSRANGE_START, 0x01 | vhv)
        self._wait(lambda: self.r(RESULT_INTERRUPT_STATUS) & 0x07)
        self.w(SYSTEM_INTERRUPT_CLEAR, 0x01)
        self.w(SYSRANGE_START, 0x00)

    # --- өлшеу ---
    def start(self):
        """Бір өлшемді бастау (күтпейді). Нәтиже ~30 мс-тан кейін ready() / result() арқылы."""
        self.w(0x80, 0x01); self.w(0xFF, 0x01); self.w(0x00, 0x00)
        self.w(0x91, self.stop)
        self.w(0x00, 0x01); self.w(0xFF, 0x00); self.w(0x80, 0x00)
        self.w(SYSRANGE_START, 0x01)

    def ready(self):
        return (self.r(RESULT_INTERRUPT_STATUS) & 0x07) != 0

    def result(self):
        mm = self.r16(RESULT_RANGE_STATUS + 10)
        self.w(SYSTEM_INTERRUPT_CLEAR, 0x01)
        return None if mm >= 2000 or mm == 0 else mm

    def read(self):
        """Бір өлшем (~35 мс). Миллиметр, немесе None (эхо жоқ / 2 м-ден алыс)."""
        self.w(0x80, 0x01); self.w(0xFF, 0x01); self.w(0x00, 0x00)
        self.w(0x91, self.stop)
        self.w(0x00, 0x01); self.w(0xFF, 0x00); self.w(0x80, 0x00)
        self.w(SYSRANGE_START, 0x01)
        self._wait(lambda: not (self.r(SYSRANGE_START) & 0x01))
        self._wait(lambda: self.r(RESULT_INTERRUPT_STATUS) & 0x07)
        mm = self.r16(RESULT_RANGE_STATUS + 10)
        self.w(SYSTEM_INTERRUPT_CLEAR, 0x01)
        return None if mm >= 2000 or mm == 0 else mm
