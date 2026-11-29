import time
import struct

class PCA9685:
    def __init__(self, i2c, address=0x60):
        self.i2c = i2c
        self.address = address
        self.reset()

    def reset(self):
        self.i2c.writeto_mem(self.address, 0x00, b'\x00')

    def set_pwm_freq(self, freq):
        prescale = int(25000000.0 / 4096.0 / freq - 0.5)
        old_mode = self.i2c.readfrom_mem(self.address, 0x00, 1)[0]
        new_mode = (old_mode & 0x7F) | 0x10
        self.i2c.writeto_mem(self.address, 0x00, bytes([new_mode]))
        self.i2c.writeto_mem(self.address, 0xFE, bytes([prescale]))
        self.i2c.writeto_mem(self.address, 0x00, bytes([old_mode]))
        time.sleep_ms(5)
        self.i2c.writeto_mem(self.address, 0x00, bytes([old_mode | 0xA1]))

    def set_pwm(self, channel, on, off):
        data = struct.pack('<HH', on, off)
        self.i2c.writeto_mem(self.address, 0x06 + 4 * channel, data)