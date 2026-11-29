from machine import Pin
import time

PSB_SELECT    = 0x0001
PSB_L3        = 0x0002
PSB_R3        = 0x0004
PSB_START     = 0x0008
PSB_PAD_UP    = 0x0010
PSB_PAD_RIGHT = 0x0020
PSB_PAD_DOWN  = 0x0040
PSB_PAD_LEFT  = 0x0080
PSB_L2        = 0x0100
PSB_R2        = 0x0200
PSB_L1        = 0x0400
PSB_R1        = 0x0800
PSB_TRIANGLE  = 0x1000
PSB_CIRCLE    = 0x2000
PSB_CROSS     = 0x4000
PSB_SQUARE    = 0x8000

class PS2Controller:
    def __init__(self, clk_pin=19, cmd_pin=17, att_pin=16, dat_pin=18):
        self.clk = Pin(clk_pin, Pin.OUT, value=1)
        self.cmd = Pin(cmd_pin, Pin.OUT, value=1)
        self.att = Pin(att_pin, Pin.OUT, value=1)
        self.dat = Pin(dat_pin, Pin.IN, Pin.PULL_UP)
        self.data = bytearray(9)
        self.buttons = 0xFFFF
        self.rx = 128
        self.ry = 128
        self.lx = 128
        self.ly = 128

    def _shift_byte(self, byte_out):
        byte_in = 0
        clk, cmd, dat, sleep_us = self.clk, self.cmd, self.dat, time.sleep_us
        for i in range(8):
            cmd.value((byte_out >> i) & 1)
            clk.value(0)
            sleep_us(4)
            if dat.value():
                byte_in |= (1 << i)
            clk.value(1)
            sleep_us(4)
        return byte_in

    def _send_command(self, cmd_bytes):
        self.att.value(0)
        time.sleep_us(10)
        res = bytearray(len(cmd_bytes))
        for i, b in enumerate(cmd_bytes):
            res[i] = self._shift_byte(b)
            time.sleep_us(8)
        self.att.value(1)
        time.sleep_us(10)
        return res

    def config_gamepad(self):
        for _ in range(3):
            self.read_gamepad()
            self._send_command([0x01, 0x43, 0x00, 0x01, 0x00])
            self._send_command([0x01, 0x44, 0x00, 0x01, 0x03, 0x00, 0x00, 0x00, 0x00])
            self._send_command([0x01, 0x43, 0x00, 0x00, 0x5A, 0x5A, 0x5A, 0x5A, 0x5A])
            time.sleep_ms(30)
            self.read_gamepad()
            if self.data[1] in (0x73, 0x79):
                return True
        return self.data[1] == 0x41

    def read_gamepad(self):
        self.data = self._send_command([0x01, 0x42, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00])
        if self.data[1] in (0x73, 0x79):
            self.buttons = (self.data[4] << 8) | self.data[3]
            self.rx = self.data[5]
            self.ry = self.data[6]
            self.lx = self.data[7]
            self.ly = self.data[8]
        else:
            # 통신 튐(0xFF 등) 발생 시 이전 정상 스틱값 유지, 버튼만 해제
            self.buttons = 0xFFFF

    def button_pressed(self, mask):
        return (self.buttons & mask) == 0