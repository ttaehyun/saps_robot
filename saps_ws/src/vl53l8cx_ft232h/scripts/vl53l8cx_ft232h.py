#!/usr/bin/env python3
"""
VL53L8CX 8x8 ToF Sensor Driver via FT232H SPI
Uses ST Official ULD C-API via libvl53l8cx_py.so
"""

import os
import sys
import time
import ctypes
import usb.core
from pyftdi.spi import SpiController

class VL53L8CX:
    def __init__(self, so_path=None, lp_pin_mask=0x10):
        self.lp_pin_mask = lp_pin_mask  # Default D4 = 0x10
        self.ctrl = None
        self.spi = None
        self.gpio = None

        if so_path is None:
            base_dir = os.path.dirname(os.path.abspath(__file__))
            so_path = os.path.join(base_dir, "libvl53l8cx_py.so")
        
        if not os.path.exists(so_path):
            raise FileNotFoundError(f"Shared library not found: {so_path}")

        self.lib = ctypes.CDLL(so_path)
        self._setup_c_api()
        self._init_ft232h()
        self._register_callbacks()

    def _setup_c_api(self):
        # Callback types
        self.WRITE_CB_T = ctypes.CFUNCTYPE(ctypes.c_int, ctypes.c_uint16, ctypes.c_void_p, ctypes.c_uint32)
        self.READ_CB_T = ctypes.CFUNCTYPE(ctypes.c_int, ctypes.c_uint16, ctypes.c_void_p, ctypes.c_uint32)

        self.lib.vl53l8cx_py_set_callbacks.argtypes = [self.WRITE_CB_T, self.READ_CB_T]
        self.lib.vl53l8cx_py_set_callbacks.restype = None

        self.lib.vl53l8cx_py_is_alive.argtypes = []
        self.lib.vl53l8cx_py_is_alive.restype = ctypes.c_int

        self.lib.vl53l8cx_py_init.argtypes = []
        self.lib.vl53l8cx_py_init.restype = ctypes.c_int

        self.lib.vl53l8cx_py_set_resolution.argtypes = [ctypes.c_uint8]
        self.lib.vl53l8cx_py_set_resolution.restype = ctypes.c_int

        self.lib.vl53l8cx_py_set_ranging_frequency_hz.argtypes = [ctypes.c_uint8]
        self.lib.vl53l8cx_py_set_ranging_frequency_hz.restype = ctypes.c_int

        self.lib.vl53l8cx_py_set_target_order.argtypes = [ctypes.c_uint8]
        self.lib.vl53l8cx_py_set_target_order.restype = ctypes.c_int

        self.lib.vl53l8cx_py_get_nb_targets_per_zone.argtypes = []
        self.lib.vl53l8cx_py_get_nb_targets_per_zone.restype = ctypes.c_int

        self.lib.vl53l8cx_py_start_ranging.argtypes = []
        self.lib.vl53l8cx_py_start_ranging.restype = ctypes.c_int

        self.lib.vl53l8cx_py_stop_ranging.argtypes = []
        self.lib.vl53l8cx_py_stop_ranging.restype = ctypes.c_int

        self.lib.vl53l8cx_py_check_data_ready.argtypes = []
        self.lib.vl53l8cx_py_check_data_ready.restype = ctypes.c_int

        self.lib.vl53l8cx_py_get_data.argtypes = [
            ctypes.POINTER(ctypes.c_int16),
            ctypes.POINTER(ctypes.c_uint8)
        ]
        self.lib.vl53l8cx_py_get_data.restype = ctypes.c_int

        self.lib.vl53l8cx_py_get_data_full.argtypes = [
            ctypes.POINTER(ctypes.c_int16),
            ctypes.POINTER(ctypes.c_uint8),
            ctypes.POINTER(ctypes.c_uint8),
            ctypes.POINTER(ctypes.c_uint8)
        ]
        self.lib.vl53l8cx_py_get_data_full.restype = ctypes.c_int

    def _init_ft232h(self):
        # 1. PyUSB로 U2D2('FTBEQE0K')가 아닌 Adafruit FT232H 탐색
        target_url = None
        for dev in usb.core.find(find_all=True, idVendor=0x0403, idProduct=0x6014):
            try:
                sn = dev.serial_number
            except Exception:
                sn = ""
            if sn != "FTBEQE0K":
                target_url = f"ftdi://ftdi:232h:{dev.bus:x}:{dev.address:x}/1"
                print(f"[FT232H] Found Adafruit FT232H -> {target_url} (Bus:{dev.bus}, Addr:{dev.address})")
                break

        if not target_url:
            raise RuntimeError("Adafruit FT232H를 찾지 못했습니다. USB 연결을 확인하세요.")

        # 2. FTDI SPI Controller 설정
        self.ctrl = SpiController(cs_count=1)
        self.ctrl.configure(target_url)

        # CS0(D3), 2MHz, Mode 0
        self.spi = self.ctrl.get_port(cs=0, freq=2000000, mode=0)

        # LP 핀 리셋 & 웨이크업
        self.gpio = self.ctrl.get_gpio()
        self.gpio.set_direction(self.lp_pin_mask, self.lp_pin_mask)
        print("[FT232H] Resetting VL53L8CX via LP Pin (D4)...")
        self.gpio.write(0x00)
        time.sleep(0.05)
        self.gpio.write(self.lp_pin_mask)
        time.sleep(0.05)
        print("[FT232H] Sensor woke up.")

    def _spi_write_callback(self, reg_addr, p_data, length):
        try:
            # SPI Write: MSB=1 마스킹 (0x8000)
            header = bytes([(reg_addr >> 8) | 0x80, reg_addr & 0xFF])
            payload = ctypes.string_at(p_data, length)
            self.spi.write(header + payload)
            return 0
        except Exception as e:
            print(f"[SPI Write Error] reg=0x{reg_addr:04X}, len={length}: {e}")
            return 1

    def _spi_read_callback(self, reg_addr, p_data, length):
        try:
            # SPI Read: MSB=0 마스킹 (0x7FFF)
            header = bytes([(reg_addr >> 8) & 0x7F, reg_addr & 0xFF])
            # Write then Read 방식 (CS 유지 -> 스트리밍 수신 -> CS 해제)
            # Full-Duplex FIFO 오버런 타임아웃을 원천 차단하여 2KB+ 멀티타겟 데이터 고속 수신
            self.spi.write(header, start=True, stop=False)
            rx = self.spi.read(length, start=False, stop=True)
            ctypes.memmove(p_data, bytes(rx), length)
            return 0
        except Exception as e:
            print(f"[SPI Read Error] reg=0x{reg_addr:04X}, len={length}: {e}")
            return 1

    def _register_callbacks(self):
        # GC 방지를 위해 인스턴스 참조 보관
        self._c_write_cb = self.WRITE_CB_T(self._spi_write_callback)
        self._c_read_cb = self.READ_CB_T(self._spi_read_callback)
        self.lib.vl53l8cx_py_set_callbacks(self._c_write_cb, self._c_read_cb)

    def is_alive(self):
        return bool(self.lib.vl53l8cx_py_is_alive())

    def init(self):
        status = self.lib.vl53l8cx_py_init()
        return status

    def set_resolution_8x8(self):
        # 64: 8x8 mode
        return self.lib.vl53l8cx_py_set_resolution(64)

    def set_resolution_4x4(self):
        # 16: 4x4 mode
        return self.lib.vl53l8cx_py_set_resolution(16)

    def set_ranging_frequency_hz(self, freq_hz):
        return self.lib.vl53l8cx_py_set_ranging_frequency_hz(freq_hz)

    def start_ranging(self):
        return self.lib.vl53l8cx_py_start_ranging()

    def stop_ranging(self):
        return self.lib.vl53l8cx_py_stop_ranging()

    def is_data_ready(self):
        return bool(self.lib.vl53l8cx_py_check_data_ready())

    def get_nb_targets_per_zone(self):
        return self.lib.vl53l8cx_py_get_nb_targets_per_zone()

    def set_target_order_closest(self):
        # 1: Closest target first
        return self.lib.vl53l8cx_py_set_target_order(1)

    def set_target_order_strongest(self):
        # 2: Strongest target first
        return self.lib.vl53l8cx_py_set_target_order(2)

    def get_ranging_data(self):
        """
        Returns:
            distance_mm: list of int values (mm) (length: 64 * nb_targets)
            target_status: list of int values (length: 64 * nb_targets)
        """
        nb_tar = self.get_nb_targets_per_zone()
        total = 64 * nb_tar
        dist_buf = (ctypes.c_int16 * total)()
        status_buf = (ctypes.c_uint8 * total)()

        ret = self.lib.vl53l8cx_py_get_data(dist_buf, status_buf)
        if ret != 0:
            return None, None
        return list(dist_buf), list(status_buf)

    def get_ranging_data_full(self):
        """
        Returns:
            distance_mm: list of (64 * nb_targets) int values (mm)
            target_status: list of (64 * nb_targets) int values
            reflectance: list of (64 * nb_targets) int values (%)
            nb_targets: list of 64 int values (detected count per zone)
        """
        nb_tar = self.get_nb_targets_per_zone()
        total = 64 * nb_tar
        dist_buf = (ctypes.c_int16 * total)()
        status_buf = (ctypes.c_uint8 * total)()
        refl_buf = (ctypes.c_uint8 * total)()
        nb_buf = (ctypes.c_uint8 * 64)()

        ret = self.lib.vl53l8cx_py_get_data_full(dist_buf, status_buf, refl_buf, nb_buf)
        if ret != 0:
            return None, None, None, None
        return list(dist_buf), list(status_buf), list(refl_buf), list(nb_buf)

    def close(self):
        try:
            self.stop_ranging()
        except Exception:
            pass
        if self.ctrl:
            self.ctrl.close()
            print("[FT232H] Connection closed.")
