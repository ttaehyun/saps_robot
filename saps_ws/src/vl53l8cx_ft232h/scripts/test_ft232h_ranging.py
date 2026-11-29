#!/usr/bin/env python3
"""
Test VL53L8CX 8x8 ToF Sensor Ranging via FT232H SPI
"""

import sys
import os
import time

# 현재 디렉토리 모듈 로드 지원
sys.path.append(os.path.dirname(os.path.abspath(__file__)))
from vl53l8cx_ft232h import VL53L8CX

def format_grid(distances, statuses):
    lines = []
    lines.append("=" * 66)
    lines.append("        VL53L8CX 8x8 Distance Matrix (Unit: mm)")
    lines.append("=" * 66)
    
    # Valid Status: 5, 6, 9, 10, 12, 13
    # 255: No target, 4: Wrap-around/low signal
    valid_statuses = (5, 6, 9, 10, 12, 13)

    for row in range(8):
        row_str = " | "
        for col in range(8):
            idx = row * 8 + col
            d = distances[idx]
            s = statuses[idx]

            if s in valid_statuses and d > 30:
                # 30mm 이상 유효 타겟
                row_str += f"{d:5d} "
            elif s in valid_statuses:
                # 근접 유효 타겟
                row_str += f"~{d:4d} "
            elif s == 255:
                row_str += "  --- "
            else:
                row_str += f" ({s:2d}) "
        row_str += "|"
        lines.append(row_str)

    lines.append("=" * 66)
    return "\n".join(lines)

def main():
    print("[Main] Initializing FT232H and VL53L8CX...")
    try:
        tof = VL53L8CX()
    except Exception as e:
        print(f"[Main Error] {e}")
        return 1

    try:
        # 1. Alive check
        print("[Main] Checking if VL53L8CX is alive...")
        if not tof.is_alive():
            print("[Main Error] VL53L8CX is not alive! Check wiring and power.")
            return 1
        print("[Main] ✓ Sensor is alive! (Device ID: 0xF0, Rev: 0x0C)")

        # 2. Firmware upload & Sensor Init
        print("\n[Main] Starting sensor initialization and firmware upload (84KB)...")
        t0 = time.time()
        status = tof.init()
        dt = time.time() - t0
        if status != 0:
            print(f"[Main Error] ❌ Sensor init failed with status: {status}")
            return 1
        print(f"[Main] ✓ Firmware upload & Sensor init SUCCESS! (took {dt:.2f}s)")

        # 3. Configure 8x8 Mode & 15Hz
        print("[Main] Setting 8x8 resolution...")
        tof.set_resolution_8x8()
        print("[Main] Setting ranging frequency to 15Hz...")
        tof.set_ranging_frequency_hz(15)

        # 4. Start Ranging
        print("[Main] Starting ranging...")
        tof.start_ranging()
        print("[Main] ✓ Ranging started! Reading frames (Ctrl+C to stop)...")

        frame_count = 0
        while frame_count < 10:
            if tof.is_data_ready():
                distances, statuses = tof.get_ranging_data()
                if distances is not None:
                    frame_count += 1
                    valid_cnt = sum(1 for d, s in zip(distances, statuses) if s in (5, 6, 9, 10, 12, 13) and d > 30)
                    print(f"\n[Frame #{frame_count}] Valid Targets: {valid_cnt}/64")
                    print(format_grid(distances, statuses))
            time.sleep(0.02)

        print("\n[Main] Test successfully finished!")

    except KeyboardInterrupt:
        print("\n[Main] Stopped by user.")
    finally:
        tof.close()

    return 0

if __name__ == "__main__":
    sys.exit(main())
