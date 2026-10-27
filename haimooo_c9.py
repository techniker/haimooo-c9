#!/usr/bin/env python3
"""
Reader/decoder for the Haimooo C9-2AC-G1-USB-ZH2-L multi-axis joystick.

Transport : USB CDC virtual COM port (STM32, VID 0x0483 / PID 0x5740).
            Baud is irrelevant (virtual UART); any value works.
Direction : Device -> host only. Pure streamer at ~8 Hz; no commands needed.

Frame (22 bytes, fixed):
  [0]      0x24  '$'  start byte
  [1:3]    Axis X   uint16 big-endian, 0..1023, center 512
  [3:5]    Axis Y   uint16 big-endian, 0..1023, center 512
  [5:7]    Axis Z   uint16 big-endian, 0..1023, center 512  (grip rotation)
  [7:19]   12 bytes, 0x00 in observed capture (reserved / buttons / extra axes)
  [19:21]  CRC-16/MODBUS over bytes [0:19], big-endian (hi,lo)
  [21]     0x40  '@'  end byte
"""
import serial, sys

PORT = sys.argv[1] if len(sys.argv) > 1 else "/dev/tty.usbmodem2056394E43411"
FRAME_LEN, START, END = 22, 0x24, 0x40

def crc16_modbus(data: bytes) -> int:
    crc = 0xFFFF
    for b in data:
        crc ^= b
        for _ in range(8):
            crc = (crc >> 1) ^ 0xA001 if crc & 1 else crc >> 1
    return crc

def main():
    s = serial.Serial(PORT, 115200, timeout=1)
    buf = bytearray()
    while True:
        buf += s.read(64)
        while True:
            i = buf.find(START)
            if i < 0 or len(buf) - i < FRAME_LEN:
                if i > 0: del buf[:i]
                break
            f = bytes(buf[i:i+FRAME_LEN]); del buf[:i+FRAME_LEN]
            if f[21] != END:
                continue
            crc = (f[19] << 8) | f[20]
            ok = crc16_modbus(f[0:19]) == crc
            x = (f[1] << 8) | f[2]; y = (f[3] << 8) | f[4]; z = (f[5] << 8) | f[6]
            print(f"X={x:4d} Y={y:4d} Z={z:4d}  rsv={f[7:19].hex()}  crc={'OK ' if ok else 'BAD'}")

if __name__ == "__main__":
    main()
