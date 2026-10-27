#!/usr/bin/env python3
"""
Live terminal visualizer for the Haimooo C9-2AC-G1-USB-ZH2-L joystick.

Shows all three axes (bars + XY plane) and the complete 22-byte frame with
change-highlighting, so any button/input in the reserved [7:19] region lights
up the moment it is pressed -- making this double as a button-discovery tool.

Usage:
    python3 haimooo_c9_viz.py [PORT]
    (default PORT: /dev/tty.usbmodem2056394E43411)

Keys:  q = quit    r = reset min/max & change tracking

Frame (22 bytes): 0x24 | X(BE u16) | Y | Z | 12 reserved | CRC16/MODBUS(BE) | 0x40
Axes: 0..1023, center 512.
"""
import curses
import sys
import time

import serial

PORT = sys.argv[1] if len(sys.argv) > 1 else "/dev/tty.usbmodem2056394E43411"
FRAME_LEN, START, END = 22, 0x24, 0x40
AXIS_MAX, AXIS_CENTER = 1023, 512


def crc16_modbus(data: bytes) -> int:
    crc = 0xFFFF
    for b in data:
        crc ^= b
        for _ in range(8):
            crc = (crc >> 1) ^ 0xA001 if crc & 1 else crc >> 1
    return crc


class Decoder:
    """Stateful byte-stream framer: feed bytes, yields validated 22-byte frames."""

    def __init__(self):
        self.buf = bytearray()

    def feed(self, chunk: bytes):
        self.buf += chunk
        while True:
            i = self.buf.find(START)
            if i < 0:
                self.buf.clear()
                return
            if i > 0:
                del self.buf[:i]
            if len(self.buf) < FRAME_LEN:
                return
            frame = bytes(self.buf[:FRAME_LEN])
            # Validate end byte; if wrong, this 0x24 was mid-stream noise.
            if frame[FRAME_LEN - 1] != END:
                del self.buf[0]
                continue
            del self.buf[:FRAME_LEN]
            crc = (frame[19] << 8) | frame[20]
            yield frame, crc16_modbus(frame[0:19]) == crc


def axis_bar(win, y, x, label, value, width):
    """Center-anchored bar: fills from the middle tick toward the value."""
    track = width - 2  # inside the [ ]
    center = track // 2
    pos = round(value / AXIS_MAX * (track - 1))
    cells = [" "] * track
    cells[center] = "|"
    lo, hi = sorted((center, pos))
    for k in range(lo, hi + 1):
        cells[k] = "#"
    cells[pos] = "#"
    dev = value - AXIS_CENTER
    win.addstr(y, x, f"{label} [")
    bar_x = x + 3
    for k, ch in enumerate(cells):
        attr = curses.A_BOLD | curses.color_pair(3) if ch == "#" else (
            curses.color_pair(4) if ch == "|" else 0)
        win.addstr(y, bar_x + k, ch, attr)
    win.addstr(y, bar_x + track, f"] {value:4d}/{AXIS_MAX}  dev {dev:+5d}")


def xy_plane(win, y0, x0, h, w, x, y):
    win.addstr(y0, x0, "+" + "-" * w + "+")
    for r in range(h):
        win.addstr(y0 + 1 + r, x0, "|" + " " * w + "|")
    win.addstr(y0 + 1 + h, x0, "+" + "-" * w + "+")
    cx, cy = w // 2, h // 2
    win.addstr(y0 + 1 + cy, x0 + 1 + cx, "+", curses.color_pair(4))
    px = round(x / AXIS_MAX * (w - 1))
    py = round((AXIS_MAX - y) / AXIS_MAX * (h - 1))  # invert: up = larger Y
    win.addstr(y0 + 1 + py, x0 + 1 + px, "O",
               curses.A_BOLD | curses.color_pair(3))


def run(stdscr, ser):
    curses.curs_set(0)
    stdscr.nodelay(True)
    curses.start_color()
    curses.use_default_colors()
    curses.init_pair(1, curses.COLOR_GREEN, -1)
    curses.init_pair(2, curses.COLOR_RED, -1)
    curses.init_pair(3, curses.COLOR_CYAN, -1)
    curses.init_pair(4, curses.COLOR_YELLOW, -1)

    dec = Decoder()
    last = bytes(FRAME_LEN)
    ever_changed = [False] * FRAME_LEN
    ok = bad = frames = 0
    t_rate = time.time()
    rate = 0.0
    frames_since = 0

    while True:
        ch = stdscr.getch()
        if ch in (ord("q"), ord("Q")):
            return
        if ch in (ord("r"), ord("R")):
            ever_changed = [False] * FRAME_LEN
            ok = bad = 0

        chunk = ser.read(256)
        if chunk:
            for frame, good in dec.feed(chunk):
                frames += 1
                frames_since += 1
                if good:
                    ok += 1
                    for k in range(FRAME_LEN):
                        if frame[k] != last[k]:
                            ever_changed[k] = True
                    last = frame
                else:
                    bad += 1

        now = time.time()
        if now - t_rate >= 0.5:
            rate = frames_since / (now - t_rate)
            frames_since = 0
            t_rate = now

        x = (last[1] << 8) | last[2]
        y = (last[3] << 8) | last[4]
        z = (last[5] << 8) | last[6]

        stdscr.erase()
        rows, cols = stdscr.getmaxyx()
        barw = max(20, min(48, cols - 30))

        stdscr.addstr(0, 2, "Haimooo C9  Joystick Monitor", curses.A_BOLD)
        stdscr.addstr(0, max(34, cols - 44),
                      f"{rate:5.1f} Hz   CRC {ok} ok / ", curses.color_pair(1))
        stdscr.addstr(f"{bad} bad",
                      curses.color_pair(2) if bad else curses.color_pair(1))
        stdscr.addstr(1, 2, f"port {PORT}    q=quit  r=reset", curses.A_DIM)

        axis_bar(stdscr, 3, 2, "X", x, barw)
        axis_bar(stdscr, 4, 2, "Y", y, barw)
        axis_bar(stdscr, 5, 2, "Z", z, barw)

        stdscr.addstr(7, 2, "XY plane  (O=stick  +=center):")
        xy_plane(stdscr, 8, 4, 9, 30, x, y)

        # Full raw frame with change highlighting.
        row = 19
        stdscr.addstr(row, 2, "Raw frame (red = changed since start; "
                              "watch [07..18] for buttons):")
        for k in range(FRAME_LEN):
            r, c = divmod(k, 11)
            yy = row + 1 + r
            xx = 4 + c * 7
            tag = {0: "$", 21: "@"}.get(k, "")
            attr = curses.A_BOLD | curses.color_pair(2) if ever_changed[k] else 0
            if k in (0, 21):
                attr = curses.color_pair(4)
            stdscr.addstr(yy, xx, f"{k:02d}:{last[k]:02X}{tag}", attr)

        rsv = last[7:19]
        active = [f"[{7 + i}]=0x{b:02X}" for i, b in enumerate(rsv) if b]
        stdscr.addstr(row + 4, 2, "Reserved [07..18]: " + rsv.hex(" "))
        stdscr.addstr(row + 5, 2, "INPUT ACTIVE: " + (
            "  ".join(active) if active else "(none -- press buttons to map)"),
            curses.A_BOLD | curses.color_pair(2) if active
            else curses.color_pair(1))

        stdscr.refresh()
        time.sleep(0.01)


def main():
    try:
        ser = serial.Serial(PORT, 115200, timeout=0.05)
    except serial.SerialException as e:
        print(f"Could not open {PORT}: {e}", file=sys.stderr)
        sys.exit(1)
    try:
        curses.wrapper(run, ser)
    finally:
        ser.close()


if __name__ == "__main__":
    main()
