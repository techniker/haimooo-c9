#!/usr/bin/env python3
"""
Haimooo C9 joystick -> system input.  Calibrate, configure, and emulate.

A single friendly tool for the Haimooo C9-2AC-G1-USB-ZH2-L multi-axis joystick.
Runs on macOS, Linux (incl. Raspberry Pi), and Windows.

Quick start
-----------
    python3 haimooo_c9_controller.py            # launch the curses GUI
    python3 haimooo_c9_controller.py run        # run headless from saved config
    python3 haimooo_c9_controller.py calibrate  # CLI calibration wizard

Modes (set in the GUI or c9config.json)
    mouse     X/Y -> cursor, Z -> scroll, the 2 buttons -> left/right click
    keyboard  X/Y/Z -> keys, buttons -> keys
    gamepad   real virtual HID gamepad via uinput  (Linux/Raspberry Pi only)

Speed and reaction curve are adjustable live in the GUI and in the config.
The 2 buttons live in the still-unmapped reserved bytes; use the GUI's
"detect buttons" (or `inputs`) to discover which bit each one toggles.

Raspberry Pi
------------
    sudo apt install python3-evdev          # gamepad backend
    sudo usermod -aG input $USER            # access /dev/uinput (re-login)
    python3 haimooo_c9_controller.py run    # headless joystick->gamepad bridge
See README.md for a systemd service and udev rule.

Frame (22 bytes): 0x24 | X(BE u16) | Y | Z | 12 reserved | CRC16/MODBUS(BE) | 0x40
"""
import argparse
import glob
import json
import os
import platform
import re
import sys
import time

import serial

CONFIG_DEFAULT = "c9config.json"
CALIB_DEFAULT = "calib.json"
FRAME_LEN, START, END = 22, 0x24, 0x40
AXIS_MAX, AXIS_CENTER = 1023, 512
AXES = ("X", "Y", "Z")
AXIS_BYTES = {"X": (1, 2), "Y": (3, 4), "Z": (5, 6)}
DEFAULT_DEADZONE = 0.08
VID, PID = 0x0483, 0x5740


# ============================================================ protocol ========
def crc16_modbus(data: bytes) -> int:
    crc = 0xFFFF
    for b in data:
        crc ^= b
        for _ in range(8):
            crc = (crc >> 1) ^ 0xA001 if crc & 1 else crc >> 1
    return crc


class Decoder:
    def __init__(self):
        self.buf = bytearray()

    def feed(self, chunk):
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
            if frame[FRAME_LEN - 1] != END:
                del self.buf[0]
                continue
            del self.buf[:FRAME_LEN]
            crc = (frame[19] << 8) | frame[20]
            if crc16_modbus(frame[0:19]) == crc:
                yield frame


# ============================================================ serial port =====
def find_port(preferred=None):
    """Locate the joystick: prefer an explicit path, then match the STM32 CDC
    VID/PID, then fall back to common device-node patterns (Pi = /dev/ttyACM*)."""
    if preferred and os.path.exists(preferred):
        return preferred
    try:
        from serial.tools import list_ports
        for p in list_ports.comports():
            if p.vid == VID and p.pid == PID:
                return p.device
    except Exception:
        pass
    for pat in ("/dev/tty.usbmodem*", "/dev/ttyACM*", "/dev/tty.usbserial*",
                "/dev/ttyUSB*"):
        hits = sorted(glob.glob(pat))
        if hits:
            return hits[0]
    return preferred


def open_port(port, timeout=0.01):
    # Non-zero timeout: pyserial's timeout=0 path raises spurious read errors on
    # macOS CDC ports.
    port = find_port(port)
    if not port:
        sys.exit("No joystick port found. Plug it in or pass --port /dev/ttyACM0")
    try:
        return serial.Serial(port, 115200, timeout=timeout)
    except serial.SerialException as e:
        sys.exit(f"Could not open {port}: {e}")


def safe_read(ser, n=256):
    try:
        return ser.read(n)
    except serial.SerialException:
        return b""


def read_one_frame(ser, dec, deadline=2.0):
    t = time.time()
    while time.time() - t < deadline:
        for f in dec.feed(safe_read(ser)):
            return f
    return None


# ====================================================== sources / curves ======
_BIT_RE = re.compile(r"^byte(\d+)\.(\d+)$")
_BYTE_RE = re.compile(r"^byte(\d+)$")


def axis_raw(frame, name):
    hi, lo = AXIS_BYTES[name]
    return (frame[hi] << 8) | frame[lo]


def source_raw(frame, name):
    if name in AXES:
        return axis_raw(frame, name)
    m = _BIT_RE.match(name)
    if m:
        return (frame[int(m.group(1))] >> int(m.group(2))) & 1
    m = _BYTE_RE.match(name)
    if m:
        return frame[int(m.group(1))]
    raise ValueError(f"unknown source '{name}'")


def default_axis_cal():
    return {"center": AXIS_CENTER, "min": 0, "max": AXIS_MAX, "deadzone": DEFAULT_DEADZONE}


def normalize_axis(raw, cal):
    c, mn, mx = cal["center"], cal["min"], cal["max"]
    dz = cal.get("deadzone", DEFAULT_DEADZONE)
    n = (raw - c) / max(1, (mx - c)) if raw >= c else (raw - c) / max(1, (c - mn))
    n = max(-1.0, min(1.0, n))
    if abs(n) < dz:
        return 0.0
    return (abs(n) - dz) / (1 - dz) * (1 if n > 0 else -1)


def source_value(frame, name, calib):
    raw = source_raw(frame, name)
    if name in AXES:
        return normalize_axis(raw, calib.get(name, default_axis_cal())), raw, True
    if _BIT_RE.match(name):
        return float(raw), raw, False
    return raw / 255.0, raw, False


def response(n, curve):
    """Power-law reaction curve: out = sign(n)*|n|**curve, endpoints pinned.
    curve 1.0 = linear; >1 = gentle near center (precise); <1 = twitchy."""
    if n == 0.0:
        return 0.0
    a = min(1.0, abs(n))
    return (a ** curve) * (1.0 if n > 0 else -1.0)


def binding_curve(spec, override=None):
    if override is not None:
        return override
    if "curve" in spec:
        return spec["curve"]
    if "expo" in spec:                       # legacy alias: 0 -> 1.0, 1 -> 3.0
        return 1.0 + 2.0 * spec["expo"]
    return 1.5


# ============================================================ backends =========
class KeyboardMouseBackend:
    def __init__(self):
        from pynput.keyboard import Controller as KC, Key
        from pynput.mouse import Controller as MC, Button
        self.kb, self.mouse = KC(), MC()
        self.Key, self.Button = Key, Button
        self._keys, self._btns = set(), set()
        self._special = {
            "space": Key.space, "enter": Key.enter, "return": Key.enter,
            "esc": Key.esc, "tab": Key.tab, "backspace": Key.backspace,
            "up": Key.up, "down": Key.down, "left": Key.left, "right": Key.right,
            "shift": Key.shift, "ctrl": Key.ctrl, "alt": Key.alt, "cmd": Key.cmd,
        }

    def _k(self, name):
        return self._special.get(name.lower(), name) if len(name) > 1 else name

    def key(self, name, down):
        if down and name not in self._keys:
            self.kb.press(self._k(name)); self._keys.add(name)
        elif not down and name in self._keys:
            self.kb.release(self._k(name)); self._keys.discard(name)

    def mouse_move(self, dx, dy):
        if dx or dy:
            self.mouse.move(dx, dy)

    def scroll(self, dy):
        if dy:
            self.mouse.scroll(0, dy)

    def click(self, button, down):
        b = {"left": self.Button.left, "right": self.Button.right,
             "middle": self.Button.middle}.get(button, self.Button.left)
        if down and button not in self._btns:
            self.mouse.press(b); self._btns.add(button)
        elif not down and button in self._btns:
            self.mouse.release(b); self._btns.discard(button)

    def flush(self):
        pass

    def close(self):
        for n in list(self._keys):
            self.key(n, False)
        for n in list(self._btns):
            self.click(n, False)


class GamepadBackend:
    """Real virtual HID gamepad via uinput (Linux / Raspberry Pi)."""
    def __init__(self):
        from evdev import UInput, AbsInfo, ecodes as e
        self.e = e
        self._axis = {"x": e.ABS_X, "y": e.ABS_Y, "z": e.ABS_Z,
                      "rx": e.ABS_RX, "ry": e.ABS_RY, "rz": e.ABS_RZ}
        self._btn = {"a": e.BTN_SOUTH, "b": e.BTN_EAST, "x": e.BTN_NORTH,
                     "y": e.BTN_WEST, "lb": e.BTN_TL, "rb": e.BTN_TR,
                     "back": e.BTN_SELECT, "start": e.BTN_START,
                     "thumbl": e.BTN_THUMBL, "thumbr": e.BTN_THUMBR}
        ai = AbsInfo(value=0, min=-32767, max=32767, fuzz=0, flat=0, resolution=0)
        caps = {e.EV_ABS: [(c, ai) for c in self._axis.values()],
                e.EV_KEY: list(self._btn.values())}
        self.ui = UInput(caps, name="Haimooo C9 Virtual Gamepad",
                         vendor=VID, product=PID, version=1)
        self._bstate = {}

    def gpad_axis(self, axis, norm):
        self.ui.write(self.e.EV_ABS, self._axis[axis], int(norm * 32767))

    def gpad_button(self, button, down):
        if self._bstate.get(button) != down:
            self.ui.write(self.e.EV_KEY, self._btn[button], 1 if down else 0)
            self._bstate[button] = down

    def flush(self):
        self.ui.syn()

    def close(self):
        for b, st in list(self._bstate.items()):
            if st:
                self.gpad_button(b, False)
        self.flush()
        self.ui.close()


class DryRunBackend:
    def __init__(self):
        self.keys, self.btns, self.gbtns = set(), set(), set()
        self.dx = self.dy = self.scr = 0
        self.gaxes = {}

    def key(self, n, d):
        self.keys.add(n) if d else self.keys.discard(n)

    def mouse_move(self, dx, dy):
        self.dx += dx; self.dy += dy

    def scroll(self, dy):
        self.scr += dy

    def click(self, b, d):
        self.btns.add(b) if d else self.btns.discard(b)

    def gpad_axis(self, a, n):
        self.gaxes[a] = round(n, 2)

    def gpad_button(self, b, d):
        self.gbtns.add(b) if d else self.gbtns.discard(b)

    def flush(self):
        pass

    def summary(self):
        p = []
        if self.dx or self.dy:
            p.append(f"mouseΔ({self.dx:+d},{self.dy:+d})")
        if self.scr:
            p.append(f"scroll{self.scr:+d}")
        if self.keys:
            p.append("keys[" + ",".join(sorted(self.keys)) + "]")
        if self.btns:
            p.append("click[" + ",".join(sorted(self.btns)) + "]")
        if self.gaxes:
            p.append("gpad " + " ".join(f"{k}={v}" for k, v in self.gaxes.items()))
        if self.gbtns:
            p.append("gbtn[" + ",".join(sorted(self.gbtns)) + "]")
        s = "  ".join(p) if p else "(idle)"
        self.dx = self.dy = self.scr = 0
        return s

    def close(self):
        pass


class Router:
    def __init__(self, need_kbm, need_gpad, dry, quiet=False):
        self.dry = DryRunBackend() if dry else None
        self.kbm = self.gp = None
        self.warnings = []
        if not dry:
            if need_kbm:
                try:
                    self.kbm = KeyboardMouseBackend()
                except Exception as ex:
                    self.warnings.append(f"keyboard/mouse backend unavailable: {ex}")
            if need_gpad:
                if platform.system() == "Linux":
                    try:
                        self.gp = GamepadBackend()
                    except Exception as ex:
                        self.warnings.append(f"gamepad backend unavailable: {ex}")
                else:
                    self.warnings.append("gamepad mode needs Linux/uinput; "
                                         f"unavailable on {platform.system()}.")
        if self.warnings and not quiet:
            for w in self.warnings:
                print(f"[warn] {w}")

    def _km(self):
        return self.dry or self.kbm

    def key(self, n, d):
        b = self._km()
        if b: b.key(n, d)

    def mouse_move(self, dx, dy):
        b = self._km()
        if b: b.mouse_move(dx, dy)

    def scroll(self, dy):
        b = self._km()
        if b: b.scroll(dy)

    def click(self, btn, d):
        b = self._km()
        if b: b.click(btn, d)

    def gpad_axis(self, a, n):
        b = self.dry or self.gp
        if b: b.gpad_axis(a, n)

    def gpad_button(self, btn, d):
        b = self.dry or self.gp
        if b: b.gpad_button(btn, d)

    def flush(self):
        for b in (self.dry, self.kbm, self.gp):
            if b: b.flush()

    def close(self):
        for b in (self.dry, self.kbm, self.gp):
            if b: b.close()


# ============================================================ bindings =========
class Binding:
    KBM_MODES = {"key", "mouse_x", "mouse_y", "scroll", "click"}
    GPAD_MODES = {"gpad_axis", "gpad_button"}

    def __init__(self, spec):
        self.spec = spec
        self.source = spec["source"]
        self.mode = spec["mode"]
        self.acc = 0.0

    def apply(self, frame, calib, dt, router, speed=1.0, curve=None):
        norm, raw, is_axis = source_value(frame, self.source, calib)
        s, m = self.spec, self.mode
        if m == "mouse_x":
            inv = -1 if s.get("invert", False) else 1
            self._motion(norm * inv, s, dt, lambda d: router.mouse_move(d, 0),
                         speed, curve)
        elif m == "mouse_y":
            inv = -1 if s.get("invert", True) else 1
            self._motion(norm * inv, s, dt, lambda d: router.mouse_move(0, d),
                         speed, curve)
        elif m == "scroll":
            inv = -1 if s.get("invert", False) else 1
            self._motion(norm * inv, s, dt, lambda d: router.scroll(d),
                         speed, curve, default_gain=12.0)
        elif m == "key":
            self._digital_pair(norm, raw, is_axis, s, router.key)
        elif m == "click":
            router.click(s.get("button", "left"),
                         self._active(norm, raw, is_axis, s))
        elif m == "gpad_axis":
            inv = -1 if s.get("invert", False) else 1
            v = norm * inv if is_axis else (norm * 2 - 1) * inv
            router.gpad_axis(s.get("axis", "x"), max(-1.0, min(1.0, v)))
        elif m == "gpad_button":
            router.gpad_button(s.get("button", "a"),
                               self._active(norm, raw, is_axis, s))

    def _motion(self, n, s, dt, emit, speed, curve_override, default_gain=700.0):
        gain = s.get("gain", default_gain) * speed
        vel = gain * response(n, binding_curve(s, curve_override))
        self.acc += vel * dt
        step = int(self.acc)
        if step:
            self.acc -= step
            emit(step)

    def _active(self, norm, raw, is_axis, s):
        if is_axis:
            return abs(norm) >= s.get("threshold", 0.5)
        return raw >= s.get("threshold_raw", 1)

    def _digital_pair(self, norm, raw, is_axis, s, key_fn):
        if is_axis:
            thr = s.get("threshold", 0.5)
            if s.get("neg"):
                key_fn(s["neg"], norm <= -thr)
            if s.get("pos"):
                key_fn(s["pos"], norm >= thr)
        else:
            k = s.get("pos") or s.get("key")
            if k:
                key_fn(k, raw >= s.get("threshold_raw", 1))


# ============================================================ profile ==========
def default_profile():
    return {
        "mode": "gamepad" if (platform.system() == "Linux"
                              and not os.environ.get("DISPLAY")) else "mouse",
        "speed": 700,            # mouse px/s at full deflection
        "scroll_speed": 12,      # lines/s at full deflection
        "curve": 1.5,            # reaction-curve exponent (1=linear)
        "invert_x": False,
        "invert_y": True,        # stick up -> cursor up
        "deadzone": DEFAULT_DEADZONE,
        "scroll_from_z": True,
        "axis_keys": {"X": ["a", "d"], "Y": ["w", "s"], "Z": ["q", "e"]},
        "buttons": {
            "b1": {"source": "byte7.0", "mouse": "left", "key": "space", "gpad": "a"},
            "b2": {"source": "byte7.1", "mouse": "right", "key": "e", "gpad": "b"},
        },
    }


def load_profile(path):
    try:
        with open(path) as fh:
            p = json.load(fh)
        base = default_profile()
        base.update(p)
        for k in ("buttons", "axis_keys"):  # deep-ish merge
            if isinstance(p.get(k), dict):
                merged = default_profile()[k]; merged.update(p[k]); base[k] = merged
        return base
    except FileNotFoundError:
        return default_profile()


def save_profile(path, profile):
    with open(path, "w") as fh:
        json.dump(profile, fh, indent=2)


def load_calib(path):
    try:
        with open(path) as fh:
            return json.load(fh)
    except FileNotFoundError:
        return {a: default_axis_cal() for a in AXES}


def build_bindings(profile):
    """Translate the friendly profile into low-level Binding objects."""
    m = profile["mode"]
    sp, cv = profile["speed"], profile["curve"]
    b = []
    if m == "mouse":
        b.append(Binding({"source": "X", "mode": "mouse_x", "gain": sp,
                          "curve": cv, "invert": profile["invert_x"]}))
        b.append(Binding({"source": "Y", "mode": "mouse_y", "gain": sp,
                          "curve": cv, "invert": profile["invert_y"]}))
        if profile.get("scroll_from_z", True):
            b.append(Binding({"source": "Z", "mode": "scroll",
                              "gain": profile["scroll_speed"], "curve": cv}))
        for key in ("b1", "b2"):
            btn = profile["buttons"][key]
            if btn.get("source") and btn.get("mouse"):
                b.append(Binding({"source": btn["source"], "mode": "click",
                                  "button": btn["mouse"]}))
    elif m == "keyboard":
        for ax in AXES:
            neg, pos = profile["axis_keys"].get(ax, [None, None])[:2]
            if neg or pos:
                b.append(Binding({"source": ax, "mode": "key", "neg": neg,
                                  "pos": pos, "threshold": 0.5}))
        for key in ("b1", "b2"):
            btn = profile["buttons"][key]
            if btn.get("source") and btn.get("key"):
                b.append(Binding({"source": btn["source"], "mode": "key",
                                  "pos": btn["key"]}))
    elif m == "gamepad":
        for ax, gax in (("X", "x"), ("Y", "y"), ("Z", "z")):
            inv = profile["invert_x"] if ax == "X" else (
                profile["invert_y"] if ax == "Y" else False)
            b.append(Binding({"source": ax, "mode": "gpad_axis", "axis": gax,
                              "invert": inv}))
        for key in ("b1", "b2"):
            btn = profile["buttons"][key]
            if btn.get("source") and btn.get("gpad"):
                b.append(Binding({"source": btn["source"], "mode": "gpad_button",
                                  "button": btn["gpad"]}))
    return b


def apply_deadzone(calib, dz):
    out = {a: dict(calib.get(a, default_axis_cal())) for a in AXES}
    for a in AXES:
        out[a]["deadzone"] = dz
    return out


# ============================================================ CLI cmds =========
def cmd_calibrate(args):
    ser, dec = open_port(args.port), Decoder()
    print("=== Calibration ===")
    input("1) Center the stick and release it, then press Enter...")
    acc = {a: [] for a in AXES}
    for _ in range(40):
        f = read_one_frame(ser, dec)
        if f:
            for a in AXES:
                acc[a].append(axis_raw(f, a))
        time.sleep(0.01)
    center = {a: round(sum(v) / len(v)) for a, v in acc.items() if v}
    print(f"   center = {center}")
    dur = args.seconds
    input(f"2) Move EVERY axis to its extremes. Press Enter for a {dur}s capture...")
    mn = {a: 4096 for a in AXES}; mx = {a: -1 for a in AXES}
    t0 = time.time()
    while time.time() - t0 < dur:
        f = read_one_frame(ser, dec, deadline=0.2)
        if f:
            for a in AXES:
                v = axis_raw(f, a)
                mn[a] = min(mn[a], v); mx[a] = max(mx[a], v)
            sys.stdout.write("\r\033[K  " + "  ".join(
                f"{a}:{mn[a]:4d}..{mx[a]:4d}" for a in AXES)
                + f"   {dur - (time.time() - t0):3.0f}s")
            sys.stdout.flush()
    print()
    ser.close()
    try:
        dz = float(input(f"3) Deadzone [{DEFAULT_DEADZONE}]: ") or DEFAULT_DEADZONE)
    except ValueError:
        dz = DEFAULT_DEADZONE
    calib = {a: {"center": center.get(a, AXIS_CENTER),
                 "min": mn[a] if mx[a] >= 0 else 0,
                 "max": mx[a] if mx[a] >= 0 else AXIS_MAX, "deadzone": dz} for a in AXES}
    save_profile(args.out, calib)
    print(f"Saved -> {args.out}\n{json.dumps(calib, indent=2)}")


def cmd_inputs(args):
    ser, dec = open_port(args.port), Decoder()
    calib = load_calib(args.calib)
    print("Live sources (Ctrl-C to stop). Watch byte7..18 for buttons.")
    try:
        while True:
            f = read_one_frame(ser, dec, deadline=0.2)
            if not f:
                continue
            ax = "  ".join(f"{a}={normalize_axis(axis_raw(f, a), calib.get(a, default_axis_cal())):+.2f}"
                           f"({axis_raw(f, a):4d})" for a in AXES)
            rsv = " ".join(f"\033[31m{f[k]:02X}\033[0m" if f[k] else f"{f[k]:02X}"
                           for k in range(7, 19))
            sys.stdout.write(f"\r\033[K{ax}   rsv[7..18]: {rsv}")
            sys.stdout.flush()
    except KeyboardInterrupt:
        print()
    finally:
        ser.close()


def cmd_run(args):
    profile = load_profile(args.config)
    if args.mode:
        profile["mode"] = args.mode
    if args.speed is not None:
        profile["speed"] = args.speed
    if args.curve is not None:
        profile["curve"] = args.curve
    calib = apply_deadzone(load_calib(args.calib), profile["deadzone"])
    bindings = build_bindings(profile)
    need_kbm = any(b.mode in Binding.KBM_MODES for b in bindings)
    need_gpad = any(b.mode in Binding.GPAD_MODES for b in bindings)
    router = Router(need_kbm, need_gpad, args.dry_run)
    ser, dec = open_port(args.port), Decoder()
    last = None
    print(f"mode={profile['mode']} speed={profile['speed']} curve={profile['curve']}"
          f"  {len(bindings)} binding(s).  Ctrl-C to stop."
          + ("  [DRY-RUN]" if args.dry_run else ""))
    if need_kbm and not args.dry_run and platform.system() == "Darwin":
        print("[macOS] grant Terminal Accessibility permission if nothing moves.")
    tick = 1.0 / args.rate
    t_prev = time.perf_counter()
    try:
        while True:
            for f in dec.feed(safe_read(ser)):
                last = f
            now = time.perf_counter()
            dt = now - t_prev
            t_prev = now
            if last is not None:
                for b in bindings:
                    b.apply(last, calib, dt, router)
                router.flush()
                if args.dry_run and router.dry:
                    sys.stdout.write("\r\033[KDRY-RUN  " + router.dry.summary())
                    sys.stdout.flush()
            sleep = tick - (time.perf_counter() - now)
            if sleep > 0:
                time.sleep(sleep)
    except KeyboardInterrupt:
        pass
    finally:
        router.close()
        ser.close()
        print("\nStopped; released all inputs.")


# ============================================================ curses GUI =======
def cmd_gui(args):
    try:
        import curses
    except ImportError:
        sys.exit("curses not available on this platform.")
    gui = Gui(args)
    curses.wrapper(gui.loop)
    if gui.exit_msg:
        print(gui.exit_msg)


class Gui:
    def __init__(self, args):
        self.args = args
        self.profile = load_profile(args.config)
        self.calib = load_calib(args.calib)
        self.dec = Decoder()
        self.ser = None
        self.last = self._centered_frame()
        self.frames = 0
        self.rate = 0.0
        self._rt0 = None
        self._rframes = 0
        self.crc_ok = self.crc_bad = 0
        self.status = "ready"
        self.exit_msg = ""
        self.sel = 0
        self.live = False
        self.router = None
        self.bindings = []
        self.mode_state = "idle"   # idle | cal_center | cal_range | detect
        self.mode_until = 0.0
        self.cal_acc = {a: [] for a in AXES}
        self.cal_mn = {a: 4096 for a in AXES}
        self.cal_mx = {a: -1 for a in AXES}
        self.detect_seen = []
        self.bit_baseline = None
        self._dirty = False
        self.fields = self._build_fields()

    @staticmethod
    def _centered_frame():
        f = bytearray(FRAME_LEN); f[0] = START; f[FRAME_LEN - 1] = END
        for hi, lo in AXIS_BYTES.values():
            f[hi], f[lo] = AXIS_CENTER >> 8, AXIS_CENTER & 0xFF
        return bytes(f)

    # -- profile <-> editable fields ----------------------------------------
    def _build_fields(self):
        p = self.profile
        f = [
            {"k": "mode", "label": "Mode", "type": "choice",
             "choices": ["mouse", "keyboard", "gamepad"]},
            {"k": "speed", "label": "Speed", "type": "int", "min": 0,
             "max": 4000, "step": 25, "unit": "px/s"},
            {"k": "curve", "label": "Reaction curve gamma", "type": "float",
             "min": 0.2, "max": 4.0, "step": 0.1},
            {"k": "invert_x", "label": "Invert X", "type": "bool"},
            {"k": "invert_y", "label": "Invert Y", "type": "bool"},
            {"k": "deadzone", "label": "Deadzone", "type": "float", "min": 0.0,
             "max": 0.4, "step": 0.01},
            {"k": "scroll_from_z", "label": "Z -> scroll (mouse)", "type": "bool"},
            {"k": "b1", "label": "Button 1", "type": "button"},
            {"k": "b2", "label": "Button 2", "type": "button"},
        ]
        return f

    def _btn_targets(self):
        return {"mouse": ["left", "right", "middle"],
                "keyboard": ["space", "enter", "e", "f", "shift", "ctrl"],
                "gamepad": ["a", "b", "x", "y", "lb", "rb", "start", "back"]}[
            self.profile["mode"]]

    def _btn_target_key(self):
        return {"mouse": "mouse", "keyboard": "key", "gamepad": "gpad"}[
            self.profile["mode"]]

    def adjust(self, field, direction):
        p = self.profile
        t = field["type"]
        k = field["k"]
        if t == "bool":
            p[k] = not p[k]
        elif t == "choice":
            i = field["choices"].index(p[k])
            p[k] = field["choices"][(i + direction) % len(field["choices"])]
        elif t in ("int", "float"):
            v = p[k] + direction * field["step"]
            v = max(field["min"], min(field["max"], v))
            p[k] = round(v, 2) if t == "float" else int(v)
        elif t == "button":
            tgt_key = self._btn_target_key()
            choices = self._btn_targets()
            cur = p["buttons"][k].get(tgt_key, choices[0])
            i = choices.index(cur) if cur in choices else 0
            p["buttons"][k][tgt_key] = choices[(i + direction) % len(choices)]
        self._dirty = True
        self.status = "edited (unsaved)"

    def field_value_str(self, field):
        p = self.profile
        k = field["k"]
        if field["type"] == "button":
            b = p["buttons"][k]
            tgt = b.get(self._btn_target_key(), "-")
            return f"{tgt:<6} (src {b.get('source', '?')})"
        v = p[k]
        if field["type"] == "bool":
            return "on" if v else "off"
        return f"{v}{(' ' + field.get('unit', '')) if field.get('unit') else ''}"

    # -- serial + emulation --------------------------------------------------
    def rebuild(self):
        self._calib_rt = apply_deadzone(self.calib, self.profile["deadzone"])
        self.bindings = build_bindings(self.profile)
        need_kbm = any(b.mode in Binding.KBM_MODES for b in self.bindings)
        need_gpad = any(b.mode in Binding.GPAD_MODES for b in self.bindings)
        sig = (need_kbm, need_gpad, self.live)
        # Only (re)create the backend when its requirements change, so live
        # speed/curve tuning never re-enumerates a virtual gamepad.
        if getattr(self, "_router_sig", None) == sig and self.router:
            return
        if self.router:
            self.router.close()
        self.router = Router(need_kbm, need_gpad, dry=not self.live, quiet=True)
        self._router_sig = sig
        if self.router.warnings:
            self.status = self.router.warnings[0]
            if self.live:                       # fall back to dry-run
                self.live = False
                self.router.close()
                self.router = Router(need_kbm, need_gpad, dry=True, quiet=True)
                self._router_sig = (need_kbm, need_gpad, False)

    # -- main loop -----------------------------------------------------------
    def loop(self, stdscr):
        import curses
        self.curses = curses
        curses.curs_set(0)
        stdscr.nodelay(True)
        stdscr.keypad(True)          # decode arrow keys to curses.KEY_*
        stdscr.timeout(20)
        curses.start_color(); curses.use_default_colors()
        for i, fg in enumerate((curses.COLOR_GREEN, curses.COLOR_RED,
                                curses.COLOR_CYAN, curses.COLOR_YELLOW), 1):
            curses.init_pair(i, fg, -1)
        try:
            self.ser = open_port(self.args.port)
        except SystemExit as e:
            self.exit_msg = str(e); return
        self.rebuild()
        t_prev = time.perf_counter()
        while True:
            ch = stdscr.getch()
            if not self.handle_key(ch):
                break
            for f in self.dec.feed(safe_read(self.ser)):
                self.last = f; self.frames += 1; self._rframes += 1
                self.crc_ok += 1
            now = time.perf_counter()
            dt = now - t_prev; t_prev = now
            self.update_modes(now)
            self.drive(dt)
            self.update_rate(now)
            self.draw(stdscr)
        if self.router:
            self.router.close()
        if self.ser:
            self.ser.close()

    def update_rate(self, now):
        if self._rt0 is None:
            self._rt0 = now
        if now - self._rt0 >= 0.5:
            self.rate = self._rframes / (now - self._rt0)
            self._rframes = 0; self._rt0 = now

    def drive(self, dt):
        if self.mode_state != "idle":
            return
        for b in self.bindings:
            b.apply(self.last, self._calib_rt, dt, self.router)
        self.router.flush()

    def update_modes(self, now):
        f = self.last
        if self.mode_state == "cal_center":
            for a in AXES:
                self.cal_acc[a].append(axis_raw(f, a))
            if now >= self.mode_until:
                for a in AXES:
                    if self.cal_acc[a]:
                        self.calib.setdefault(a, default_axis_cal())["center"] = \
                            round(sum(self.cal_acc[a]) / len(self.cal_acc[a]))
                self.mode_state = "cal_range"
                self.mode_until = now + 8.0
                self.status = "CALIBRATE: move every axis to its extremes!"
        elif self.mode_state == "cal_range":
            for a in AXES:
                v = axis_raw(f, a)
                self.cal_mn[a] = min(self.cal_mn[a], v)
                self.cal_mx[a] = max(self.cal_mx[a], v)
            if now >= self.mode_until:
                for a in AXES:
                    c = self.calib.setdefault(a, default_axis_cal())
                    c["min"] = self.cal_mn[a]; c["max"] = self.cal_mx[a]
                    c["deadzone"] = self.profile["deadzone"]
                self.mode_state = "idle"
                self.status = "calibrated (unsaved) - press s to save calib"
                self._dirty = True
                self.rebuild()
        elif self.mode_state == "detect":
            bits = self._bits(f)
            if self.bit_baseline is None:
                self.bit_baseline = bits
            for idx in range(len(bits)):
                if bits[idx] and not self.bit_baseline[idx] and idx not in self.detect_seen:
                    self.detect_seen.append(idx)
            if now >= self.mode_until or len(self.detect_seen) >= 2:
                self._finish_detect()

    def _bits(self, f):
        out = []
        for k in range(7, 19):
            for b in range(8):
                out.append((f[k] >> b) & 1)
        return out

    def _bit_name(self, idx):
        return f"byte{7 + idx // 8}.{idx % 8}"

    def _finish_detect(self):
        names = [self._bit_name(i) for i in self.detect_seen[:2]]
        for slot, nm in zip(("b1", "b2"), names):
            self.profile["buttons"][slot]["source"] = nm
        self.mode_state = "idle"
        self.status = ("detected: " + ", ".join(names)) if names else \
            "no button bits detected (try pressing harder/longer)"
        self._dirty = True
        self.rebuild()

    def handle_key(self, ch):
        c = self.curses
        if ch in (ord("q"), ord("Q")):
            return False
        if self.mode_state != "idle":
            return True  # ignore edits during cal/detect
        if ch in (c.KEY_UP, ord("k")):
            self.sel = (self.sel - 1) % len(self.fields)
        elif ch in (c.KEY_DOWN, ord("j")):
            self.sel = (self.sel + 1) % len(self.fields)
        elif ch in (c.KEY_RIGHT, ord("l"), ord("+"), ord("=")):
            self._edit(+1)
        elif ch in (c.KEY_LEFT, ord("h"), ord("-"), ord("_")):
            self._edit(-1)
        elif ch in (ord("\n"), ord(" ")):
            self._toggle()
        elif ch in (ord("s"), ord("S")):
            self.do_save()
        elif ch in (ord("r"), ord("R")):
            self.profile = load_profile(self.args.config); self.rebuild()
            self.status = "reloaded config"
        elif ch in (ord("c"), ord("C")):
            self.start_calibrate()
        elif ch in (ord("d"), ord("D")):
            self.start_detect()
        elif ch in (ord("v"), ord("V")):
            self.live = not self.live; self.rebuild()
            self.status = "LIVE emulation ON" if self.live else "dry-run (safe)"
        return True

    def _edit(self, direction):
        f = self.fields[self.sel]
        self.adjust(f, direction)
        self.rebuild()

    def _toggle(self):
        f = self.fields[self.sel]
        if f["type"] == "bool":
            self.adjust(f, +1); self.rebuild()
        elif f["type"] == "choice":
            self.adjust(f, +1); self.rebuild()

    def start_calibrate(self):
        self.cal_acc = {a: [] for a in AXES}
        self.cal_mn = {a: 4096 for a in AXES}; self.cal_mx = {a: -1 for a in AXES}
        self.mode_state = "cal_center"
        self.mode_until = time.perf_counter() + 2.0
        self.status = "CALIBRATE: hold the stick centered..."

    def start_detect(self):
        self.detect_seen = []; self.bit_baseline = None
        self.mode_state = "detect"
        self.mode_until = time.perf_counter() + 8.0
        self.status = "DETECT: press the buttons one at a time..."

    def do_save(self):
        save_profile(self.args.config, self.profile)
        save_profile(self.args.calib, {a: self.calib.get(a, default_axis_cal())
                                       for a in AXES})
        self.status = f"saved -> {self.args.config} + {self.args.calib}"
        self._dirty = False

    # -- drawing -------------------------------------------------------------
    def _add(self, win, y, x, s, attr=0):
        try:
            win.addstr(y, x, s, attr)
        except self.curses.error:
            pass

    def draw(self, stdscr):
        c = self.curses
        stdscr.erase()
        rows, cols = stdscr.getmaxyx()
        GREEN, RED, CYAN, YEL = (c.color_pair(i) for i in (1, 2, 3, 4))
        cal = self._calib_rt
        x = normalize_axis(axis_raw(self.last, "X"), cal.get("X", default_axis_cal()))
        y = normalize_axis(axis_raw(self.last, "Y"), cal.get("Y", default_axis_cal()))
        z = normalize_axis(axis_raw(self.last, "Z"), cal.get("Z", default_axis_cal()))

        self._add(stdscr, 0, 1, "Haimooo C9 Controller", c.A_BOLD)
        hdr = (f"{self.rate:4.1f}Hz  CRC ok:{self.crc_ok}  "
               f"backend:{self._backend_name()}  "
               + ("LIVE" if self.live else "dry-run"))
        self._add(stdscr, 0, max(24, cols - len(hdr) - 1), hdr,
                  GREEN if self.live else c.A_DIM)

        # axes
        self._axis_row(stdscr, 2, "X", x, axis_raw(self.last, "X"), cols)
        self._axis_row(stdscr, 3, "Y", y, axis_raw(self.last, "Y"), cols)
        self._axis_row(stdscr, 4, "Z", z, axis_raw(self.last, "Z"), cols)

        # buttons
        bstr = []
        for slot in ("b1", "b2"):
            src = self.profile["buttons"][slot]["source"]
            try:
                on = source_raw(self.last, src) >= 1
            except ValueError:
                on = False
            bstr.append((f"{slot.upper()}[{src}]=" + ("ON " if on else "off"),
                         GREEN if on else c.A_DIM))
        self._add(stdscr, 5, 1, "Buttons: ")
        col = 10
        for txt, at in bstr:
            self._add(stdscr, 5, col, txt, at); col += len(txt) + 3

        # reaction curve plot (right side)
        self._curve_plot(stdscr, 2, max(40, cols - 26), 22, 6)

        # config
        self._add(stdscr, 7, 1, "CONFIG  (up/down select, left/right adjust)", c.A_BOLD)
        for i, f in enumerate(self.fields):
            yy = 8 + i
            mark = ">" if i == self.sel else " "
            at = c.A_REVERSE if i == self.sel else 0
            label = f"{mark} {f['label']:<22}{self.field_value_str(f)}"
            self._add(stdscr, yy, 2, label[:cols - 3], at)

        # footer
        foot = ("[c]alibrate  [d]etect-buttons  [v] live-toggle  [s]ave  "
                "[r]eload  [q]uit")
        self._add(stdscr, rows - 2, 1, foot[:cols - 2], CYAN)
        st_at = RED if ("unavailable" in self.status or "no button" in self.status) \
            else (YEL if self.mode_state != "idle" or self._dirty else GREEN)
        self._add(stdscr, rows - 1, 1, ("status: " + self.status)[:cols - 2], st_at)
        stdscr.refresh()

    def _backend_name(self):
        if not self.router:
            return "-"
        if self.router.dry:
            return "dry"
        if self.router.gp:
            return "gamepad"
        if self.router.kbm:
            return "kbd/mouse"
        return "-"

    def _axis_row(self, win, y, label, norm, raw, cols):
        c = self.curses
        width = max(16, min(40, cols - 48))
        track = width
        center = track // 2
        pos = int((norm + 1) / 2 * (track - 1))
        cells = [" "] * track
        cells[center] = "|"
        lo, hi = sorted((center, pos))
        for k in range(lo, hi + 1):
            cells[k] = "#"
        self._add(win, y, 1, f"{label} [")
        for k, chx in enumerate(cells):
            at = c.color_pair(3) | c.A_BOLD if chx == "#" else (
                c.color_pair(4) if chx == "|" else 0)
            self._add(win, y, 4 + k, chx, at)
        self._add(win, y, 4 + track, f"] {norm:+.2f} ({raw:4d})")

    def _curve_plot(self, win, y0, x0, w, h):
        c = self.curses
        cv = self.profile["curve"]
        self._add(win, y0, x0, f"curve gamma={cv:.2f}", c.A_BOLD)
        grid = [[" "] * w for _ in range(h)]
        for col in range(w):
            n = col / (w - 1) * 2 - 1
            o = response(n, cv)
            row = int((1 - (o + 1) / 2) * (h - 1))
            grid[max(0, min(h - 1, row))][col] = "."
        for r in range(h):
            self._add(win, y0 + 1 + r, x0, "".join(grid[r]), c.color_pair(3))


# ============================================================ main ============
def main():
    p = argparse.ArgumentParser(
        description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    p.add_argument("--port", default=None, help="serial port (auto-detected if omitted)")
    p.add_argument("--config", default=CONFIG_DEFAULT)
    p.add_argument("--calib", default=CALIB_DEFAULT)
    sub = p.add_subparsers(dest="cmd")

    g = sub.add_parser("gui", help="curses GUI: live readouts + configuration (default)")
    g.set_defaults(func=cmd_gui)

    c = sub.add_parser("calibrate", help="CLI calibration wizard")
    c.add_argument("--out", default=CALIB_DEFAULT)
    c.add_argument("--seconds", type=float, default=10.0)
    c.set_defaults(func=cmd_calibrate)

    i = sub.add_parser("inputs", help="live-print all sources (button discovery)")
    i.set_defaults(func=cmd_inputs)

    r = sub.add_parser("run", help="headless: emulate input from saved config")
    r.add_argument("--mode", choices=["mouse", "keyboard", "gamepad"])
    r.add_argument("--speed", type=float)
    r.add_argument("--curve", type=float)
    r.add_argument("--rate", type=float, default=60.0)
    r.add_argument("--dry-run", action="store_true")
    r.set_defaults(func=cmd_run)

    args = p.parse_args()
    if not args.cmd:                      # no subcommand -> friendly GUI
        args.func = cmd_gui
    args.func(args)


if __name__ == "__main__":
    main()
