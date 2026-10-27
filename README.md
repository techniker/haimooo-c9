# Haimooo C9 joystick toolkit

Read, visualize, calibrate, and emulate input from a **Haimooo C9-2AC-G1-USB-ZH2-L**
multi-axis joystick.
This Works on **macOS, Linux, Windows, and Raspberry Pi**.

The joystick is an STM32 USB CDC virtual COM port that streams a 22-byte frame at
~8 Hz. The full protocol format is documented in [PROTOCOL.md](PROTOCOL.md).

## Contents

| File | Purpose |
|---|---|
| `haimooo_c9_controller.py` | **Main tool** — GUI, calibration, and input emulation |
| `haimooo_c9.py` | Minimal reference reader/decoder |
| `haimooo_c9_viz.py` | Standalone curses visualizer |
| `PROTOCOL.md` | Reverse-engineered protocol specification |
| `c9config.json` | Saved profile (mode, speed, curve, button maps) |
| `calib.json` | Saved axis calibration |

## Install

```bash
python3 -m venv .venv
source .venv/bin/activate
pip install pyserial
pip install pynput        # keyboard/mouse emulation (macOS/Windows/Linux-with-X)
pip install evdev         # virtual gamepad (Linux / Raspberry Pi only)
```

(The repo already contains a `.venv` with pyserial + pynput.)

## Usage

```bash
python3 haimooo_c9_controller.py            # launch the curses GUI (default)
python3 haimooo_c9_controller.py calibrate  # CLI calibration wizard
python3 haimooo_c9_controller.py inputs     # live-print every source (button discovery)
python3 haimooo_c9_controller.py run        # headless: emulate from saved config
```

The serial port is **auto-detected** (matches the STM32 VID/PID, else falls back
to `usbmodem*` / `ttyACM*`). Override with `--port /dev/ttyACM0`.

### The GUI

A single screen with live readouts (axis bars, buttons, reaction-curve plot,
frame rate) and a configuration panel.

```
 up/down  select a setting          c   calibrate (guided, ~10s)
 left/right (or + / -)  adjust it    d   detect buttons (press them)
 enter / space  toggle               v   live emulation on/off (off = safe dry-run)
                                      s   save    r reload    q quit
```

`hjkl` work as arrow-key alternatives. **Speed** and **reaction curve (γ)** are
adjustable live and take effect immediately.

### Modes

| Mode | X / Y | Z | Buttons | Platforms |
|---|---|---|---|---|
| `mouse` | cursor | scroll | left / right click | all |
| `keyboard` | A/D, W/S | Q/E | assignable keys | all |
| `gamepad` | gamepad axes | gamepad axis | gamepad buttons | **Linux only** |

The C9's two buttons live in the still-unmapped reserved bytes. Use **detect
buttons** (`d` in the GUI, or the `inputs` command) to find which bit each one
toggles; the detected sources are written into the config automatically.

### Reaction curve

`out = sign(x) · |x|^γ` — one knob (γ) shapes the whole response:

* `γ = 1.0` — linear
* `γ > 1.0` — gentle near center (precise aiming), full speed at the edge
* `γ < 1.0` — sensitive near center (twitchy)

Speed (gain) and curve (γ) are independent: changing the curve never changes top
speed.

## Raspberry Pi

Turning the joystick into a real USB/Bluetooth-class
HID gamepad** the OS and games recognize, headless, via `uinput`.

```bash
sudo apt update
sudo apt install -y python3-serial python3-evdev
sudo usermod -aG input "$USER"      # access /dev/uinput; then log out/in
# set mode to "gamepad" in c9config.json (or run --mode gamepad)
python3 haimooo_c9_controller.py run --mode gamepad
```

`run` is headless and needs no desktop. `mouse`/`keyboard` modes need an X
session (pynput); `gamepad` mode does not.

### udev rule (stable permissions for /dev/uinput)

`/etc/udev/rules.d/99-uinput.rules`:

```
KERNEL=="uinput", GROUP="input", MODE="0660"
```

```bash
sudo modprobe uinput
echo uinput | sudo tee /etc/modules-load.d/uinput.conf   # load at boot
sudo udevadm control --reload && sudo udevadm trigger
```

### Auto-start as a service

`/etc/systemd/system/haimooo-c9.service`:

```ini
[Unit]
Description=Haimooo C9 joystick -> virtual gamepad
After=multi-user.target

[Service]
Type=simple
User=pi
WorkingDirectory=/home/pi/haimooo-c9
ExecStart=/usr/bin/python3 /home/pi/haimooo-c9/haimooo_c9_controller.py run --mode gamepad
Restart=on-failure

[Install]
WantedBy=multi-user.target
```

```bash
sudo systemctl daemon-reload
sudo systemctl enable --now haimooo-c9
```

## Notes

* Only one process can hold the serial port at a time — quit the visualizer/GUI
  before running `run`.
* **macOS:** keyboard/mouse emulation needs the Accessibility permission
  (System Settings ▸ Privacy & Security ▸ Accessibility) for your terminal.
* Use `run --dry-run` to print intended actions without injecting anything.
