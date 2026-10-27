# Haimooo C9-2AC-G1-USB-ZH2-L — USB Serial Protocol

Wire protocol emitted by the Haimooo C9
series multi-axis Hall-effect joystick over its USB module.

> Reverse-engineered from a live device.
> The vendor's
> PDFs/datasheets unfortunately do not document the protocol format.
> Axis and framing fields were validated by test and CRC validation; the
> reserved region (bytes 7–18) is still unconfirmed — see [§7](#7-reserved-region-bytes-718).

---

## 1. Device & transport

| Property | Value |
|---|---|
| Device | Haimooo C9-2AC-G1-USB-ZH2-L multi-axis joystick (3 Hall axes) |
| Manufacturer | Haimooo Electronic Controls Co., Ltd |
| USB class | CDC-ACM (virtual COM port), provided by an STM32 MCU |
| USB Vendor ID | `0x0483` (STMicroelectronics) |
| USB Product ID | `0x5740` (STM32 Virtual COM Port) |
| OS device node (macOS) | `/dev/tty.usbmodem*` (e.g. `/dev/tty.usbmodem2056394E43411`) |
| OS device node (Linux) | `/dev/ttyACM*` |
| Direction | Device → host only (pure streamer) |
| Commands | None required or known; the device streams unsolicited |

### Serial line settings

The interface is a **virtual** UART (USB-CDC), so the baud rate, parity, and
stop bits are **functionally irrelevant** — the framing is defined entirely by
USB packet transfers, not by UART timing. Any settings open the port
successfully; `115200 8N1` is used by convention.

> **Implementation note (macOS):** open the port with a small *non-zero* read
> timeout. PySerial's non-blocking path (`timeout=0`) raises a spurious
> *"device reports readiness to read but returned no data"* error on these CDC
> ports. Use `timeout=0.01` or similar.

---

## 2. Frame format

The device continuously emits a **fixed-length 22-byte frame**. There is no
length field; frames are delimited by a constant start byte and a constant end
byte, with a fixed period.

```
Offset  Size  Field        Encoding                       Notes
------  ----  -----------  -----------------------------  ----------------------
 0      1     START        0x24  ('$')                    Constant frame start
 1..2   2     Axis X       uint16, big-endian             0..1023, center 512
 3..4   2     Axis Y       uint16, big-endian             0..1023, center 512
 5..6   2     Axis Z       uint16, big-endian             0..1023, center 512
 7..18  12    RESERVED     all 0x00 (observed)            Unconfirmed; see §7
 19..20 2     CRC-16       CRC-16/MODBUS over bytes 0..18  Big-endian (hi, lo)
 21     1     END          0x40  ('@')                    Constant frame end
```

Total: **22 bytes**.

ASCII view of a frame at rest (stick centered, no input):

```
24 02 00 02 00 02 00 00 00 00 00 00 00 00 00 00 00 00 00 c8 7d 40
└┬┘ └─┬─┘ └─┬─┘ └─┬─┘ └────────────── 12 ──────────────┘ └─┬─┘ └┬┘
 $    X     Y     Z        reserved (all zero)            CRC16  @
=$  =512  =512  =512                                     =0xC87D
```

---

## 3. Axis encoding

Each axis is a **16-bit big-endian unsigned integer** (high byte first):

```
value = (byte[hi] << 8) | byte[lo]
```

| Axis | Bytes | Physical meaning | Range | Center (rest) |
|------|-------|------------------|-------|---------------|
| X | 1–2 | left / right | 0 … 1023 | 512 |
| Y | 3–4 | down / up (up = larger) | 0 … 1023 | 512 |
| Z | 5–6 | grip rotation (twist) | 0 … 1023 | 512 |

* The 0–1023 span indicates a **10-bit ADC** behind each Hall sensor.
* `0x0200` (512) is the mechanical/electrical center; a deflected axis moves
  toward `0x0000` or `0x03FF` (1023).
* Endianness is unambiguous: at rest the field reads `02 00`, which is the
  half-scale center `0x0200` only when interpreted big-endian.

---

## 4. Checksum

| Parameter | Value |
|---|---|
| Algorithm | **CRC-16/MODBUS** |
| Polynomial | `0x8005` (reflected → `0xA001`) |
| Initial value | `0xFFFF` |
| Input reflected | yes |
| Output reflected | yes |
| Final XOR | `0x0000` |
| Covered bytes | frame bytes `0..18` (the start byte + 18 data bytes) |
| Stored at | bytes `19` (high) and `20` (low) — **big-endian** |

Note the byte order: standard Modbus transmits the CRC low-byte-first, but this
device stores it **high-byte-first** at offsets 19–20.

### Reference implementation

```python
def crc16_modbus(data: bytes) -> int:
    crc = 0xFFFF
    for b in data:
        crc ^= b
        for _ in range(8):
            crc = (crc >> 1) ^ 0xA001 if crc & 1 else crc >> 1
    return crc

def frame_crc_ok(frame: bytes) -> bool:        # frame is the 22-byte frame
    expected = (frame[19] << 8) | frame[20]    # big-endian
    return crc16_modbus(frame[0:19]) == expected
```

Validated against the live stream: 100% of received frames pass.

---

## 5. Timing

| Property | Observed value |
|---|---|
| Frame rate | ~8 Hz (≈ 8.2 frames/s) |
| Throughput | ~179 bytes/s (well below the link's capacity) |

The rate is fixed by the device, not the link. Frames are emitted whether or
not the stick is moving (the rest frame repeats unchanged).

---

## 6. Receiving & framing algorithm

Because frames are fixed-length with constant delimiters, sync on the start
byte and validate the end byte + CRC:

1. Append incoming bytes to a buffer.
2. Find the first `0x24`. Discard anything before it.
3. If fewer than 22 bytes are buffered from that point, wait for more.
4. Take the 22-byte candidate. If `frame[21] != 0x40`, that `0x24` was payload
   noise — drop one byte and re-sync from step 2.
5. Verify the CRC ([§4](#4-checksum)). If it fails, drop the frame (or one byte)
   and re-sync.
6. On success, decode and consume all 22 bytes.

```python
START, END, FRAME_LEN = 0x24, 0x40, 22

def frames(buf: bytearray):
    while True:
        i = buf.find(START)
        if i < 0:
            buf.clear(); return
        if i > 0:
            del buf[:i]
        if len(buf) < FRAME_LEN:
            return
        f = bytes(buf[:FRAME_LEN])
        if f[FRAME_LEN-1] != END:
            del buf[0]; continue          # false start byte
        del buf[:FRAME_LEN]
        if frame_crc_ok(f):
            yield f
```

---

## 7. Reserved region (bytes 7–18)

These 12 bytes were **`0x00` in every captured frame**, including while all
axes were swept and buttons were exercised. Their purpose is **not confirmed**.
Plausible uses, by analogy with the C9 product family:

* push-button / grip-button states (likely a bitfield),
* additional axes or a redundant Hall channel (the C9 offers redundant output),
* status / fault flags,
* simply unused padding on this `2AC-G1` variant.

**To map a button:** stream the live decode (`haimooo_c9_controller.py inputs`
or `haimooo_c9_viz.py`) with the axes centered, press one control at a time, and
watch which byte/bit in `[7..18]` changes. Document the offset and value here
once observed.

---

## 8. Worked examples

All rows below are byte-accurate 22-byte frames whose CRCs validate.

| Frame (hex, 22 contiguous bytes) | X | Y | Z | CRC |
|---|---:|---:|---:|---|
| `24020002000200000000000000000000000000c87d40` | 512 | 512 | 512 | `C87D` |
| `2403ff02000200000000000000000000000000f45d40` | 1023 | 512 | 512 | `F45D` |
| `2401a103ff0200000000000000000000000000eeda40` | 417 | 1023 | 512 | `EEDA` |
| `240200022003ff000000000000000000000000ef0940` | 512 | 544 | 1023 | `EF09` |

Field breakdown of the last row: `24` start · `0200`=X=512 · `0220`=Y=544 ·
`03ff`=Z=1023 · twelve `00` reserved · `ef09`=CRC · `40` end.

---

## 9. Reverse-engineering provenance

* Device identified via `ioreg`/USB descriptors: STM32 CDC VCP (`0x0483:0x5740`).
* Raw stream captured from `/dev/tty.usbmodem*`; a constant 22-byte period with
  start `0x24` and end `0x40` established the framing.
* Bytes 1–6 were correlated with physical axis motion (full deflections drove
  fields to `0x0000`/`0x03FF`, rest = `0x0200`) → 3 × 10-bit big-endian axes.
* Bytes 19–20 changed every frame and were brute-forced against common CRC-16
  variants and checksums; **CRC-16/MODBUS over bytes [0..18], big-endian**
  matched every frame.

---

## 10. Model number (partial decode)

From vendor materials (`en.haimooo.com`); not all suffix fields are documented:

```
C9 - 2AC - G1 - USB - ZH2 - L
│     │     │     │      │     └ variant/option code (undocumented)
│     │     │     │      └────── option code (undocumented)
│     │     │     └───────────── output module: USB (CDC virtual COM port)
│     │     └─────────────────── grip type
│     └───────────────────────── axis / configuration code
└─────────────────────────────── C9 series multi-axis joystick
```

The C9 series is also offered with RS-232 output and analog/redundant Hall
options; this document covers the **USB** variant only.

---

## 11. References

* Haimooo C9 product page — <https://en.haimooo.com/news/C9-Series-Multi-Axis-Joystick-%E2%80%94-Precise-Control-to-Enhance-Automated-Operation-Efficiency-445.html>
* Haimooo download center — <https://en.haimooo.com/company3.html>
* C9 datasheet (image-only PDF) — <https://v4.cecdn.yun300.cn/100001_2102075082/C9_EN-025V11732525456181.pdf>
* Reference tools in this repo: `haimooo_c9.py` (reader), `haimooo_c9_viz.py`
  (visualizer), `haimooo_c9_controller.py` (calibration + input emulation).
