# Creality Raptor Pro — device notes

Everything here was observed on one unit (firmware 1.4.8, hardware V1.0, depth
chip MX6600) on Linux, using only the stock `uvcvideo` driver. Identifier names
are the vendor SDK's own.

## USB layout

`2bc5:0c03` (Orbbec vendor id), SuperSpeed, bus powered (896 mA).

| Interface | Function | V4L2 formats |
|-----------|----------|--------------|
| 0 / 1 | mono camera, **right** sensor (SC233HGS) + command channel | GREY, MJPG (a 14-bit `Y14 ` format is also advertised; the kernel drops it) |
| 2 / 3 | mono camera, **left** sensor (SC233HGS) | GREY, MJPG |
| 4 / 5 | colour camera (OV9782) | YUYV, MJPG, 1280x800 |
| 6 | HID, input only, 248-byte reports (IMU, ICM-40608) | — |

* Both mono streams arrive **horizontally mirrored**; flip them (`x -> W-1-x`)
  before using the factory calibration. `IR_MIRROR` (18) reads 1 and is not
  writable.
* Left/right frames carry kernel timestamps within ~0.04 ms of each other.
* About 3 s after the last stream is closed the scanner drops off the bus and
  re-enumerates. Device nodes keep their names, open handles die.

## Command channel

Extension unit 4 on interface 0 (`a55751a1-f3c5-4a5e-8d5a-6854b8fa2716`),
controls 2/1/3 of 64/512/1024 bytes. Write a request with `SET_CUR`, read the
reply with `GET_CUR` on the control that fits the expected reply.

```
request : u16 0x4D47 | u16 payload/2 | u16 opcode | u16 id | payload
response: u16 0x4252 | u16 payload/2 | u16 opcode | u16 id | u16 error | data
```

| Opcode | Meaning | Payload |
|--------|---------|---------|
| 1 | get property | `u32 id` -> `i32 cur, max, min, default, step` |
| 2 | set property | `u32 id, i32 value` |
| 3 | get structure | `u32 id` |
| 25 | read flash | `u32 address, u16 bytes/2` |
| 28 | set structure (v1.1) | `u32 id, u16 version, data` |
| 29 / 30 / 31 | list: init / read / finish | `u32 id` / `u32 id, u32 offset, u32 size` / `u32 id` |
| 0xFE | protocol version | — (answers 1.1) |

Errors: 1 invalid, 2 unsupported, 3 busy (retry), 4 forbidden, 5 failed, 6 not found.

Do not read structure 1044 (`LED_CONTROL`): on a sibling scanner it hangs the firmware.

## Scan modes (structure 1043, list 4034)

Set with opcode 28 on id 1043, passing the 52-byte list entry back. No stream
may be running.

| Mode | Mono streams | Notes |
|------|--------------|-------|
| Laser Lines Scan | 1920x1200@50, 1520x1200@60, 1320x1040@60 | raw (unrectified) images |
| Fast Laser Lines Scan | 960x600@90 | |
| Chip Scale Speckle Scan | 1280x800@30 | rectified on-chip, depth computed on the host |
| Sensor Crop Speckle Scan | 1280x800@60 | rectified on-chip, host depth |
| Sensor Binned Speckle Scan | 960x600@60 | rectified on-chip, host depth |
| Binned Fast Speckle Scan | 960x600 / 480x300 @20 | also a 480x300 on-chip depth stream (Y14) |
| Factory Calibration | — | not used |

In the speckle modes `HARDWARE_DISTORTION_SWITCH` (61) reads 3 and the NIR dot
projector runs whenever the mono cameras stream. Depth from disparity
`d = x_left - x_right` (after un-mirroring) follows list 4026:

```
Z = focal * baseline / (d + disparity_offset)        # millimetres
    crop  : focal 2101.0, offset 778      chip scale: 1680.8, 658      binned: 1050.5, 414
    baseline 130.315
```

## Light sources

| Property | id | Effect |
|----------|----|--------|
| `LINE_LASER_MODE_SWITCH` | 192 | 0 = parallel lines, 1 = cross lines |
| `LASER` + `LASER_LINE` | 3 + 151 | 7 parallel blue lines (switch = 0) |
| `LASER_2` + `LASER_LINE` | 152 + 151 | 11 cross lines, one slant (switch = 1) |
| `LASER_3` + `LASER_LINE` | 153 + 151 | 11 cross lines, other slant (switch = 1) |
| `LIGHT_IR_BLUE` | 158 | blue LED ring (markers), level 0-100 in 161 |
| `LIGHT_IR_WHITE` | 157 | weak fill light, level in 160 |
| `LIGHT_RGB_WHITE` | 156 | white LEDs for the colour camera |

With `LASER_2` and `LASER_3` both on, the firmware alternates them frame by
frame, so a frame never contains crossing lines.

## Factory calibration (flash)

Sections start with `u32 type, u32 crc, u32 size, u32 address, u32 version,
u32 unix time`, 24 reserved bytes, then `u32 tag, u32 count, u32 entry size`.

| Section | Address | Content |
|---------|---------|---------|
| `0x46447311` line laser | 0x200000 | 4 x 1680-byte stereo calibrations |
| `0x46447314` light planes | 0x211000 | 128 x 10 floats |
| `0x46447308` rectify | 0x0B0000 | on-chip rectification registers |
| `0x4644730a` D2D | 0x0B4000 | disparity-to-depth parameters |

Line-laser entry (offsets in bytes): name at 16, mono size at 32, colour size
at 36, then left camera at 44, right at 96, colour at 148 (each `fx fy cx cy`,
`u16 w h`, `k1 k2 k3 k4 k5 k6 p1 p2`), `R` (9) and `T` (3, mm) left->right at
200, `R`/`T` left->colour at 248. Two entries each for `LAS_L_SCAN` and
`CROSS_LAS_L_SCAN` (1920 and 1520 wide).

Light planes, left camera frame, millimetres:

* entries 0-6: `x = a*y^2 + b*y + c*z + d`, the seven parallel lines. They are
  really cones sharing one emitter near (65.1, 0, 8.5); the stored form is a
  fit around 28 cm.
* entries 7-17 and 24-34: the two cross families as cones — apex (3), unit
  axis (3), half-angle in degrees, 0, 0, fit rms.
