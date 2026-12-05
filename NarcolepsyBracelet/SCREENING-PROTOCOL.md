# Narcolepsy screening — BLE protocol v2 (firmware 1.2.0)

Adds to BLE-PROTOCOL.md v1. Nothing in v1 changes: the 9-byte sensor packet, the control
characteristic and opcodes 0x00–0x10 work exactly as before, so the current app keeps working.

Proof of concept for a university demo, not a medical device.

## New characteristic

| Name      | UUID                                   | Properties   |
|-----------|----------------------------------------|--------------|
| Screening | `4E420004-6B1D-4C5E-9A4F-2B7C3D8E9F10` | Read, Notify |

Notified once per second, 20 bytes, little-endian:

| Byte | Type | Field |
|------|------|-------|
| 0 | u8  | version = 2 |
| 1 | u8  | mode: 0 live monitoring, 1 live nap test, 2 replay healthy, 3 replay narcolepsy-like |
| 2 | u8  | test state: 0 none, 1 waiting for sleep, 2 asleep (scoring), 3 finished |
| 3 | u8  | stage: 0 unknown, 1 wake, 2 drowsy, 3 light, 4 deep, 5 REM-like |
| 4 | u16 | test time, seconds (simulated seconds in replay) |
| 6 | u16 | sleep latency, seconds (0xFFFF = not asleep yet) |
| 8 | u16 | REM latency after sleep onset, seconds (0xFFFF = none) |
| 10 | u8 | SOREMPs this session |
| 11 | u8 | naps finished this session |
| 12 | u8 | cataplexy-like events |
| 13 | u8 | sleep attacks (sleep onset outside a nap test) |
| 14 | u8 | risk score 0–100 |
| 15 | u8 | risk level: 0 low, 1 moderate, 2 high |
| 16 | u8 | RMSSD (heart-rate variability), ms, clamped to 255 |
| 17 | u8 | events this second: bit0 sleep predicted, bit1 SOREMP, bit2 cataplexy-like, bit3 test finished, bit4 sleep onset |
| 18 | u8 | replay speed (1 = live) |
| 19 | u8 | sequence number |

Test vector: `02 03 02 05 A1 01 9D 00 E7 00 01 00 01 00 4B 02 1E 02 0F 07` =
replay narcolepsy, scoring, REM-like, 417 s, latency 157 s, REM latency 231 s, 1 SOREMP,
0 naps, 1 cataplexy-like, 0 attacks, risk 75 high, RMSSD 30 ms, SOREMP event, 15×, seq 7.

## New control opcodes (write to the control characteristic, 2 bytes)

| Opcode | Argument | Action |
|--------|----------|--------|
| 0x20 | max minutes to wait for sleep (0 = 20) | start a live nap test |
| 0x21 | – | stop the nap test or replay, show live monitoring |
| 0x22 | 0 healthy, 1 narcolepsy-like | start a demo replay (synthetic data) |
| 0x23 | – | reset the session (naps, SOREMPs, events, risk) |
| 0x24 | 1–60 | replay speed, simulated seconds per real second (default 15) |

While a replay runs, the 9-byte sensor packet carries the replay's heart rate, temperature,
skin conductance and movement, so existing charts show the demo signals.

## Risk score

| Finding | Points |
|---------|--------|
| Mean sleep latency ≤ 5 min / ≤ 8 min / ≤ 10 min | 40 / 30 / 15 |
| Each SOREMP (max 2) | 25 |
| Each cataplexy-like event (max 2) | 10 |
| Each sleep attack (max 2) | 5 |

Capped at 100. Level: 0–29 low, 30–59 moderate, 60–100 high.

## Serial Monitor keys (115200 baud)

`n` nap test, `h` healthy replay, `r` narcolepsy-like replay, `x` stop, `z` reset session,
`1`–`6` replay speed 10×–60×.

## Phone text console (firmware 1.3.0)

A Nordic UART service lets any Bluetooth terminal app show the results as readable text and
send one-letter commands, with no custom app. Suggested app: **Bluefruit Connect** (free, iPhone and
Android) → connect to `NB-C3-xxxx` → **UART**. nRF Connect and LightBlue can also read and write these characteristics.

| Service / characteristic | UUID | Use |
|---|---|---|
| UART service | `6E400001-B5A3-F393-E0A9-E50E24DCCA9E` | |
| RX (write) | `6E400002-B5A3-F393-E0A9-E50E24DCCA9E` | phone sends command letters |
| TX (notify) | `6E400003-B5A3-F393-E0A9-E50E24DCCA9E` | band sends text lines (20-byte chunks) |

Commands (also work in the USB Serial Monitor): `r` narcolepsy demo, `h` healthy demo,
`n` 20-minute nap test, `x` stop / back to live, `z` reset score, `b` buzz test, `a` I'm awake,
`q` status lines on/off, `1`–`6` demo speed ×10, `?` command list.
