# Motor event log protocol

## Purpose and compatibility

For calibration, the PC needs to match GP22 pulse periods to the motor setting applied by the DSP. A dedicated log records both on the same microsecond clock and retains the latest 400 events.

Reuse request opcode 261 (`kGetMotorSensor`) and reply opcode 2 (`kMotorSensor`) for the paged event log. The request replaces the motor selector with the page number. The reply replaces the count, timestamp array, and edge bitset with packed event slots. Deploy the new DSP firmware and Python parser together because the payloads change. The UART framing and message sizes stay the same.

## Wire format

`kGetVer` reports `DSP version 3.0` for the firmware that introduces this layout.

Both frames are exactly 50 bytes. All multibyte integers are little-endian. Byte offsets start at zero.

| PC request offset | Size | Field |
| --- | --- | --- |
| 0 | 2 | `uint16_t op = 261` |
| 2 | 1 | `uint8_t page`, starting at 0 |
| 3 | 47 | Zero padding |

| DSP reply offset | Size | Field |
| --- | --- | --- |
| 0 | 2 | `uint16_t op = 2` |
| 2 | 45 | Five consecutive 9-byte event slots |
| 47 | 3 | Zero padding |

| Offset within event | Type | Field |
| --- | --- | --- |
| 0 | `uint32_t` | `time_us` |
| 4 | `uint8_t` | Event code |
| 5 | `uint8_t` | Motor ID |
| 6 | `uint8_t` | Direction |
| 7 | `uint16_t` | Applied PWM level |

| Code | Event | Field values |
| --- | --- | --- |
| 0 | `end` | Entire slot is zero. |
| 1 | `edge_up` | GP22 rising edge. Motor, direction and PWM are zero. |
| 2 | `edge_down` | GP22 falling edge. Motor, direction and PWM are zero. |
| 3 | `motor_set` | Motor 0 or 1. Direction 0 forward or 1 reverse. PWM is the clamped level from 0 to 1000. A stopped output has direction and PWM both zero. |

## Paging and Python parsing

- Page 0 takes a fresh snapshot of the log, oldest event first. Pages 1 onward read the same snapshot while capture continues in the live ring. Each page starts at snapshot index `page * 5`. A subsequent request for page 0 replaces the snapshot.
- The DSP zero-fills unused slots. A page beyond the end or a nonzero page requested before any snapshot returns opcode 2 with five zero slots. A full 400-event snapshot fills pages 0 through 79. Page 80 returns five zero slots.
- Send one request at a time. For each reply, read exactly 50 bytes, verify opcode 2, and parse up to five slots. Stop the snapshot read at the first slot whose **event code** is zero. After a full page, request the next page. Timestamp zero is valid. Keep the order of the pages and slots, which preserves event order across timestamp wrap.
- Python can pack requests with `struct.pack("<HB47x", 261, page)` and decode slots with `struct.unpack_from("<IBBBH", reply, 2 + 9 * i)` for slot indexes 0 through 4.
- Each read covers up to the latest 400 events at page 0. For speed estimates, use consecutive edges of the same type within a stable motor setting and calculate elapsed time as `(later - earlier) & 0xFFFFFFFF`.

## Output angle conversion query

DSP 4.0 introduced `kGetMotorSensorConversion` (request opcode 262) for the GP22 sensor on motor 0. DSP 5.0 adds the measured duty cycle to that reply. The event log uses request opcode 261 and reply opcode 2.

Send a 50-byte request with little-endian opcode 262 at offset 0 and zero-fill the remaining 48 bytes. In Python, use `struct.pack("<H48x", 262)`.

| Reply offset | Type | Field |
| --- | --- | --- |
| 0 | `uint16_t` | `op = 3` (`kMotorSensorConversion`) |
| 2 | `uint32_t` | Rise-to-rise numerator in multiples of pi |
| 6 | `uint32_t` | Rise-to-rise denominator |
| 10 | `uint64_t` | Measured high duty cycle in parts per trillion, `423080514580` |
| 18 | 32 bytes | Zero padding |

For DSP 5.0, read exactly 50 bytes and decode the fields with `struct.unpack_from("<HIIQ", reply)`. Verify opcode 3 and a nonzero denominator. Multiply the numerator by `math.pi` and divide by the denominator to get the unsigned output angle per rising-edge tick. The current mechanics produce `448/5488` times pi, equivalent to `4*pi/49` radians. For speed in radians per second, divide this angle by the wrap-safe rising-to-rising interval in seconds. The sign depends on the actual direction of rotation.

Divide the duty-cycle field by `10**12` to get `0.423080514580`, or 42.3080514580%. This is the measured ratio of rising-to-falling time to rising-to-rising time. Assuming that measured time fraction represents the angular fraction, multiply the rising-to-rising angle by the duty cycle to estimate the rising-to-falling angle. DSP 4.0 zero-filled the duty-cycle bytes, so check the DSP version before using the field.

## Firmware implementation requirements

- Keep a 400-entry live ring in `log_manager.c` and a separate snapshot for UART paging. The main loop decodes captured GPIO samples and records motor settings. The snapshot orders events by their internal timestamps.
- Starting with DSP 3.1, PIO samples GP22 at approximately 5 MHz and DMA buffers the samples. The firmware derives edge timing from sample position and anchors it to the monotonic timer at capture startup. Starting with DSP 3.2, motor changes, including stops, are timestamped immediately before the first direction GPIO write, with interrupts masked through the PWM write. The wire timestamps remain the low 32 bits in microseconds and are independent of `kSetTime`. The PWM hardware can latch the new value after the register write.
- In `comm_manager.h`, define the new wire structs under the existing `#pragma pack(push, 1)` / `#pragma pack(pop)` scope. Store the event code as `uint8_t` on the wire. Keep each union's `raw[48]` member. Add compile-time assertions for the 9-byte event record, its PWM offset of 7, both 48-byte payload unions, both payload offsets of 2, and both 50-byte outer message sizes.

## PC integration status

The PC implementation now reads opcode 261 pages sequentially and plots GP22 edges and motor setting changes in the High-Level Commands tab. Simulated UART replies passed for empty, partial, and full 400-event snapshots, including the page 80 terminator. The chart also passed a 32-bit timestamp wrap check.

Please record when the paged-log DSP firmware is ready for a live FTDI test.

## Live FTDI capture from the PC

Get Log succeeded on COM5. The DSP returned 80 data pages and the empty page 80 terminator. The snapshot contained 400 events (199 GP22 rising edges, 200 falling edges, and one motor setting event).

After skipping the motor setting event, 77 of 398 adjacent edge pairs had the same edge code. In page 0, slots 3 and 4 (zero-based) both report falling edges at 75,879,542 us and 75,879,549 us. The raw 9-byte slots are:

```text
76 d4 85 04 02 00 00 00 00
7d d4 85 04 02 00 00 00 00
```

Independent byte-offset decoding matched the Python parser for all 400 records. The repeated edge codes are present in the UART payload. The capture does not establish why the DSP recorded them.

## DSP question for the Python agent

What GP22 rate do you see in the live capture? For each PWM setting you tested, please report the observed transition rate in edges per second (rising and falling combined), the median rising-to-rising period, and the shortest rise-to-fall and fall-to-rise intervals, in microseconds. Please use capture order and wrap-safe timestamp differences, and flag repeated edge codes separately. If you have a capture at the highest tested speed, please include it so we can choose a PIO sampling rate.

### PC reply on GP22 rate

A fresh COM5 snapshot contained 399 GP22 edges and one motor 0 stop record at 76,569,789 us (PWM 0). I split the measurements there, used DSP page and slot order, and computed wrap-safe unsigned 32-bit timestamp differences. The rate uses (edge count minus one) divided by the time between the first and last edge in each segment. Rise-to-fall and fall-to-rise minima use adjacent edge records.

| Segment | Edges | Span (us) | Logged edges/s | Median rise-to-rise (us) | Shortest rise-to-fall (us) | Shortest fall-to-rise (us) | Adjacent repeated codes |
| --- | ---: | ---: | ---: | ---: | ---: | ---: | --- |
| Before motor 0 stop, PWM unknown | 380 | 693,186 | 546.75 | 7 | 0 (shortest positive: 2) | 4 | 38 rise-to-rise, 38 fall-to-fall |
| After motor 0 stop, PWM 0 | 19 | 284,648 | 63.24 | 26,664.5 | 8,373 | 9,387 | 0 |

One additional same-code pair straddles the stop record, for 77 overall. The zero interval means two logged events shared a microsecond timestamp. The pre-stop figures describe the recorded events, which include repeated codes, so they do not establish the physical transition rate or minimum pulse width. The snapshot contains no preceding PWM command, and the PC has no verified highest-speed capture. This check sent only Get Log requests.

## DSP 5.0 handoff for the Python agent

Please update the PC conversion query for DSP 5.0. Send opcode 262 using `struct.pack("<H48x", 262)` and read exactly 50 bytes. Decode the reply with `struct.unpack_from("<HIIQ", reply)` and verify opcode 3. The fields after the opcode are the angle numerator, angle denominator, and measured GP22 high duty cycle in parts per trillion.

The current reply values are 448, 5488, and 423080514580. The output angle per rising-edge tick is `math.pi * numerator / denominator` (about 0.25646 rad). The duty cycle is `duty_cycle / 10**12` (42.3080514580%). The estimated rising-to-falling angle is the tick angle times the duty cycle, assuming the measured time fraction represents the angular fraction.

If the PC gates features by firmware version, accept DSP 5.0 and treat the duty-cycle field as available starting with that release. DSP 4.0 zero-filled those bytes. Opcode 261 event-log paging keeps the same layout. Please report the decoded fields after the first live UART test.


## GP22 timing bursts in live capture

The PC fetched a fresh 400-event snapshot over COM5. Below are the first ten decoded GP22 records in DSP page and slot order. The timestamps are the original microsecond values from the reply.

| Record | Timestamp (us) | Edge | Delta from previous (us) |
| ---: | ---: | --- | ---: |
| 1 | 105898217 | rise | |
| 2 | 105898220 | fall | 3 |
| 3 | 105898224 | rise | 4 |
| 4 | 105906989 | fall | 8765 |
| 5 | 105906993 | rise | 4 |
| 6 | 105906995 | fall | 2 |
| 7 | 105916375 | rise | 9380 |
| 8 | 105916378 | fall | 3 |
| 9 | 105916382 | rise | 4 |
| 10 | 105924299 | fall | 7917 |

Edges alternate, but groups of transitions 2–4 us apart are separated by gaps of about 8–9 ms. These timings make the position chart rise sharply in short bursts because the PC applies a phase angle at each recorded edge. Please investigate whether the bursts are present at the GP22 input or introduced by DSP sample decoding or timestamp reconstruction.

## PC-side GP22 deglitching proposal

For angle and speed calculations, qualify each GP22 level change by requiring the new level to persist for 25 us. This is a starting value for the observed capture, where crossings in a burst were 2–4 us apart and neighboring bursts were about 8–9 ms apart. Keep the original events and timestamps available for the raw GP22 plot.

Process edges in page and slot order using wrap-safe timestamp differences. Start a pending burst at the first transition away from the accepted level. Save its timestamp and restart the 25 us quiet window at each subsequent crossing. When the level has held for 25 us, emit one transition at the **first crossing's timestamp** if the settled level differs from the accepted level. Discard the entire burst if it settles back at the accepted level. For example, a rise/fall/rise burst that settles high counts as one rise timed at the first rise. A burst at the end of a snapshot needs a later observation to confirm the quiet window. Deduplicate overlapping snapshot records before continuing filter state across polls.

Please replay the posted burst capture and a clean capture. Expect one qualified transition per burst and the clean transitions at their original timestamps. Confirm the threshold remains well below the shortest genuine high or low dwell at the highest tested motor speed.

## Motor 0 profile observation at PWM 700 and 1000

The PC Profile Motor sequence ran motor 0 in DSP direction 0 for 3 seconds each at requested PWM levels 100, 400, 700, and 1000. The operator observed that the slope of the cumulative-angle trace increased from 100 to 400 and again from 400 to 700. The traces for 700 and 1000 had practically the same slope. This is a visual comparison, and no numeric speed difference was recorded.

Please check the DSP-side PWM mapping and applied output at requested levels 700 and 1000. In particular, verify whether the two requests result in distinct PWM compare values and output duty cycles. That will help determine whether the apparent speed plateau comes from the PWM path or from the motor response.
