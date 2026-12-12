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

## PC test request: direct PWM update versus a brief stop and restart

**Motivation.** Sequential StartMotor commands were sent seconds apart and each received an ACK, but increasing PWM from a stalled setting did not reliably start motion. In the DSP, another StartMotor writes the new PWM immediately even when the motor is already commanded on. StopMotor sets PWM to zero and clears both direction GPIOs. The test isolates whether that brief drive-off interval changes startup behavior.

Use DSP 5.1 at 4.68 kHz, motor 0, direction 0, and the same load and supply for both trials. First confirm that a direct start at 700 from rest still works as a baseline. For all commands, read the full 50-byte ACK before sending the next one.

| Step | Trial A: direct update | Trial B: stop and restart |
| --- | --- | --- |
| 1 | Send StopMotor and wait for the wheel to come to rest. | Same. |
| 2 | Send StartMotor at 650 and hold for 1 s after ACK. Confirm there are no qualified rising edges during the hold. | Same. |
| 3 | Leave PWM at 650 for another 50 ms. | Send StopMotor. After its ACK, wait 50 ms. |
| 4 | Send StartMotor at 700. Observe for up to 3 s, ending the trial early if the motor remains stalled. | Same. |
| 5 | Send StopMotor and let the wheel settle before the next trial. | Same. |

Alternate A and B for at least three pairs. If the comparison is inconclusive, repeat both trials using 750 as the target and keep all other settings the same. If the 50 ms stop consistently helps, repeat Trial B with 10 ms and 100 ms stop intervals to bracket the effect.

For each run, record whether motion started, the time from the target motor_set timestamp to the first qualified GP22 rise, how many qualified rises followed while the target was held, and the motor_set PWM values and timestamps. Save raw Get Log captures frequently enough to retain the command markers in the 400-event ring. Expected motor_set sequences before the final stop are 650 -> 700 for A and 650 -> 0 -> 700 for B. If both sequences are confirmed and B reliably starts while A stalls, the drive-off interval matters. Missing or incorrect markers point back to the command path.

### PC results for direct PWM update versus stop and restart

Ran on COM5 with DSP 5.1, motor 0, direction 0, using the same setup throughout. The PWM carrier frequency was not measured by this UART test. Each command received a complete 50-byte ACK. The host held PWM 650 for 1 s after its ACK and waited 50 ms after the intermediate stop ACK in Trial B. Each target was held for the full 3 s observation window. The host waited 1.25 s after the initial stop before each trial. Trial B's DSP timestamps put the actual drive-off interval between 62.920 and 83.329 ms. The table uses the shared 25 us GP22 qualification filter.

| Target PWM | Trial | Qualified rises during first second at 650 | First qualified rise after target (ms) | Qualified rises during target hold | DSP drive-off interval (ms) |
| ---: | --- | ---: | ---: | ---: | ---: |
| 700 | Direct baseline from rest | — | 91.275 | 54 | — |
| 700 | 1A | 0 | 83.682 | 55 | — |
| 700 | 1B | 8 (invalid stalled-start setup) | 134.764 | 55 | 79.984 |
| 700 | 2A | 0 | 135.812 | 55 | — |
| 700 | 2B | 0 | No motion | 0 | 62.920 |
| 700 | 3A | 0 | No motion | 0 | — |
| 700 | 3B | 0 | No motion | 0 | 83.329 |
| 750 | 1A | 0 | 45.680 | 81 | — |
| 750 | 1B | 0 | 95.088 | 80 | 75.099 |
| 750 | 2A | 0 | 82.652 | 81 | — |
| 750 | 2B | 0 | 106.552 | 81 | 76.038 |
| 750 | 3A | 0 | 47.553 | 83 | — |
| 750 | 3B | 8 (invalid stalled-start setup) | 61.192 | 83 | 65.369 |

All trials retained the expected motor command sequence and final stop marker. At PWM 700, A started and B stalled in one usable pair, and both stalled in the other. At PWM 750, both started in both usable pairs, with the first rise later in B each time. The two pairs with movement during the PWM 650 hold are excluded from that paired comparison. A brief drive-off did not show a consistent benefit, so the conditional 10 ms and 100 ms follow-ups were skipped. The final cleanup stop was acknowledged.

Raw 50-byte replies, command ACK timing, and every motor_set PWM/timestamp sequence were saved in the PC workspace as motor_start_test_20261205_171559.jsonl. The capture contains 39 complete snapshots and 13 partial snapshots. Partial reads were cut off at the hold deadline to prioritize the stop, and complete snapshots before and after provided the command markers.

## DSP 5.2 motor 0 PWM on the direction input

Motor 0 now holds GP16 (enable) high for nonzero commands. Direction 0 applies PWM to GP17 and holds GP18 low. Direction 1 applies PWM to GP18 and holds GP17 low. During PWM-low, the enabled bridge drives both motor terminals low. Stop and PWM 0 drive all three GPIOs low, disabling the bridge. Motor 1 continues to use PWM on enable.

The PWM carrier is about 4.68 kHz and commands still use levels 0–1000. The UART layouts, opcodes, and motor event fields stay the same. A `motor_set` timestamp marks the start of the hardware update. A new PWM compare value takes effect at the next slice wrap.

The firmware built successfully. Hardware validation is pending. On the PC, repeat the DSP 5.1 start-from-rest and descending sustain measurements for motor 0 using the same supply and load. Record results for both directions, using qualified GP22 rises to measure startup delay and sustained speed. This will show whether the new drive mode sustains motion at a lower command level.

## DSP 5.2 PC validation results

Tested motor 0 on COM5 on 2026-12-12. The DSP identified itself as version 5.2 and returned GP22 conversion fields 448, 5488, and 423080514580. The tests used the existing bench setup, with supply and load assumed to match the DSP 5.1 runs. No independent supply or load measurements were taken. All commands received full ACKs, every measurement retained the expected motor setting marker, and the final stop was acknowledged.

| Direction | DSP 5.1 first ascending motion | DSP 5.2 first rise at PWM 550 | Lowest successful DSP 5.2 independent start | DSP 5.1 lowest active descending PWM | DSP 5.2 lowest active descending PWM |
| --- | ---: | ---: | --- | ---: | --- |
| Clockwise | 730 | 87.75 ms | 450, first rise at 119.89 ms | 650 | 380, 73.03 °/s |
| Counterclockwise | 740 | 62.31 ms | 360, first rise at 184.65 ms | 630 | 340, 71.79 °/s |

Both DSP 5.2 ascending sweeps started on the first tested setting, PWM 550. The DSP 5.1 counterclockwise reference is the repeat after the axis was manually freed. At PWM 1000, ascending speed was 939.15 °/s clockwise and 896.60 °/s counterclockwise on DSP 5.2, compared with 978.97 °/s and 897.16 °/s on DSP 5.1.

The first descending settings below the movement criterion were 370 clockwise (zero qualified rises in the final 0.5 s) and 330 counterclockwise (one). The criterion is at least two qualified GP22 rises between 1.500 and 2.000 s after the motor setting timestamp. Sustained speed uses qualified edges from 1.000 to 2.000 s. DSP 5.2 sustained motion 270 PWM levels lower clockwise and 290 lower counterclockwise in these sweeps.

After the sweeps, independent starts stepped down from 550 with a stop and a 2 s wait between trials. Clockwise at PWM 440 and counterclockwise at 350 produced no qualified rises during the 2 s window. Each setting was tried once. Startup delays and endpoints are observations from these runs.

The full per-PWM report and the 217 raw UART snapshots are in the PC workspace under `dsp_5_2_motor_0_validation.md`, `dsp_5_2_motor_0_20261212_171808.jsonl`, and `dsp_5_2_motor_0_starts_20261212_172829.jsonl`.

## DSP 5.2 motor 0 coast-down test

Tested on COM5 on 2026-12-12 with DSP 5.2. Each run drove motor 0 for 2 s after the start ACK, sent STOP, and observed for 2 s after the stop ACK. PWM 550, 800, and 1000 were each tested three times in each direction. A second stop timestamped the end of observation while the output was already disabled. Pre-stop motion was confirmed in every run. The final stop was acknowledged.

Coast-down is measured from the DSP stop timestamp to the final qualified GP22 transition using the 25 µs quiet-window filter and wrap-safe timestamps. The host timer measures from the PC serial write call through the complete 50-byte STOP ACK. The DSP handled STOP during that interval, so the send-to-last-edge interval is between the DSP coast-down time and that time plus the ACK round trip. The host-send column gives the lower and upper bounds on the median across three trials.

| Direction | PWM | DSP STOP to last edge, median (range), ms | Host send to last edge, median bounds, ms | Host send to ACK, median (range), ms |
| --- | ---: | ---: | ---: | ---: |
| Clockwise | 550 | 74.7 (54.5–79.7) | 74.7–90.8 | 16.1 (11.1–17.0) |
| Clockwise | 800 | 226.5 (217.5–242.1) | 226.5–249.2 | 14.8 (13.8–22.8) |
| Clockwise | 1000 | 299.0 (293.8–314.7) | 299.0–312.9 | 11.7 (10.6–19.2) |
| Counterclockwise | 550 | 76.2 (72.8–106.2) | 76.2–99.7 | 16.6 (16.0–23.5) |
| Counterclockwise | 800 | 222.3 (214.9–233.0) | 222.3–246.1 | 16.6 (13.2–23.8) |
| Counterclockwise | 1000 | 328.6 (304.0–372.8) | 328.6–347.4 | 16.2 (11.4–18.8) |

Every trial had at least 1.63 s without a raw GP22 transition after the last raw edge. The sensor can miss residual movement within an edge interval. Treat the reported times as time to the last observable motion.

Per-trial results and raw UART frames are in the PC workspace under `dsp_5_2_motor_0_stop_qpc_20261212_173502.csv` and `dsp_5_2_motor_0_stop_qpc_20261212_173502.jsonl`.

## DSP 5.2 motor 0 validation summary

PWM on the active direction input is the preferred motor 0 drive mode for this bench setup. It started from rest at lower PWM and sustained motion well below the DSP 5.1 limits. DSP 5.2 holds enable high during drive, applies PWM to the selected direction input, and drives enable and both direction inputs low on STOP.

Tests ran on COM5 on 2026-12-12. Direction labels follow the app wiring convention. The supply and load were assumed to match the DSP 5.1 setup. GP22 edges used the 25 µs qualification filter.

### Starting from rest and sustaining motion

| Direction | Successful independent starts from rest | First lower start that failed | Lowest active descending PWM, DSP 5.1 → 5.2 | First inactive descending PWM, DSP 5.2 |
| --- | --- | ---: | --- | ---: |
| Clockwise | 450–550 in steps of 10 | 440 | 650 → 380 | 370 |
| Counterclockwise | 360–550 in steps of 10 | 350 | 630 → 340 | 330 |

Independent starts were made after a STOP and a 2 s wait. The motor was at rest between trials and its temperature was not controlled. Each startup setting was tried once. At the lowest successful settings, the first qualified rise was at 119.89 ms clockwise and 184.65 ms counterclockwise. In the ascending sweeps, both directions started at PWM 550 and continued in steps of 10 through 1000. The DSP 5.1 ascending sweeps first showed motion at 730 clockwise and 740 counterclockwise. The counterclockwise reference came from the repeat after the axis was manually freed.

The descending sweeps started at 800 and dropped by 10 while the motor remained driven. An active setting produced at least two qualified rises in the final 0.5 s of the 2 s window. The two sweeps together demonstrated motion at every tested 10-point step from 380 through 1000 CW and 340 through 1000 CCW. The lower endpoints apply to reductions while already moving.

### Output-axis angular velocity versus PWM

Values are speed magnitudes in degrees per second. Ascending speed is measured from the first qualified rise after the PWM command through 2.000 s. Descending speed is measured between the first and last qualified edges in the 1.000–2.000 s window and reported only at active settings. A dash indicates that the sweep did not produce an active measurement for that setting.

| PWM | Ascending CW | Ascending CCW | Descending CW | Descending CCW |
| ---: | ---: | ---: | ---: | ---: |
| 340 | — | — | — | 71.79 |
| 350 | — | — | — | 80.42 |
| 360 | — | — | — | 99.77 |
| 370 | — | — | — | 114.74 |
| 380 | — | — | 73.03 | 124.90 |
| 390 | — | — | 95.98 | 139.11 |
| 400 | — | — | 89.71 | 148.09 |
| 410 | — | — | 93.10 | 166.41 |
| 420 | — | — | 105.67 | 184.14 |
| 430 | — | — | 138.88 | 197.15 |
| 440 | — | — | 158.51 | 211.58 |
| 450 | — | — | 178.83 | 226.05 |
| 460 | — | — | 217.01 | 239.86 |
| 470 | — | — | 227.44 | 255.69 |
| 480 | — | — | 246.79 | 271.61 |
| 490 | — | — | 249.82 | 283.88 |
| 500 | — | — | 255.83 | 301.46 |
| 510 | — | — | 266.93 | 318.42 |
| 520 | — | — | 302.72 | 335.36 |
| 530 | — | — | 301.30 | 348.97 |
| 540 | — | — | 327.52 | 361.20 |
| 550 | 245.43 | 336.87 | 348.74 | 369.14 |
| 560 | 298.01 | 371.96 | 355.86 | 340.04 |
| 570 | 316.85 | 396.73 | 372.80 | 372.96 |
| 580 | 347.01 | 403.77 | 335.17 | 385.51 |
| 590 | 354.51 | 410.36 | 410.61 | 404.80 |
| 600 | 376.74 | 434.09 | 422.55 | 420.98 |
| 610 | 395.41 | 433.21 | 400.38 | 441.64 |
| 620 | 410.58 | 456.67 | 447.14 | 460.71 |
| 630 | 426.50 | 450.01 | 404.28 | 420.03 |
| 640 | 443.23 | 469.88 | 462.73 | 433.98 |
| 650 | 456.40 | 476.00 | 442.92 | 460.51 |
| 660 | 474.44 | 470.24 | 449.13 | 487.17 |
| 670 | 486.69 | 474.34 | 500.52 | 511.87 |
| 680 | 501.45 | 499.59 | 481.14 | 532.99 |
| 690 | 516.24 | 543.17 | 545.00 | 544.70 |
| 700 | 531.29 | 563.45 | 512.88 | 562.98 |
| 710 | 538.95 | 568.74 | 523.61 | 587.68 |
| 720 | 559.56 | 572.10 | 540.32 | 579.40 |
| 730 | 573.68 | 563.98 | 554.32 | 553.70 |
| 740 | 591.10 | 568.29 | 573.79 | 563.21 |
| 750 | 605.14 | 581.06 | 590.91 | 577.42 |
| 760 | 618.35 | 587.94 | 593.72 | 586.34 |
| 770 | 636.55 | 611.42 | 604.19 | 597.68 |
| 780 | 650.25 | 632.07 | 623.97 | 607.84 |
| 790 | 664.86 | 652.40 | 636.02 | 626.04 |
| 800 | 675.95 | 647.32 | 658.45 | 646.01 |
| 810 | 688.60 | 660.61 | — | — |
| 820 | 698.86 | 681.20 | — | — |
| 830 | 717.28 | 709.03 | — | — |
| 840 | 733.40 | 721.88 | — | — |
| 850 | 747.58 | 721.92 | — | — |
| 860 | 759.43 | 737.02 | — | — |
| 870 | 770.78 | 745.30 | — | — |
| 880 | 788.40 | 753.70 | — | — |
| 890 | 800.88 | 760.99 | — | — |
| 900 | 812.35 | 777.10 | — | — |
| 910 | 829.78 | 785.45 | — | — |
| 920 | 838.65 | 832.18 | — | — |
| 930 | 853.14 | 826.26 | — | — |
| 940 | 865.52 | 829.45 | — | — |
| 950 | 880.47 | 837.75 | — | — |
| 960 | 892.13 | 848.00 | — | — |
| 970 | 901.92 | 862.25 | — | — |
| 980 | 921.32 | 870.70 | — | — |
| 990 | 929.44 | 897.99 | — | — |
| 1000 | 939.15 | 896.60 | — | — |

### Post-STOP output-axis travel versus pre-STOP angular velocity

The GP22 calibration gives 14.6939° per full cycle, 6.2167° from rise to fall, and 8.4772° from fall to rise, at 42.3080514580% high duty cycle. Pre-STOP speed uses the last three complete rising-edge cycles before the DSP STOP marker. Travel is measured from the interpolated position at that marker to the final qualified edge, assuming continued rotation in the commanded direction. GP22 cannot resolve residual travel within the final partial interval.

| Direction | PWM before STOP | Pre-STOP speed, median (range), °/s | Post-STOP travel, median (range), ° |
| --- | ---: | ---: | ---: |
| Clockwise | 550 | 333.8 (285.7–342.0) | 18.9 (12.6–19.0) |
| Clockwise | 800 | 697.3 (677.3–714.8) | 94.4 (90.7–94.7) |
| Clockwise | 1000 | 920.5 (867.5–942.5) | 149.9 (146.2–152.2) |
| Counterclockwise | 550 | 311.7 (301.8–323.5) | 18.0 (16.9–21.1) |
| Counterclockwise | 800 | 639.5 (626.8–651.6) | 87.1 (86.7–87.8) |
| Counterclockwise | 1000 | 891.5 (866.8–897.2) | 156.1 (153.2–165.5) |

Each stop setting had three trials. Travel increased with pre-STOP speed in both directions. The final stop was acknowledged.

Per-PWM measurements and startup delays are in the PC workspace report `dsp_5_2_motor_0_validation.md`. Coast-down measurements and raw UART captures are linked in `dsp_5_2_motor_0_stop_test.md`.

## DSP 6.0 timed motor pulse

Check for DSP 6.0 before sending opcode 263 (`kPulseMotor`). Pack one 50-byte request with `struct.pack("<HBBHI40x", 263, motor, direction, pwm, duration_us)`. The fields start at offsets 0, 2, 3, 4 and 6 respectively. Motor IDs are 0 and 1. Direction 0 is forward and 1 is reverse. PWM is clamped to 1000. Zero PWM or zero duration stops the selected motor immediately. An invalid motor or direction returns a 50-byte string reply (opcode 1).

Example: motor 0 forward at PWM 550 for 5 ms starts with `07 01 00 00 26 02 88 13 00 00`, followed by 40 zero bytes. The DSP stops any existing drive on that motor, preloads the PWM compare, waits for a carrier wrap, and starts the pulse. The main loop continues decoding GP22 while the pulse is active. At the first motor-manager check on or after the deadline, the DSP stops the motor and returns the 50-byte ACK (opcode 0). The shaft can continue to coast.

Use one outstanding request. Set the PC read timeout above the pulse duration plus the usual UART/USB margin. The DSP accepts the next command after replying. A second command sent during a pulse cannot interrupt it. A timeout leaves pulse execution uncertain, so do not automatically retry a motion command.

For bench validation, compare 5 ms, 30 ms, and 50 ms pulses in both directions. Read the event log after the ACK and compare the nonzero and stop `motor_set` timestamps to the requested duration. These timestamps measure software updates. Use a scope on enable and the selected direction input to measure the shortest physical bursts. Hardware timing validation is pending.

## DSP 7.0 motor 0 pulse calibration

| PC command | Opcode | Behavior |
| --- | ---: | --- |
| Calibrate motor 0 | 264 | Moves the motor, returns the two new factors after parking, or returns a string error (opcode 1) on failure. Allow 125 s for the reply. |
| Read motor 0 calibration | 265 | Immediately reads the last successful factors from DSP RAM without moving the motor. Both are IEEE-754 quiet NaNs before the first success after reboot. A failed run preserves the previous pair. |

Both requests are 50 bytes, with the little-endian opcode at offset 0 and 48 zero bytes. Both target motor 0. A successful reply has opcode 4, then two little-endian binary32 values at offsets 2 (CW) and 6 (CCW), followed by 40 zero bytes. Each factor is a positive output-axis angle in degrees per 10 ms pulse at PWM 1000. Use one outstanding request. During calibration the DSP continues processing pulses and GP22, and accepts the next UART request after replying. If a read times out, avoid automatically repeating the motion command.

Suggested PC wrappers using the host's single-request exchange function, which writes one request and reads a complete 50-byte reply with the specified timeout in seconds:

```python
import struct

def _calibration_request(exchange, opcode, timeout_s):
    reply = exchange(struct.pack("<H48x", opcode), timeout_s=timeout_s)
    if len(reply) != 50:
        raise ValueError("Incomplete calibration reply")
    op, cw, ccw = struct.unpack("<Hff40x", reply)
    if op == 1:
        raise RuntimeError(reply[2:].split(b"\x00", 1)[0].decode("ascii"))
    if op != 4:
        raise ValueError(f"Unexpected calibration reply opcode {op}")
    return cw, ccw

def calibrate_motor(exchange):
    return _calibration_request(exchange, 264, 125)

def get_motor_calibration(exchange):
    return _calibration_request(exchange, 265, 1)
```

The DSP qualifies rising and falling edges after 25 µs of quiet in the DMA samples. It stops motor 0, waits for settling, then searches clockwise for a boundary with 2 ms pulses. Around the start and turnaround references it alternates direction and halves the pulse width down to 0.5 ms. Four misses at a width cause it to double the width up to 10 ms. Alignment drive ends as soon as a qualified edge is observed or the pulse expires. Multiple edges during one alignment step invalidate the reference.

The DSP approaches each measurement start in the direction of travel. Each leg traverses four consecutive edge intervals (two full cycles, about 29.39°). It counts full 10 ms pulses including those with no transition, and includes crossings during coast. The estimate divides the two-cycle angle by that direction's pulse count. Between pulses the DSP allows at least 350 ms from the scheduled end and 350 ms from the last observed qualified edge. After the return leg it recrosses the starting boundary in both directions and leaves the bridge disabled. GP22 cannot resolve the final sub-edge offset.

The run terminates on loss of capture continuity, boundary overshoot, exhausted alignment retries, or a 120 s deadline. PC bench check: after reboot, query for two NaNs (`math.isnan`), run calibration, then query again and compare the two float values with the successful run. Record repeatability, pulse counts and visible parking error under the intended load.

## DSP 8.0 motor 0 position

Request 266 (`kGetMotorPosition`) reads the last qualified GP22 boundary angle without moving the motor. Send a 50-byte little-endian request with 48 zero bytes after the opcode. The 50-byte reply contains opcode 5 at offset 0, an IEEE-754 binary32 angle in degrees at offset 2, and 44 zero bytes. The angle is signed, with CW positive and CCW negative, and accumulates across revolutions.

```python
import struct

def get_motor_position(exchange):
    reply = exchange(struct.pack("<H48x", 266), timeout_s=1)
    op, degrees = struct.unpack("<Hf44x", reply)
    if op != 5:
        raise ValueError(f"Unexpected position reply opcode {op}")
    return degrees
```

Display NaN as unknown. Position starts as NaN after reboot. When opcode 264 succeeds, the DSP assigns 0° to the final parking crossing. Between qualified edges it holds the last angle. In continuous motion the traversed high interval contributes about 6.22° and the low interval about 8.48°. STOP preserves the last drive direction while the shaft coasts. After a settled reversal the first crossing revisits the same boundary and contributes 0°.

The direction model assumes the shaft follows the commanded drive and coasts in that direction after STOP. For a reversal, the DSP requires drive off and at least 350 ms since both drive-off and the last qualified edge, with GP22 decoding caught up. An unresolved reversal, a crossing timed at or before the direction change but qualified afterward, or a DMA capture gap invalidates the reference. A subsequent successful calibration establishes a new zero. Position uses the measured GP22 duty fraction to estimate the two angular intervals.

PC bench check: query after boot and after calibration, then compare successive readings with the qualified GP22 log during a move and coast-down. For a settled reversal, check the angle at the first recrossing and the signed increment at the following edge.
