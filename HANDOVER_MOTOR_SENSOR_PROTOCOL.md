# Motor sensor and calibration handover

## Latest motor 0 sweep

The live test used DSP 5.1 with PWM at about 4.68 kHz. The PC counted qualified GP22 edges in 3-second windows. The upward sweep used steps of 50 PWM units and the downward sweep used steps of 10 after the motor was turning.

| Sweep | PWM | Qualified GP22 edges in 3 s |
| --- | ---: | ---: |
| Up | 650 | 0 |
| Up | 700 | 107 |
| Down | 630 | 37 |
| Down | 620 | 5 |
| Down | 610 | 0 |

- **Startup:** 700 was the lowest tested setting that started motion. Under the test conditions, the startup threshold is above 650 and at or below 700.
- **Continued motion:** 630 was the lowest tested setting with clear continued rotation. The motor slowed at 620. The five edges there could represent coasting toward a stall or slow sustained rotation. Hold 620 longer and examine the gaps between successive qualified rising edges. If the gaps grow and the edges cease, the motor stalled. No edges were recorded at 610.
- Keep startup and sustain thresholds separate in the calibration. Record direction and load for each run. The sweep counts above are edge counts. Use qualified rising-to-rising periods for speed estimates.

## Working with the PC agent

Use [SERVO_INTEGRATE.md](SERVO_INTEGRATE.md) as the shared handoff between the DSP and Python Codex sessions. Tell both sessions to read the same file. The DSP session records protocol changes, firmware versions, expected wire values, and test requests. The PC session appends implementation status, raw capture examples, and live test results. Label each entry with the relevant side and firmware version when known. Notify the other session when a new entry is ready to read.

For a UART API change, bump the DSP major version and document the opcodes, byte layouts, and expected values in the shared file. Keep the 48-byte packed payload unions and 50-byte frames covered by compile-time checks.

## Next milestone

Measure steady output speed versus PWM under known conditions, beginning with motor 0. Start from rest for startup trials. For sustain trials, start at a known working setting, step down, and let the speed settle before collecting measurements. Keep the raw GP22 trace for diagnosis and use qualified rises for calibration.

Convert each rising-to-rising interval using the output angle returned by the DSP. Fit the steady-state PWM-to-speed relationship above the stall region. Use that model as a starting command for closed-loop speed control, then correct the command using measured speed. Motor 1 needs a sensor before the same feedback method can be applied to it.

## Next week: estimate output position from GP22

Start with an offline replay in the PC tool. Use qualified GP22 edges in capture order, with the 25 us quiet window and the timestamp of the first crossing in each accepted burst. Use wrap-safe elapsed times and set the first qualified rise to zero. For a run in a known, constant direction, accumulate signed output-wheel angles at the edge timestamps.

| Qualified transition | Output angle traveled |
| --- | ---: |
| Rise to fall | 0.10850 rad (6.22 deg) |
| Fall to rise | 0.14795 rad (8.48 deg) |
| Rise to next rise | 4*pi/49 rad (14.69 deg) |

The rising-to-falling estimate multiplies the full tick by the measured high fraction of 42.3080514580%. The falling-to-rising estimate uses the remaining fraction. Check that split on steady-speed captures at several PWM levels in both directions before relying on it at low speed or during acceleration.

Plot the angle references at their original timestamps and linearly interpolate between consecutive edges. Keep the raw GP22 trace available for comparison. Verify that each complete rising-to-rising cycle advances the angle by one full tick.

After validating the offline estimate, try a live estimator for the proposed DSP position loop. Estimate speed from recent qualified intervals using angle divided by elapsed time. Project from the last edge, bound the estimate at the next expected edge angle, and flag it as uncertain if that edge is overdue. GP22 provides relative position from the chosen reference. Absolute position requires a home reference. One GP22 channel cannot determine rotation direction, and a reversal can cross the same physical boundary again. Validate starts, coasting, and reversals before using the estimate for closed-loop positioning.

## Proposed DSP motor 0 position controller

Implement the position loop on the DSP. Compute signed position error as target angle minus estimated angle. Use its sign to choose direction and its magnitude to set the running PWM. The preferred normal operating region is 800–1000. The proposed positioning experiment uses a PWM 800 startup kick and a lower, calibrated running range around 650–800 so the axis can slow near the target.

- From rest, apply PWM 800 in the requested direction. End the kick when qualified GP22 motion is confirmed, with a bounded timeout followed by a stop if there is no motion. Choose the confirmation criterion and timeout using more startup captures. A few-millisecond pulse is still unverified.
- Once moving, scale PWM with the absolute position error. Tune the minimum sustained PWM by direction and load. Use a target-angle deadband and measure coast-down to tune when to remove drive. If motion ceases outside the deadband, handle the stall explicitly before issuing another kick. Stop and let the axis settle before reversing.
- Use qualified GP22 edges on the DSP monotonic clock to update position. The current calibration is 4*pi/49 rad per rising-to-rising cycle, with a measured high fraction of 42.3080514580%. The high and low fractions can estimate the two phase angles. GP22 alone provides unsigned travel, so the DSP needs a position reference and a direction model that covers starts, coast-down, and reversal. The PC currently qualifies transitions using a 25 us quiet window.

### PC measurements supporting the plan

All runs below used motor 0 and DSP 5.1. The PC uses direction 0 for clockwise and direction 1 for counterclockwise under the current wiring convention. Each setting in the fine sweeps was measured once. Use separate direction curves and treat startup and sustained-motion thresholds as dependent on load and setup.

| Test | Clockwise | Counterclockwise |
| --- | --- | --- |
| Continuous upward sweep, PWM 550–1000 in steps of 10 | First movement at 730. Measured 582 deg/s at 800 and 979 deg/s at 1000. | After the operator manually freed a sticking axis, the repeat first moved at 740 after 1.88 s. It measured 516 deg/s at 800 and 897 deg/s at 1000. The initial sweep yielded no sustained speed. |
| Continuous downward sweep from 800 in steps of 10 | Last active setting was 650 at 104 deg/s. No GP22 edges in the final 0.5 s at 640. | Last active setting was 630 at 80 deg/s. No GP22 edges in the final 0.5 s at 620. |

The PC kick test started clockwise from rest, sent PWM 800, waited roughly 50 ms after the ACK, then sent PWM 650. DSP motor_set timestamps measured a 100.078 ms kick and 2048.684 ms at 650. The first qualified GP22 rise was 33.449 ms after the kick started. Two qualified rises occurred during the kick and five after dropping to 650. The last rise was about 385 ms after the drop and the final 0.5 s had no rises. The kick started motion, but 650 did not sustain it in this run even though it had sustained motion in the descending sweep.

At 115200 baud with 8N1, the 50-byte command and ACK together take about 8.7 ms on the wire. The PC's one-request-at-a-time exchange also incurs variable USB and software delays. Use DSP-side timing for a repeatable short pulse.

The measurement tables and plots are in the PC workspace at C:\Users\user\PycharmProjects\SerialCommRasp:

- motor_0_clockwise_pwm_speed.md
- motor_0_counterclockwise_pwm_speed_retry_20261205_193501.md
- motor_0_cw_ccw_pwm_speed.png
- motor_0_descending_pwm_speed.md and motor_0_descending_pwm_speed.png

## Motor 0 high-resolution angular speed vs PWM

These are the measured per-setting speeds for motor 0 on DSP 5.1. Speeds are unsigned magnitudes in degrees per second. An em dash means no movement was detected at that setting. Entries marked 'Not tested' fall beyond the sweep endpoint. Each setting was measured once in each sweep.

### Rising PWM ramp from rest

Each direction started at rest at PWM 550, then increased by 10 per step without stopping between commands. Only the beginning of each ramp was a start from rest. Speed is the average from the first qualified GP22 rise through 2.000 s after the DSP command. The counterclockwise repeat followed the operator manually freeing the sticking axis.

| PWM | CW (deg/s) | CCW, repeat (deg/s) | CCW, initial stuck-axis run (deg/s) |
| ---: | ---: | ---: | ---: |
| 550 | — | — | — |
| 560 | — | — | — |
| 570 | — | — | — |
| 580 | — | — | — |
| 590 | — | — | — |
| 600 | — | — | — |
| 610 | — | — | — |
| 620 | — | — | — |
| 630 | — | — | — |
| 640 | — | — | — |
| 650 | — | — | 21.17 |
| 660 | — | — | — |
| 670 | — | — | — |
| 680 | — | — | — |
| 690 | — | — | — |
| 700 | — | — | — |
| 710 | — | — | — |
| 720 | — | — | — |
| 730 | 377.16 | — | — |
| 740 | 413.74 | 176.80 | — |
| 750 | 444.57 | 373.64 | — |
| 760 | 467.19 | 445.84 | — |
| 770 | 500.42 | 465.14 | — |
| 780 | 520.02 | 493.28 | — |
| 790 | 557.95 | 503.61 | — |
| 800 | 581.79 | 516.05 | — |
| 810 | 614.20 | 541.37 | — |
| 820 | 642.96 | 576.24 | — |
| 830 | 673.39 | 597.09 | — |
| 840 | 705.97 | 622.85 | — |
| 850 | 738.44 | 658.08 | — |
| 860 | 763.34 | 680.28 | — |
| 870 | 793.19 | 705.96 | — |
| 880 | 815.51 | 733.29 | — |
| 890 | 836.09 | 751.38 | — |
| 900 | 864.56 | 774.75 | — |
| 910 | 886.41 | 801.94 | — |
| 920 | 903.66 | 818.19 | — |
| 930 | 922.39 | 839.41 | — |
| 940 | 940.24 | 865.09 | — |
| 950 | 953.53 | 881.20 | — |
| 960 | 959.80 | 877.25 | — |
| 970 | 965.52 | 883.84 | — |
| 980 | 975.14 | 877.27 | — |
| 990 | 976.05 | 899.56 | — |
| 1000 | 978.97 | 897.16 | — |

The initial CCW result at PWM 650 (21.17 deg/s) was a brief transient followed by no further motion. The repeat at PWM 740 (176.80 deg/s) started at 1.882 s, so that speed represents only the end of its measurement window.

### Falling PWM ramp while moving

Each direction started from rest at PWM 800, then decreased by 10 while the drive remained active. Speed is averaged between qualified edges in the 1.000 to 2.000 s interval after the DSP command. The sweep ended at the first setting with fewer than two qualified rises in the final half-second. There were no raw GP22 edges at either endpoint.

| PWM | CW (deg/s) | CCW (deg/s) |
| ---: | ---: | ---: |
| 800 | 488.16 | 496.74 |
| 790 | 458.28 | 480.24 |
| 780 | 430.54 | 456.89 |
| 770 | 403.51 | 477.84 |
| 760 | 372.95 | 452.36 |
| 750 | 341.73 | 422.41 |
| 740 | 320.31 | 393.13 |
| 730 | 292.72 | 361.60 |
| 720 | 276.42 | 335.43 |
| 710 | 284.89 | 309.87 |
| 700 | 256.19 | 277.26 |
| 690 | 219.14 | 248.36 |
| 680 | 175.78 | 220.49 |
| 670 | 123.27 | 183.37 |
| 660 | 115.95 | 166.42 |
| 650 | 103.71 | 138.36 |
| 640 | — | 112.67 |
| 630 | Not tested | 79.64 |
| 620 | Not tested | — |
