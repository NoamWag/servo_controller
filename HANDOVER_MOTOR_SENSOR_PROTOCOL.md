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
