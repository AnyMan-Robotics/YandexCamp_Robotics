# Required real-robot calibration before the final long run

The software interfaces are frozen, but noise and dynamics values in `robot_hardware_contract_v1.yaml` remain provisional until measured.

1. Record all five IR channels at 20 Hz against the red ball, a wall, matte black material, glossy material, and angled surfaces. Save raw ADC/digital values, timestamps, detection misses, and false positives. Convert only at the shared preprocessing boundary.
2. Record camera capture and YOLO publish timestamps on Raspberry Pi. Measure offset error, bbox jitter, false positives, false negatives, and latency versus distance and head angle.
3. Command head steps and ramps through -180, -90, 0, 90, and 180 degrees. Measure velocity, acceleration, latency, backlash, and verify there is no wraparound.
4. Repeat motor PWM steps for each side, straight motion, in-place turns, and arcs at different battery levels and surfaces. The robot has no encoders, so use an external camera/AprilTag or measured video trajectory for system identification.
5. Put the fixed claw at its real working pose and test the 5 cm ball centered, offset, too far, side-on, behind an obstacle, and approaching quickly. Confirm 0.30 s debouncing does not accept a wall or a single pulse.

Do not start `config_final.yaml` until the measured distributions replace every `provisional_*` value and validation/holdout runs pass.
