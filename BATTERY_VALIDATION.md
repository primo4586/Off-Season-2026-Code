# Battery current management – validation required

Draft changes; do not deploy directly to competition. Current limits and ramps are initial test values, not validated settings.

- Check real motor configurations in Phoenix Tuner, including shooter follower and steer controllers. Confirm shooter gearing physically; recalibrate RPM and shot tables after changing the ratio.
- Hood now targets 0 degrees instead of applying constant -3 V. Verify homing, encoder direction, soft limits and position loop before enabling; previous code intentionally bypassed position control. Restore safe behavior if calibration is incorrect.
- Intake agitation reduced from -10 to -5 V; verify ball flow. Position-based termination is deferred until encoder direction and endpoints are verified. Add jam detection and zero-output pauses after verifying YAMS command end behavior.
- Shooter now uses zero duty cycle at idle, and a 0.25 s closed-loop ramp. Test spin-up and recovery; verify follower settings and coast behavior.
- Joystick translation and rotation are rate-limited; autonomous path constraints are unchanged. Test direction changes, aiming, command transitions and emergency stop.
- Log battery voltage, brownouts, per-module supply current and mechanism currents. Compare identical driving/shooting tests with a known healthy battery. Use PDH/DS logs for total current and channel mapping; check battery internal resistance, connectors and wiring.
- Run ./gradlew build with WPILib dependencies; then test on blocks and carpet before merging. No hardware tests or build performed in this review.
