# Advanced C270 TeleOp

This folder adds a separate TeleOp. It does not replace or edit any existing
TeleOp, test, Pedro, or constants file.

## Source of truth

The drivetrain and Pinpoint are instantiated with:

`org.firstinspires.ftc.teamcode.pedro.Constants.createFollower(hardwareMap)`

This intentionally reuses the team's canonical mecanum directions, hardware
names, Pinpoint device name, encoder resolution, pod offsets, and encoder
directions. Do not duplicate those settings in this package.

The mechanism values are isolated in `AdvancedTuning.java`. They are based on
the current team TeleOp and PIDF tuner files:

- flywheel: 28 ticks/rev, 2800 RPM, PIDF 150 / 0 / 0 / 12.7
- turret: 384.5 motor counts/rev, 2.75:1 reduction, positive encoder sign
- booster: 1500 RPM target, motor ticks/rev read from the configured motor type
- intake: reversed direction
- flower: continuous-rotation servo named `flower`
- camera: `Webcam 1`, 640x480

## One-gamepad controls

| Control | Action |
|---|---|
| Left stick | Field-centric mecanum drive |
| Right stick X | Rotate chassis |
| Right bumper | Toggle slow-drive mode |
| A | Toggle C270 auto-aim |
| B | Toggle flywheel |
| X | Toggle RED / BLUE alliance |
| Y | Re-zero the local field heading while stationary (then re-enable aim) |
| Left trigger | Toggle intake |
| Left bumper | Reverse intake while held |
| Right trigger | Request booster feed; gated by flywheel/aim readiness |
| D-pad up/down | Run flower CRServo forward/reverse |
| D-pad left/right | Manual turret jog; also used for slow homing during INIT |

The turret may only auto-aim after both hall sensors report the center state
simultaneously. The homing reference is stored in software; the motor encoder
is not reset at an arbitrary position.

## Camera geometry that must be measured

The current advanced Limelight TeleOp sets the camera as turret-mounted, so
`CAMERA_ON_TURRET` defaults to true. Verify that the C270 is physically mounted
on the turret. If it is chassis-mounted, set that value to false.

The following values are deliberately set to zero until measured:

- camera yaw and pitch relative to the turret/chassis
- camera lens translation relative to the turret pivot or chassis tracking point
- turret pivot translation relative to the Pedro tracking point
- camera height above the tiles

These are not software calibration values that can be guessed. A few inches
of translation or a few degrees of yaw can produce a substantial field-target
error. The Advanced TeleOp will still build and run with zero offsets, but
target field coordinates will not be trustworthy until these values are
measured and entered.

The tracker uses the FTC SDK cluster pose directly. It does not use a static
field-coordinate table because BioBuzz CELLs tip and move. It selects clusters
whose metadata name begins with the selected alliance and whose absolute roll
is less than 90 degrees, following FIRST's cluster targeting guidance.

## Recommended test order

1. Run **Advanced: C270 Cluster Diagnostic** first. Verify the correct cluster
   name, range, bearing, roll, and percent-visible values from several angles.
2. With the robot disabled from driving, verify both hall sensors read HIGH
   at the physical turret center. Confirm the D-pad homing direction before
   using the competition TeleOp.
3. Verify the camera mount flag and physically measure the camera and turret
   offsets. Do not assume the zero placeholders are accurate.
4. Start with the robot wheels clear of the floor and mechanisms unobstructed.
   Check turret direction, soft limits, flywheel direction, and booster gate.
5. Test stationary auto-aim before testing while driving. Compare the desired
   turret angle against the camera's measured bearing.
6. Only then test field-centric driving, chassis rotation, temporary camera
   occlusion, and repeated target acquisition.

No source code can guarantee competition accuracy without these physical
checks and on-robot validation. Keep the existing known-working TeleOp
available as a fallback until the new one has been tested through a full
practice match.
