package org.firstinspires.ftc.teamcode.teleop;

import com.qualcomm.hardware.gobilda.GoBildaPinpointDriver;
import com.qualcomm.hardware.limelightvision.LLResult;
import com.qualcomm.hardware.limelightvision.LLResultTypes;
import com.qualcomm.hardware.limelightvision.Limelight3A;
import com.qualcomm.hardware.lynx.LynxModule;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.PIDFCoefficients;

import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
import org.firstinspires.ftc.robotcore.external.navigation.Pose2D;
import org.firstinspires.ftc.robotcore.external.navigation.Pose3D;
import org.firstinspires.ftc.robotcore.external.navigation.UnnormalizedAngleUnit;

import java.util.Arrays;
import java.util.List;

/**
 * Limelight + Pinpoint field-coordinate turret aiming.
 *
 * Aim priority while auto aim is enabled:
 *   1) Fresh cluster detection from Limelight tags 42-45.
 *   2) Pinpoint-based aim at FIELD_TARGET_X / FIELD_TARGET_Y when cluster vision is unavailable.
 *
 * In parallel, Limelight MegaTag field pose measurements gently correct Pinpoint drift.
 * This requires a valid FTC field map and the camera pose configured in Limelight Hardware
 * Manager for the turret's zero/forward position. The rotating turret angle is compensated here.
 *
 * Pedro field coordinates are used for the target and telemetry. The Pinpoint pose is
 * transformed into that coordinate system before any aiming calculations are performed.
 */
@TeleOp(name = "GetAmazedAutoAim", group = "Competition")
public class LimelightV1TeleOp extends LinearOpMode {

    // ---------------------------------------------------------------------
    // HARDWARE
    // ---------------------------------------------------------------------
    private DcMotor frontLeft, frontRight, backLeft, backRight;
    private DcMotor intake, booster;
    private DcMotorEx flywheel, turret;
    private GoBildaPinpointDriver pinpoint;
    private Limelight3A limelight;

    // ---------------------------------------------------------------------
    // FIXED FIELD GEOMETRY (PEDRO COORDINATES)
    // ---------------------------------------------------------------------
    private static final double START_PEDRO_X = 96.0;
    private static final double START_PEDRO_Y = 120.0;
    private static final double START_PEDRO_HEADING_DEG = 270.0;

    private static final double FIELD_TARGET_X = 84.12;
    private static final double FIELD_TARGET_Y = 87.42;

    // Pinpoint coordinates are rotated relative to Pedro's field axes:
    // Pinpoint X = forward-axis coordinate, Pinpoint Y = strafe-axis coordinate.
    // PedroX = PinpointY + 72; PedroY = 72 - PinpointX.
    // For Pedro (96,120,270), the equivalent Pinpoint pose is (-48,24,0).
    private static final double FIELD_CENTER = 72.0;

    // Keep false to preserve any offsets already configured in the Pinpoint.
    // Set true ONLY after measuring the actual pod offsets from the robot tracking point.
    private static final boolean WRITE_PINPOINT_OFFSETS = false;
    private static final double PINPOINT_X_OFFSET_MM = 0.0; // left +, right -
    private static final double PINPOINT_Y_OFFSET_MM = 0.0; // forward +, backward -

    // ---------------------------------------------------------------------
    // FLYWHEEL
    // ---------------------------------------------------------------------
    private static final double FLYWHEEL_TICKS_PER_REV = 28.0;
    private static final double FLYWHEEL_TARGET_RPM = 2800.0;
    private static final double FLYWHEEL_TARGET_TPS =
            FLYWHEEL_TARGET_RPM * FLYWHEEL_TICKS_PER_REV / 60.0;
    private static final double FLYWHEEL_P = 100.0;
    private static final double FLYWHEEL_I = 0.0;
    private static final double FLYWHEEL_D = 0.0;
    private static final double FLYWHEEL_F = 12.7;

    // ---------------------------------------------------------------------
    // TURRET GEOMETRY
    // ---------------------------------------------------------------------
    private static final double MOTOR_TICKS_PER_REV = 384.5;
    private static final double TURRET_GEAR_RATIO = 2.75;
    private static final double TURRET_TICKS_PER_REV = MOTOR_TICKS_PER_REV * TURRET_GEAR_RATIO;
    private static final double TURRET_ANGLE_SIGN = 1.0;
    private static final double RIGHT_DIR = -TURRET_ANGLE_SIGN;

    // Set this if the encoder's zero position is not exactly robot-forward.
    private static final double TURRET_ZERO_OFFSET_DEG = 0.0;

    // ---------------------------------------------------------------------
    // TURRET CONTROL TUNING
    // These are STARTING VALUES, not guaranteed gains. Tune on the actual mechanism.
    // ---------------------------------------------------------------------
    private static final double AUTO_MAX_DEG_PER_SEC = 550.0;
    private static final double AUTO_ACCEL_DEG_PER_SEC2 = 2200.0;
    private static final double MANUAL_MAX_DEG_PER_SEC = 240.0;
    private static final double MANUAL_ACCEL_DEG_PER_SEC2 = 1100.0;
    private static final double MANUAL_LEAD_DEG = 90.0;

    // Inner-loop PIDF. Output is motor power, not an FTC SDK velocity command.
    // KV is power per degree/second. KA is power per degree/second^2.
    private static final double TURRET_KP = 0.015;
    private static final double TURRET_KI = 0.0;
    private static final double TURRET_KD = 0.00045;
    private static final double TURRET_KV = 1.0 / 800.0;
    private static final double TURRET_KA = 0.0;
    private static final double TURRET_KS = 0.0;

    private static final double INTEGRAL_ZONE_DEG = 8.0;
    private static final double INTEGRAL_MAX_ABS = 2.0;
    private static final double POSITION_DEADBAND_DEG = 0.40;
    private static final double VELOCITY_DEADBAND_DEG_PER_SEC = 3.0;
    private static final double MAX_PROFILE_LAG_DEG = 45.0;
    private static final double TURRET_MAX_POWER = 0.92;
    private static final double TURRET_POWER_SLEW_PER_SEC = 35.0;

    // Optional wire-protection limits. Enable only after checking your actual turret travel.
    private static final boolean ENABLE_SOFT_LIMITS = false;
    private static final double TURRET_MIN_DEG = -200.0;
    private static final double TURRET_MAX_DEG = 200.0;

    // ---------------------------------------------------------------------
    // PREDICTION / FILTERING
    // ---------------------------------------------------------------------
    private static final double CONTROL_LOOKAHEAD_SEC = 0.075;
    private static final double VELOCITY_FILTER_TAU_SEC = 0.035;
    private static final double ACCEL_FILTER_TAU_SEC = 0.060;
    private static final double OMEGA_FILTER_TAU_SEC = 0.025;
    private static final double MAX_LINEAR_ACCEL_IN_PER_SEC2 = 160.0;
    private static final double MAX_ANGULAR_ACCEL_DEG_PER_SEC2 = 900.0;

    // Limelight bearing Kalman filter. A 4-tag measurement gets lower measurement noise.
    private static final double BEARING_PROCESS_NOISE_PER_SEC = 0.45;
    private static final double BEARING_MEASUREMENT_NOISE_FULL = 0.35;
    private static final double BEARING_MEASUREMENT_NOISE_PARTIAL = 1.25;
    private static final double BEARING_MEASUREMENT_NOISE_COORD = 0.12;

    // ---------------------------------------------------------------------
    // LIMELIGHT CLUSTER
    // ---------------------------------------------------------------------
    private static final int LIMELIGHT_PIPELINE = 0;
    private static final int[] CLUSTER_IDS = {42, 43, 44, 45};
    private static final boolean CAMERA_ON_TURRET = true;
    private static final boolean AUTO_REVERSE = false;
    private static final double CAMERA_YAW_OFFSET_DEG = 0.0;
    private static final double AIM_OFFSET_DEG = 0.0;
    private static final double MAX_VISION_AGE_MS = 145.0;
    private static final double MIN_CLUSTER_PERCENT = 25.0;
    private static final double OUTLIER_REJECT_DEG = 2.5;
    private static final double OFFSET_LEARN_ALPHA = 0.25;
    private static final boolean ENABLE_ORIENTATION_CHECK = false;
    private static final double MAX_ABS_ROLL_DEG = 90.0;

    // ---------------------------------------------------------------------
    // LIMELIGHT -> PINPOINT LOCALIZATION FUSION
    // ---------------------------------------------------------------------
    private static final boolean ENABLE_LIMELIGHT_POSE_CORRECTION = true;
    private static final double MAX_LOCALIZATION_AGE_MS = 220.0;
    private static final double MAX_LOCALIZATION_AVG_TAG_DISTANCE_M = 5.5;
    private static final int MIN_LOCALIZATION_TAG_COUNT = 2;
    private static final double MAX_LOCALIZATION_POSITION_RESIDUAL_IN = 24.0;
    private static final double MAX_LOCALIZATION_HEADING_RESIDUAL_DEG = 50.0;
    private static final double MULTI_TAG_CORRECTION_ALPHA = 0.18;
    private static final double SINGLE_TAG_CORRECTION_ALPHA = 0.045;
    private static final double MAX_POSITION_CORRECTION_STEP_IN = 0.75;
    private static final double MAX_HEADING_CORRECTION_STEP_DEG = 1.25;
    private static final double METERS_TO_INCHES = 39.3700787402;

    // Location of the TURRET ROTATION AXIS relative to robot center, measured in robot
    // coordinates. X = forward, Y = left. Zero is correct only if the turret turns about
    // the robot's field-tracking origin. This compensates the small position arc caused by
    // the camera rotating around an off-center turret pivot. Do not guess these values.
    private static final double TURRET_PIVOT_FORWARD_IN = 0.0;
    private static final double TURRET_PIVOT_LEFT_IN = 0.0;

    // ---------------------------------------------------------------------
    // STATE
    // ---------------------------------------------------------------------
    private boolean intakeOn = false;
    private boolean previousLeftTrigger = false;
    private boolean previousA = false;
    private boolean previousX = false;
    private boolean lockEnabled = true; // Start by aiming at the field coordinate.
    private boolean wasManual = false;

    private final ProfiledTurretController turretController = new ProfiledTurretController();
    private double holdGoalDeg = 0.0;
    private double lastTurretPower = 0.0;

    // Pinpoint's raw FTC heading is converted into continuous Pedro heading by +270 degrees.
    // X can re-zero the Pinpoint ONLY when the robot is physically aligned to Pedro 270 degrees.
    private double pedroHeadingOffsetDeg = 270.0;

    // Uncorrected Pinpoint field pose. Vision corrections are maintained separately so a
    // single AprilTag update does not get integrated repeatedly into the odometry readings.
    private double odometryX, odometryY, odometryHeading;
    private double robotX, robotY, robotHeading;
    private double fieldCorrectionX = 0.0;
    private double fieldCorrectionY = 0.0;
    private double fieldCorrectionHeadingDeg = 0.0;

    // First valid Limelight field pose establishes the rigid coordinate transform from
    // Limelight's centered FTC field frame into this robot's Pedro (0..144) field frame.
    private boolean llFieldTransformInitialized = false;
    private double llToPedroRotationDeg = 0.0;
    private double llToPedroTranslationX = 0.0;
    private double llToPedroTranslationY = 0.0;
    private double lastLocalizationCaptureSec = Double.NEGATIVE_INFINITY;
    private int localizationTagCount = 0;
    private double localizationAvgDistanceM = Double.NaN;
    private double localizationAgeMs = Double.NaN;
    private double localizationResidualIn = Double.NaN;
    private double localizationHeadingResidualDeg = Double.NaN;
    private String localizationStatus = "WAITING FOR FIELD MAP / TAGS";

    private double robotVx, robotVy, robotOmega;
    private double robotAx, robotAy, robotAlpha;
    private double previousVx, previousVy, previousOmega;
    private boolean motionInitialized = false;

    private final int historySize = 512;
    private final double[] historyTime = new double[historySize];
    private final double[] historyHeading = new double[historySize]; // corrected heading for bearing compensation
    private final double[] historyOdomX = new double[historySize];
    private final double[] historyOdomY = new double[historySize];
    private final double[] historyOdomHeading = new double[historySize];
    private final double[] historyTurretAngle = new double[historySize];
    private int historyNext = 0;
    private int historyCount = 0;

    private final double[] tagOffsetDeg = new double[4];
    private boolean offsetsLearned = false;
    private final boolean[] seenSlot = new boolean[4];
    private final double[] rawTx = new double[4];

    private int tagsVisible = 0;
    private int tagsUsed = 0;
    private double clusterTxDeg = 0.0;
    private double visionAgeMs = Double.NaN;
    private double clusterRoll = Double.NaN;
    private String visionStatus = "WAITING";
    private final AngleKalmanFilter bearingFilter = new AngleKalmanFilter();

    private double filteredTurretVelocity = 0.0;
    private double loopHz = 0.0;
    private long lastTelemetryNanos = 0L;
    private long lastVoltageReadNanos = 0L;
    private double batteryVoltage = 12.0;

    // ---------------------------------------------------------------------
    // OP MODE
    // ---------------------------------------------------------------------
    @Override
    public void runOpMode() {
        mapHardware();
        configureMotors();
        configurePinpoint();
        configureLimelight();

        telemetry.addLine("Limelight + Pinpoint predictive turret controller ready");
        telemetry.addData("Start Pedro pose", "(%.1f, %.1f, %.1f)",
                START_PEDRO_X, START_PEDRO_Y, START_PEDRO_HEADING_DEG);
        telemetry.addData("Aim point Pedro", "(%.2f, %.2f)", FIELD_TARGET_X, FIELD_TARGET_Y);
        telemetry.addLine("Aim tags: 42, 43, 44, 45. A toggles aim; D-pad overrides manually.");
        telemetry.addLine("Pose fusion needs an FTC field map and camera pose set at turret zero.");
        telemetry.addLine("Keep robot still while Pinpoint IMU calibrates.");
        telemetry.update();

        waitForStart();
        if (isStopRequested()) {
            stopAll();
            return;
        }

        // Set the robot's known field pose after start. The robot must physically be at
        // Pedro (96,120), heading 270 degrees, at this exact moment.
        pinpoint.setPosition(new Pose2D(
                DistanceUnit.INCH,
                FIELD_CENTER - START_PEDRO_Y,       // FTC/Pinpoint X = -48 in
                START_PEDRO_X - FIELD_CENTER,       // FTC/Pinpoint Y = +24 in
                AngleUnit.DEGREES,
                START_PEDRO_HEADING_DEG - 270.0     // FTC heading = 0 deg
        ));
        pinpoint.update();

        pedroHeadingOffsetDeg = 270.0;
        updateRobotPoseAndMotion(0.02, false);
        applyFieldCorrectionToPose();

        double startTurretAngle = readTurretAngleDeg();
        double startTurretVelocity = readTurretVelocityDegPerSec();
        filteredTurretVelocity = startTurretVelocity;
        turretController.reset(startTurretAngle, startTurretVelocity);
        holdGoalDeg = startTurretAngle;

        long lastLoopNanos = System.nanoTime();
        lastTelemetryNanos = lastLoopNanos;
        recordHistory(lastLoopNanos * 1e-9, odometryX, odometryY,
                odometryHeading, robotHeading, startTurretAngle);

        while (opModeIsActive()) {
            long nowNanos = System.nanoTime();
            double nowSec = nowNanos * 1e-9;
            double dt = clamp((nowNanos - lastLoopNanos) * 1e-9, 0.003, 0.05);
            lastLoopNanos = nowNanos;
            loopHz = 1.0 / dt;

            // Read localization exactly once each loop.
            pinpoint.update();

            // X is a field-heading calibration key. Only press it when the robot is
            // physically facing Pedro 270 degrees; otherwise it destroys the field reference.
            boolean xPressed = gamepad1.x;
            if (xPressed && !previousX) {
                pinpoint.setHeading(0.0, AngleUnit.DEGREES);
                pedroHeadingOffsetDeg = START_PEDRO_HEADING_DEG;
                robotHeading = pinpoint.getHeading(UnnormalizedAngleUnit.DEGREES)
                        + pedroHeadingOffsetDeg;
                motionInitialized = false;
                bearingFilter.reset();
            }
            previousX = xPressed;

            updateRobotPoseAndMotion(dt, true);

            double turretAngle = readTurretAngleDeg();
            double rawTurretVelocity = readTurretVelocityDegPerSec();
            double turretVelocityAlpha = dt / (0.018 + dt);
            filteredTurretVelocity += turretVelocityAlpha *
                    (rawTurretVelocity - filteredTurretVelocity);

            // Use the previous odometry history to time-align the delayed Limelight pose.
            // Then apply its correction to the live Pinpoint pose and record this loop.
            updateLimelightLocalization(nowSec);
            applyFieldCorrectionToPose();
            recordHistory(nowSec, odometryX, odometryY,
                    odometryHeading, robotHeading, turretAngle);

            // Chassis drive remains robot-centric, matching the existing V1 controls.
            driveRobotCentric();
            updateMechanisms();

            // Limelight target is converted into an absolute Pedro field bearing using
            // the robot heading AND turret angle at image-capture time.
            double visionFieldBearing = updateClusterFieldBearing(nowSec);
            boolean visionValid = !Double.isNaN(visionFieldBearing);

            PredictedAim predicted = predictCoordinateAim();
            double selectedFieldBearing = visionValid
                    ? visionFieldBearing
                    : predicted.fieldBearingDeg;

            if (!bearingFilter.isInitialized()) {
                bearingFilter.reset(selectedFieldBearing);
            } else {
                // Keep the filter state when switching between vision and odometry.
                // Resetting on every intermittent vision dropout would itself create jumps.
                double measurementNoise = visionValid
                        ? (tagsVisible == 4 ? BEARING_MEASUREMENT_NOISE_FULL
                           : BEARING_MEASUREMENT_NOISE_PARTIAL)
                        : BEARING_MEASUREMENT_NOISE_COORD;
                bearingFilter.update(selectedFieldBearing, dt, measurementNoise);
            }

            double filteredFieldBearing = bearingFilter.getAngle();
            double predictedHeading = predicted.futureHeadingDeg;
            double desiredRelativeAngle = nearestEquivalent(
                    filteredFieldBearing - predictedHeading,
                    turretAngle
            );

            double targetRelativeVelocity = visionValid
                    ? -predicted.futureOmegaDegPerSec
                    : predicted.relativeVelocityDegPerSec;
            double targetRelativeAcceleration = visionValid
                    ? -predicted.futureAlphaDegPerSec2
                    : predicted.relativeAccelerationDegPerSec2;

            // If filtering introduces a small amount of bearing lag, the analytical
            // coordinate velocity/acceleration still provide useful motion feedforward.
            if (!visionValid) {
                targetRelativeVelocity = predicted.relativeVelocityDegPerSec;
                targetRelativeAcceleration = predicted.relativeAccelerationDegPerSec2;
            }

            // Button A toggles auto aim. It starts enabled so the turret immediately
            // points at the coordinate, even before a valid Limelight detection exists.
            boolean aPressed = gamepad1.a;
            if (aPressed && !previousA) {
                lockEnabled = !lockEnabled;
                if (lockEnabled) {
                    holdGoalDeg = desiredRelativeAngle;
                } else {
                    holdGoalDeg = turretAngle;
                }
            }
            previousA = aPressed;

            boolean dpadRight = gamepad1.dpad_right;
            boolean dpadLeft = gamepad1.dpad_left;
            boolean manual = dpadRight ^ dpadLeft;

            double requestedGoal;
            double requestedGoalVelocity;
            double requestedGoalAcceleration;
            double maxVelocity;
            double maxAcceleration;
            String turretStatus;

            if (manual) {
                double direction = dpadRight ? RIGHT_DIR : -RIGHT_DIR;
                requestedGoal = turretController.profilePositionDeg + direction * MANUAL_LEAD_DEG;
                requestedGoalVelocity = 0.0;
                requestedGoalAcceleration = 0.0;
                maxVelocity = MANUAL_MAX_DEG_PER_SEC;
                maxAcceleration = MANUAL_ACCEL_DEG_PER_SEC2;
                holdGoalDeg = requestedGoal;
                turretStatus = "MANUAL";
            } else {
                if (wasManual) {
                    holdGoalDeg = turretController.getStoppingPoint(MANUAL_ACCEL_DEG_PER_SEC2);
                }

                maxVelocity = AUTO_MAX_DEG_PER_SEC;
                maxAcceleration = AUTO_ACCEL_DEG_PER_SEC2;

                if (lockEnabled) {
                    holdGoalDeg = desiredRelativeAngle;
                    requestedGoalVelocity = targetRelativeVelocity;
                    requestedGoalAcceleration = targetRelativeAcceleration;
                    turretStatus = visionValid ? "VISION TRACKING" : "COORDINATE FALLBACK";
                } else {
                    requestedGoalVelocity = 0.0;
                    requestedGoalAcceleration = 0.0;
                    turretStatus = "HOLD";
                }
                requestedGoal = holdGoalDeg;
            }
            wasManual = manual;

            if (ENABLE_SOFT_LIMITS) {
                requestedGoal = clamp(requestedGoal, TURRET_MIN_DEG, TURRET_MAX_DEG);
                holdGoalDeg = clamp(holdGoalDeg, TURRET_MIN_DEG, TURRET_MAX_DEG);
            }

            if (nowNanos - lastVoltageReadNanos >= 500_000_000L) {
                batteryVoltage = getBatteryVoltage();
                lastVoltageReadNanos = nowNanos;
            }
            double voltageCompensation = clamp(
                    12.0 / Math.max(9.0, batteryVoltage), 0.85, 1.30);

            double turretPower = turretController.update(
                    dt,
                    turretAngle,
                    filteredTurretVelocity,
                    requestedGoal,
                    requestedGoalVelocity,
                    requestedGoalAcceleration,
                    maxVelocity,
                    maxAcceleration,
                    voltageCompensation
            );

            // Power slew limiting is intentionally much less restrictive than the old
            // controller. The profile and PIDF provide smoothness; this only blocks spikes.
            double maxPowerStep = TURRET_POWER_SLEW_PER_SEC * dt;
            turretPower = lastTurretPower + clamp(
                    turretPower - lastTurretPower,
                    -maxPowerStep,
                    maxPowerStep
            );
            turretPower = clamp(turretPower, -TURRET_MAX_POWER, TURRET_MAX_POWER);
            lastTurretPower = turretPower;
            turret.setPower(turretPower * TURRET_ANGLE_SIGN);

            // Telemetry is throttled so it does not dominate the control loop.
            if (nowNanos - lastTelemetryNanos >= 80_000_000L) {
                lastTelemetryNanos = nowNanos;
                reportTelemetry(turretStatus, visionValid, turretAngle,
                        filteredTurretVelocity, requestedGoal, turretPower,
                        filteredFieldBearing, predicted);
            }
        }

        stopAll();
    }

    // ---------------------------------------------------------------------
    // INITIALIZATION
    // ---------------------------------------------------------------------
    private void mapHardware() {
        frontLeft = hardwareMap.get(DcMotor.class, "front_left");
        frontRight = hardwareMap.get(DcMotor.class, "front_right");
        backLeft = hardwareMap.get(DcMotor.class, "back_left");
        backRight = hardwareMap.get(DcMotor.class, "back_right");
        intake = hardwareMap.get(DcMotor.class, "intake");
        booster = hardwareMap.get(DcMotor.class, "booster");
        flywheel = hardwareMap.get(DcMotorEx.class, "flywheel");
        turret = hardwareMap.get(DcMotorEx.class, "turret");
        pinpoint = hardwareMap.get(GoBildaPinpointDriver.class, "pinpoint");
        limelight = hardwareMap.get(Limelight3A.class, "limelight");
    }

    private void configureMotors() {
        List<LynxModule> hubs = hardwareMap.getAll(LynxModule.class);
        for (LynxModule hub : hubs) {
            hub.setBulkCachingMode(LynxModule.BulkCachingMode.AUTO);
        }

        frontLeft.setDirection(DcMotor.Direction.REVERSE);
        backLeft.setDirection(DcMotor.Direction.REVERSE);
        frontRight.setDirection(DcMotor.Direction.FORWARD);
        backRight.setDirection(DcMotor.Direction.FORWARD);
        intake.setDirection(DcMotor.Direction.REVERSE);
        booster.setDirection(DcMotor.Direction.FORWARD);
        flywheel.setDirection(DcMotor.Direction.FORWARD);
        turret.setDirection(DcMotor.Direction.FORWARD);

        frontLeft.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        frontRight.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        backLeft.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        backRight.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        intake.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        booster.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        flywheel.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        turret.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
        turret.setMode(DcMotor.RunMode.RUN_USING_ENCODER);

        frontLeft.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        frontRight.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        backLeft.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        backRight.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        turret.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);

        flywheel.setPIDFCoefficients(
                DcMotor.RunMode.RUN_USING_ENCODER,
                new PIDFCoefficients(FLYWHEEL_P, FLYWHEEL_I, FLYWHEEL_D, FLYWHEEL_F)
        );
        flywheel.setVelocity(FLYWHEEL_TARGET_TPS);
    }

    private void configurePinpoint() {
        // These match the current PinpointTest in this team's repository. If a physical
        // direction test disagrees, use the measured direction instead of these defaults.
        pinpoint.setEncoderResolution(
                GoBildaPinpointDriver.GoBildaOdometryPods.goBILDA_4_BAR_POD
        );
        pinpoint.setEncoderDirections(
                GoBildaPinpointDriver.EncoderDirection.FORWARD,
                GoBildaPinpointDriver.EncoderDirection.FORWARD
        );
        if (WRITE_PINPOINT_OFFSETS) {
            pinpoint.setOffsets(PINPOINT_X_OFFSET_MM, PINPOINT_Y_OFFSET_MM, DistanceUnit.MM);
        }
        // IMU recalibration requires the robot to remain completely still.
        pinpoint.recalibrateIMU();
        sleep(350);
    }

    private void configureLimelight() {
        limelight.pipelineSwitch(LIMELIGHT_PIPELINE);
        limelight.setPollRateHz(100);
        limelight.start();
    }

    // ---------------------------------------------------------------------
    // DRIVE + MECHANISMS (same controls as the existing LimelightV1TeleOp)
    // ---------------------------------------------------------------------
    private void driveRobotCentric() {
        double y = -gamepad1.right_stick_y;
        double x = gamepad1.right_stick_x;
        double rx = gamepad1.left_stick_x;
        double denominator = Math.max(Math.abs(y) + Math.abs(x) + Math.abs(rx), 1.0);

        frontLeft.setPower((y + x + rx) / denominator);
        backLeft.setPower((y - x + rx) / denominator);
        frontRight.setPower((y - x - rx) / denominator);
        backRight.setPower((y + x - rx) / denominator);
    }

    private void updateMechanisms() {
        boolean leftTriggerPressed = gamepad1.left_trigger > 0.5;
        if (leftTriggerPressed && !previousLeftTrigger) {
            intakeOn = !intakeOn;
        }
        previousLeftTrigger = leftTriggerPressed;

        if (gamepad1.left_bumper) {
            intake.setPower(-1.0);
        } else if (intakeOn) {
            intake.setPower(1.0);
        } else {
            intake.setPower(0.0);
        }

        booster.setPower(gamepad1.right_trigger > 0.5 ? 1.0 : 0.0);
        flywheel.setVelocity(FLYWHEEL_TARGET_TPS);
    }

    // ---------------------------------------------------------------------
    // PINPOINT FIELD POSE + MOTION FILTERS
    // ---------------------------------------------------------------------
    private void updateRobotPoseAndMotion(double dt, boolean updateMotion) {
        double pinX = pinpoint.getPosX(DistanceUnit.INCH);
        double pinY = pinpoint.getPosY(DistanceUnit.INCH);
        double rawPinHeading = pinpoint.getHeading(UnnormalizedAngleUnit.DEGREES);

        odometryX = pinY + FIELD_CENTER;
        odometryY = FIELD_CENTER - pinX;
        odometryHeading = rawPinHeading + pedroHeadingOffsetDeg;
        applyFieldCorrectionToPose();

        if (!updateMotion) {
            robotVx = pinpoint.getVelY(DistanceUnit.INCH);
            robotVy = -pinpoint.getVelX(DistanceUnit.INCH);
            robotOmega = pinpoint.getHeadingVelocity(UnnormalizedAngleUnit.DEGREES);
            previousVx = robotVx;
            previousVy = robotVy;
            previousOmega = robotOmega;
            robotAx = 0.0;
            robotAy = 0.0;
            robotAlpha = 0.0;
            motionInitialized = true;
            return;
        }

        // Pinpoint velocity axes correspond to its X/Y position axes. Transform them
        // with the same mapping used for position so prediction remains in Pedro coordinates.
        double measuredVx = pinpoint.getVelY(DistanceUnit.INCH);
        double measuredVy = -pinpoint.getVelX(DistanceUnit.INCH);
        double measuredOmega = pinpoint.getHeadingVelocity(UnnormalizedAngleUnit.DEGREES);

        if (!motionInitialized) {
            robotVx = measuredVx;
            robotVy = measuredVy;
            robotOmega = measuredOmega;
            previousVx = robotVx;
            previousVy = robotVy;
            previousOmega = robotOmega;
            motionInitialized = true;
            return;
        }

        double velocityAlpha = dt / (VELOCITY_FILTER_TAU_SEC + dt);
        double omegaAlpha = dt / (OMEGA_FILTER_TAU_SEC + dt);

        robotVx += velocityAlpha * (measuredVx - robotVx);
        robotVy += velocityAlpha * (measuredVy - robotVy);
        robotOmega += omegaAlpha * (measuredOmega - robotOmega);

        double rawAx = (robotVx - previousVx) / dt;
        double rawAy = (robotVy - previousVy) / dt;
        double rawAlpha = (robotOmega - previousOmega) / dt;

        double accelAlpha = dt / (ACCEL_FILTER_TAU_SEC + dt);
        robotAx += accelAlpha * (clamp(rawAx, -MAX_LINEAR_ACCEL_IN_PER_SEC2,
                MAX_LINEAR_ACCEL_IN_PER_SEC2) - robotAx);
        robotAy += accelAlpha * (clamp(rawAy, -MAX_LINEAR_ACCEL_IN_PER_SEC2,
                MAX_LINEAR_ACCEL_IN_PER_SEC2) - robotAy);
        robotAlpha += accelAlpha * (clamp(rawAlpha, -MAX_ANGULAR_ACCEL_DEG_PER_SEC2,
                MAX_ANGULAR_ACCEL_DEG_PER_SEC2) - robotAlpha);

        previousVx = robotVx;
        previousVy = robotVy;
        previousOmega = robotOmega;
    }

    private void applyFieldCorrectionToPose() {
        robotX = odometryX + fieldCorrectionX;
        robotY = odometryY + fieldCorrectionY;
        robotHeading = odometryHeading + fieldCorrectionHeadingDeg;
    }

    private PredictedAim predictCoordinateAim() {
        double t = CONTROL_LOOKAHEAD_SEC;
        double futureX = robotX + robotVx * t + 0.5 * robotAx * t * t;
        double futureY = robotY + robotVy * t + 0.5 * robotAy * t * t;
        double futureHeading = robotHeading + robotOmega * t + 0.5 * robotAlpha * t * t;
        double futureVx = robotVx + robotAx * t;
        double futureVy = robotVy + robotAy * t;
        double futureOmega = robotOmega + robotAlpha * t;

        double dx = FIELD_TARGET_X - futureX;
        double dy = FIELD_TARGET_Y - futureY;
        double radiusSquared = Math.max(dx * dx + dy * dy, 1.0);
        double fieldBearingRad = Math.atan2(dy, dx);
        double fieldBearingDeg = Math.toDegrees(fieldBearingRad);

        // Derivatives of atan2(targetY-y, targetX-x) for a stationary field target.
        double fieldBearingRateRad = (dy * futureVx - dx * futureVy) / radiusSquared;
        double radialDot = (-dx * futureVx - dy * futureVy) / radiusSquared;
        double fieldBearingAccelRad =
                (-dx * robotAy + dy * robotAx) / radiusSquared
                        - 2.0 * fieldBearingRateRad * radialDot;

        PredictedAim result = new PredictedAim();
        result.fieldBearingDeg = fieldBearingDeg;
        result.futureHeadingDeg = futureHeading;
        result.futureOmegaDegPerSec = futureOmega;
        result.futureAlphaDegPerSec2 = robotAlpha;
        result.relativeVelocityDegPerSec =
                Math.toDegrees(fieldBearingRateRad) - futureOmega;
        result.relativeAccelerationDegPerSec2 =
                Math.toDegrees(fieldBearingAccelRad) - robotAlpha;
        result.futureX = futureX;
        result.futureY = futureY;
        result.distanceToTarget = Math.sqrt(radiusSquared);
        return result;
    }

    // ---------------------------------------------------------------------
    // LIMELIGHT: CLUSTER TX -> ABSOLUTE FIELD BEARING
    // ---------------------------------------------------------------------
    private double updateClusterFieldBearing(double nowSec) {
        tagsVisible = 0;
        tagsUsed = 0;
        clusterTxDeg = 0.0;
        clusterRoll = Double.NaN;
        visionAgeMs = Double.NaN;
        Arrays.fill(seenSlot, false);

        LLResult result = limelight.getLatestResult();
        if (result == null || !result.isValid()) {
            visionStatus = "NO RESULT";
            return Double.NaN;
        }

        List<LLResultTypes.FiducialResult> fiducials = result.getFiducialResults();
        if (fiducials == null || fiducials.isEmpty()) {
            visionStatus = "NO TAGS";
            return Double.NaN;
        }

        double[] area = new double[4];
        LLResultTypes.FiducialResult largestTag = null;
        double largestArea = -1.0;

        for (LLResultTypes.FiducialResult tag : fiducials) {
            int slot = clusterSlot(tag.getFiducialId());
            if (slot < 0) continue;
            seenSlot[slot] = true;
            rawTx[slot] = tag.getTargetXDegrees();
            area[slot] = Math.max(tag.getTargetArea(), 1e-6);
            if (tag.getTargetArea() > largestArea) {
                largestArea = tag.getTargetArea();
                largestTag = tag;
            }
        }

        for (boolean seen : seenSlot) if (seen) tagsVisible++;
        if (tagsVisible == 0) {
            visionStatus = "NO CLUSTER TAGS";
            return Double.NaN;
        }

        double percentFound = 100.0 * tagsVisible / 4.0;
        if (percentFound < MIN_CLUSTER_PERCENT) {
            visionStatus = "CLUSTER TOO PARTIAL";
            return Double.NaN;
        }

        if (largestTag != null) {
            clusterRoll = getTagRoll(largestTag);
        }
        if (ENABLE_ORIENTATION_CHECK && !Double.isNaN(clusterRoll)
                && Math.abs(clusterRoll) > MAX_ABS_ROLL_DEG) {
            visionStatus = "ORIENTATION REJECTED";
            return Double.NaN;
        }

        // Learn each tag's horizontal displacement from the cluster center only when
        // all four are visible. That avoids learning a false center from a partial cluster.
        if (tagsVisible == 4) {
            double meanTx = 0.0;
            for (double tx : rawTx) meanTx += tx;
            meanTx /= 4.0;
            for (int i = 0; i < 4; i++) {
                double relativeOffset = rawTx[i] - meanTx;
                if (!offsetsLearned) {
                    tagOffsetDeg[i] = relativeOffset;
                } else {
                    tagOffsetDeg[i] += OFFSET_LEARN_ALPHA *
                            (relativeOffset - tagOffsetDeg[i]);
                }
            }
            offsetsLearned = true;
        }

        double[] estimates = new double[4];
        boolean[] use = new boolean[4];
        int count = 0;
        for (int i = 0; i < 4; i++) {
            if (!seenSlot[i]) continue;
            estimates[i] = rawTx[i] - (offsetsLearned ? tagOffsetDeg[i] : 0.0);
            use[i] = true;
            count++;
        }

        if (count >= 3) {
            double[] sorted = new double[count];
            int index = 0;
            for (int i = 0; i < 4; i++) if (use[i]) sorted[index++] = estimates[i];
            Arrays.sort(sorted);
            double median = count % 2 == 1
                    ? sorted[count / 2]
                    : 0.5 * (sorted[count / 2 - 1] + sorted[count / 2]);
            for (int i = 0; i < 4; i++) {
                if (use[i] && Math.abs(estimates[i] - median) > OUTLIER_REJECT_DEG) {
                    use[i] = false;
                }
            }
        }

        double weightedSum = 0.0;
        double weightSum = 0.0;
        for (int i = 0; i < 4; i++) {
            if (!use[i]) continue;
            weightedSum += estimates[i] * area[i];
            weightSum += area[i];
            tagsUsed++;
        }
        if (weightSum <= 0.0 || tagsUsed == 0) {
            visionStatus = "NO USABLE TAGS";
            return Double.NaN;
        }
        clusterTxDeg = weightedSum / weightSum;

        double ageMs = result.getStaleness()
                + result.getCaptureLatency()
                + result.getTargetingLatency();
        ageMs = clamp(ageMs, 0.0, 500.0);
        visionAgeMs = ageMs;
        if (ageMs > MAX_VISION_AGE_MS) {
            visionStatus = "STALE (COORDINATE FALLBACK)";
            return Double.NaN;
        }

        double captureTimeSec = nowSec - ageMs / 1000.0;
        double captureHeading = interpolateHistory(historyHeading, captureTimeSec);
        double captureTurretAngle = interpolateHistory(historyTurretAngle, captureTimeSec);
        if (Double.isNaN(captureHeading) || Double.isNaN(captureTurretAngle)) {
            visionStatus = "NO CAPTURE HISTORY";
            return Double.NaN;
        }

        double aimSign = AUTO_REVERSE ? -1.0 : 1.0;
        double turretBearingAtCapture = CAMERA_ON_TURRET ? captureTurretAngle : 0.0;
        double fieldBearing = captureHeading + turretBearingAtCapture
                + RIGHT_DIR * aimSign * (clusterTxDeg + AIM_OFFSET_DEG)
                + CAMERA_YAW_OFFSET_DEG;

        visionStatus = tagsVisible == 4 ? "FULL CLUSTER" : "PARTIAL CLUSTER";
        return fieldBearing;
    }

    private int clusterSlot(int id) {
        for (int i = 0; i < CLUSTER_IDS.length; i++) {
            if (CLUSTER_IDS[i] == id) return i;
        }
        return -1;
    }

    private double getTagRoll(LLResultTypes.FiducialResult tag) {
        try {
            Pose3D targetPose = tag.getTargetPoseCameraSpace();
            if (targetPose == null) return Double.NaN;
            return targetPose.getOrientation().getRoll(AngleUnit.DEGREES);
        } catch (Exception ignored) {
            return Double.NaN;
        }
    }

    // ---------------------------------------------------------------------
    // CAPTURE-TIME HISTORY
    // ---------------------------------------------------------------------
    private void recordHistory(double timeSec,
                               double odomX, double odomY, double odomHeadingDeg,
                               double correctedHeadingDeg, double turretAngleDeg) {
        historyTime[historyNext] = timeSec;
        historyOdomX[historyNext] = odomX;
        historyOdomY[historyNext] = odomY;
        historyOdomHeading[historyNext] = odomHeadingDeg;
        historyHeading[historyNext] = correctedHeadingDeg;
        historyTurretAngle[historyNext] = turretAngleDeg;
        historyNext = (historyNext + 1) % historySize;
        if (historyCount < historySize) historyCount++;
    }

    private double interpolateHistory(double[] values, double requestedTime) {
        if (historyCount == 0) return Double.NaN;
        int newest = (historyNext - 1 + historySize) % historySize;
        int oldest = (historyNext - historyCount + historySize) % historySize;
        if (requestedTime <= historyTime[oldest]) return values[oldest];
        if (requestedTime >= historyTime[newest]) return values[newest];

        int newer = newest;
        for (int k = 1; k < historyCount; k++) {
            int older = (newest - k + historySize) % historySize;
            if (historyTime[older] <= requestedTime) {
                double span = historyTime[newer] - historyTime[older];
                if (span <= 1e-6) return values[older];
                double fraction = (requestedTime - historyTime[older]) / span;
                return values[older] + fraction * (values[newer] - values[older]);
            }
            newer = older;
        }
        return values[oldest];
    }

    // ---------------------------------------------------------------------
    // LIMELIGHT FIELD-POSE CORRECTION
    // ---------------------------------------------------------------------
    private void updateLimelightLocalization(double nowSec) {
        if (!ENABLE_LIMELIGHT_POSE_CORRECTION) {
            localizationStatus = "DISABLED";
            return;
        }

        LLResult result = limelight.getLatestResult();
        if (result == null || !result.isValid()) {
            localizationStatus = "NO VALID RESULT";
            return;
        }

        localizationTagCount = result.getBotposeTagCount();
        localizationAvgDistanceM = result.getBotposeAvgDist();
        localizationAgeMs = result.getStaleness()
                + result.getCaptureLatency()
                + result.getTargetingLatency();

        if (localizationTagCount < MIN_LOCALIZATION_TAG_COUNT) {
            localizationStatus = "NO MAPPED TAGS / FIELD MAP MISSING";
            return;
        }
        if (!Double.isFinite(localizationAvgDistanceM)
                || localizationAvgDistanceM > MAX_LOCALIZATION_AVG_TAG_DISTANCE_M) {
            localizationStatus = "TAGS TOO FAR FOR POSE UPDATE";
            return;
        }
        if (localizationAgeMs < 0.0 || localizationAgeMs > MAX_LOCALIZATION_AGE_MS) {
            localizationStatus = "STALE POSE";
            return;
        }

        double captureTimeSec = nowSec - localizationAgeMs / 1000.0;
        if (captureTimeSec <= lastLocalizationCaptureSec + 0.001) {
            localizationStatus = llFieldTransformInitialized ? "WAITING FOR NEW FRAME" : "WAITING FOR FIRST POSE";
            return;
        }

        Pose3D llBotPose = result.getBotpose();
        if (llBotPose == null) {
            localizationStatus = "NO BOTPOSE (CHECK FIELD MAP)";
            return;
        }

        // Limelight botpose coordinates are meters in its FTC-centered field frame.
        // A one-time rigid transform aligns that frame with this OpMode's Pedro frame
        // using the known Pinpoint pose at the image's capture time.
        double llXIn = llBotPose.getPosition().x * METERS_TO_INCHES;
        double llYIn = llBotPose.getPosition().y * METERS_TO_INCHES;
        double llYawDeg = llBotPose.getOrientation().getYaw(AngleUnit.DEGREES);

        double captureOdomX = interpolateHistory(historyOdomX, captureTimeSec);
        double captureOdomY = interpolateHistory(historyOdomY, captureTimeSec);
        double captureOdomHeading = interpolateHistory(historyOdomHeading, captureTimeSec);
        double captureTurretAngle = interpolateHistory(historyTurretAngle, captureTimeSec);
        if (!Double.isFinite(captureOdomX) || !Double.isFinite(captureOdomY)
                || !Double.isFinite(captureOdomHeading) || !Double.isFinite(captureTurretAngle)) {
            localizationStatus = "NO CAPTURE-TIME ODOMETRY HISTORY";
            return;
        }

        // The Hardware Manager camera pose must describe the camera at turret zero.
        // The field-space estimate therefore contains the turret's capture-time yaw.
        // Remove it to recover chassis heading. The pivot correction below also accounts
        // for the turret axis being away from the robot's tracking origin.
        double turretAtCapture = CAMERA_ON_TURRET ? captureTurretAngle : 0.0;
        double llChassisHeading = llYawDeg - turretAtCapture;

        if (!llFieldTransformInitialized) {
            llToPedroRotationDeg = wrap180(captureOdomHeading - llChassisHeading);
            double rawMappedHeading = llYawDeg + llToPedroRotationDeg;
            double[] rotated = rotateFieldPoint(llXIn, llYIn, llToPedroRotationDeg);
            double[] pivotCorrection = getTurretPivotCorrection(rawMappedHeading, turretAtCapture);

            llToPedroTranslationX = captureOdomX - rotated[0] - pivotCorrection[0];
            llToPedroTranslationY = captureOdomY - rotated[1] - pivotCorrection[1];
            llFieldTransformInitialized = true;
            localizationStatus = "FIELD FRAME CALIBRATED";
        }

        double rawMappedHeading = llYawDeg + llToPedroRotationDeg;
        double[] rotated = rotateFieldPoint(llXIn, llYIn, llToPedroRotationDeg);
        double[] pivotCorrection = getTurretPivotCorrection(rawMappedHeading, turretAtCapture);

        double visionPedroX = rotated[0] + llToPedroTranslationX + pivotCorrection[0];
        double visionPedroY = rotated[1] + llToPedroTranslationY + pivotCorrection[1];
        double visionPedroHeading = rawMappedHeading - turretAtCapture;

        double residualX = visionPedroX - captureOdomX;
        double residualY = visionPedroY - captureOdomY;
        double positionResidual = Math.hypot(residualX, residualY);
        double headingResidual = wrap180(visionPedroHeading - captureOdomHeading);
        localizationResidualIn = positionResidual;
        localizationHeadingResidualDeg = headingResidual;

        lastLocalizationCaptureSec = captureTimeSec;

        if (positionResidual > MAX_LOCALIZATION_POSITION_RESIDUAL_IN
                || Math.abs(headingResidual) > MAX_LOCALIZATION_HEADING_RESIDUAL_DEG) {
            localizationStatus = "REJECTED: POSE DISAGREES WITH PINPOINT";
            return;
        }

        // Multi-tag estimates receive more trust than a single-tag estimate. Corrections
        // are bounded per update so a questionable frame cannot jerk the turret target.
        double alpha = localizationTagCount >= 2
                ? MULTI_TAG_CORRECTION_ALPHA
                : SINGLE_TAG_CORRECTION_ALPHA;

        fieldCorrectionX += clamp(alpha * (residualX - fieldCorrectionX),
                -MAX_POSITION_CORRECTION_STEP_IN, MAX_POSITION_CORRECTION_STEP_IN);
        fieldCorrectionY += clamp(alpha * (residualY - fieldCorrectionY),
                -MAX_POSITION_CORRECTION_STEP_IN, MAX_POSITION_CORRECTION_STEP_IN);
        fieldCorrectionHeadingDeg += clamp(
                alpha * wrap180(headingResidual - fieldCorrectionHeadingDeg),
                -MAX_HEADING_CORRECTION_STEP_DEG,
                MAX_HEADING_CORRECTION_STEP_DEG
        );

        localizationStatus = localizationTagCount >= 2
                ? "FUSED MULTI-TAG POSE"
                : "FUSED SINGLE-TAG POSE (LOWER WEIGHT)";
    }

    private double[] rotateFieldPoint(double x, double y, double rotationDeg) {
        double radians = Math.toRadians(rotationDeg);
        double c = Math.cos(radians);
        double s = Math.sin(radians);
        return new double[] {c * x - s * y, s * x + c * y};
    }

    /**
     * Correction to add to Limelight's field robot position when the camera rotates about
     * an off-center turret pivot. The camera pose in Hardware Manager must be set at turret
     * zero. If the pivot is at robot center, the default (0,0) correction is zero.
     */
    private double[] getTurretPivotCorrection(double rawMappedHeadingDeg, double turretAngleDeg) {
        if (!CAMERA_ON_TURRET) return new double[] {0.0, 0.0};

        double theta = Math.toRadians(turretAngleDeg);
        double c = Math.cos(theta);
        double s = Math.sin(theta);

        // p - R(-theta)*p in robot-local (forward, left) coordinates.
        double localDx = TURRET_PIVOT_FORWARD_IN
                - (c * TURRET_PIVOT_FORWARD_IN + s * TURRET_PIVOT_LEFT_IN);
        double localDy = TURRET_PIVOT_LEFT_IN
                - (-s * TURRET_PIVOT_FORWARD_IN + c * TURRET_PIVOT_LEFT_IN);

        double heading = Math.toRadians(rawMappedHeadingDeg);
        double ch = Math.cos(heading);
        double sh = Math.sin(heading);

        return new double[] {
                ch * localDx - sh * localDy,
                sh * localDx + ch * localDy
        };
    }

    // ---------------------------------------------------------------------
    // TURRET SENSOR CONVERSION
    // ---------------------------------------------------------------------
    private double readTurretAngleDeg() {
        return turret.getCurrentPosition() / TURRET_TICKS_PER_REV * 360.0
                * TURRET_ANGLE_SIGN + TURRET_ZERO_OFFSET_DEG;
    }

    private double readTurretVelocityDegPerSec() {
        return turret.getVelocity() / TURRET_TICKS_PER_REV * 360.0
                * TURRET_ANGLE_SIGN;
    }

    private double getBatteryVoltage() {
        double lowest = Double.POSITIVE_INFINITY;
        for (com.qualcomm.robotcore.hardware.VoltageSensor sensor : hardwareMap.voltageSensor) {
            double value = sensor.getVoltage();
            if (value > 0.0 && value < lowest) lowest = value;
        }
        return Double.isFinite(lowest) ? lowest : 12.0;
    }

    // ---------------------------------------------------------------------
    // TELEMETRY
    // ---------------------------------------------------------------------
    private void reportTelemetry(String turretStatus, boolean visionValid,
                                 double turretAngle, double turretVelocity,
                                 double goal, double power, double fieldBearing,
                                 PredictedAim predicted) {
        telemetry.addLine("===== AIM =====");
        telemetry.addData("Source", visionValid ? "LIMELIGHT" : "PINPOINT COORDINATE FALLBACK");
        telemetry.addData("Vision status", visionStatus);
        telemetry.addData("Tags visible / used", "%d / %d", tagsVisible, tagsUsed);
        telemetry.addData("Cluster tx", "%.2f deg", clusterTxDeg);
        telemetry.addData("Vision age", "%.1f ms", visionAgeMs);
        telemetry.addData("Filtered world bearing", "%.2f deg", fieldBearing);
        telemetry.addData("Field target distance", "%.2f in", predicted.distanceToTarget);

        telemetry.addLine("===== PINPOINT / PREDICTION =====");
        telemetry.addData("Pedro pose", "X %.2f  Y %.2f  H %.2f", robotX, robotY, wrap360(robotHeading));
        telemetry.addData("Pedro velocity", "X %.1f  Y %.1f  H %.1f deg/s",
                robotVx, robotVy, robotOmega);
        telemetry.addData("Pedro acceleration", "X %.1f  Y %.1f  H %.1f deg/s^2",
                robotAx, robotAy, robotAlpha);
        telemetry.addData("Predicted pose", "X %.2f  Y %.2f  H %.2f",
                predicted.futureX, predicted.futureY, wrap360(predicted.futureHeadingDeg));
        telemetry.addData("Lookahead", "%.0f ms", CONTROL_LOOKAHEAD_SEC * 1000.0);

        telemetry.addLine("===== LIMELIGHT LOCALIZATION CORRECTION =====");
        telemetry.addData("Pose fusion", localizationStatus);
        telemetry.addData("Mapped tags / avg dist", "%d / %.2f m",
                localizationTagCount, localizationAvgDistanceM);
        telemetry.addData("Pose age", "%.1f ms", localizationAgeMs);
        telemetry.addData("Pose residual", "%.2f in / %.2f deg",
                localizationResidualIn, localizationHeadingResidualDeg);
        telemetry.addData("Applied field correction", "X %.2f / Y %.2f / H %.2f",
                fieldCorrectionX, fieldCorrectionY, fieldCorrectionHeadingDeg);
        telemetry.addData("LL->Pedro frame", llFieldTransformInitialized ? "CALIBRATED" : "WAITING");

        telemetry.addLine("===== TURRET PIDF =====");
        telemetry.addData("Status", turretStatus);
        telemetry.addData("Angle / goal", "%.2f / %.2f deg", turretAngle, goal);
        telemetry.addData("Position error", "%.2f deg", goal - turretAngle);
        telemetry.addData("Measured velocity", "%.1f deg/s", turretVelocity);
        telemetry.addData("Profile pos / vel", "%.2f / %.1f",
                turretController.profilePositionDeg, turretController.profileVelocityDegPerSec);
        telemetry.addData("Profile acceleration", "%.1f deg/s^2", turretController.profileAccelerationDegPerSec2);
        telemetry.addData("Motor power", "%.3f", power);
        telemetry.addData("P / I / D / Kv", "%.4f / %.4f / %.5f / %.5f",
                TURRET_KP, TURRET_KI, TURRET_KD, TURRET_KV);
        telemetry.addData("Loop frequency", "%.1f Hz", loopHz);

        telemetry.addLine("===== OTHER MECHANISMS =====");
        telemetry.addData("Intake", intakeOn ? "ON" : "OFF");
        telemetry.addData("Reverse", gamepad1.left_bumper);
        telemetry.addData("Booster", gamepad1.right_trigger > 0.5 ? "ON" : "OFF");
        telemetry.addData("Flywheel target RPM", FLYWHEEL_TARGET_RPM);
        telemetry.addData("Flywheel current RPM", "%.1f",
                flywheel.getVelocity() * 60.0 / FLYWHEEL_TICKS_PER_REV);
        telemetry.addData("Auto aim", lockEnabled ? "ON" : "OFF");
        telemetry.addLine("X heading calibration: ONLY while physically facing Pedro 270 degrees.");
        telemetry.update();
    }

    private void stopAll() {
        if (frontLeft != null) frontLeft.setPower(0);
        if (frontRight != null) frontRight.setPower(0);
        if (backLeft != null) backLeft.setPower(0);
        if (backRight != null) backRight.setPower(0);
        if (intake != null) intake.setPower(0);
        if (booster != null) booster.setPower(0);
        if (flywheel != null) flywheel.setPower(0);
        if (turret != null) turret.setPower(0);
        if (limelight != null) limelight.stop();
    }

    // ---------------------------------------------------------------------
    // NUMERIC HELPERS
    // ---------------------------------------------------------------------
    private static double clamp(double value, double min, double max) {
        return Math.max(min, Math.min(max, value));
    }

    private static double wrap180(double degrees) {
        double result = degrees % 360.0;
        if (result >= 180.0) result -= 360.0;
        if (result < -180.0) result += 360.0;
        return result;
    }

    private static double wrap360(double degrees) {
        double result = degrees % 360.0;
        return result < 0.0 ? result + 360.0 : result;
    }

    private static double nearestEquivalent(double targetDeg, double currentDeg) {
        return currentDeg + wrap180(targetDeg - currentDeg);
    }

    // ---------------------------------------------------------------------
    // PREDICTED AIM DATA
    // ---------------------------------------------------------------------
    private static class PredictedAim {
        double fieldBearingDeg;
        double futureHeadingDeg;
        double futureOmegaDegPerSec;
        double futureAlphaDegPerSec2;
        double relativeVelocityDegPerSec;
        double relativeAccelerationDegPerSec2;
        double futureX;
        double futureY;
        double distanceToTarget;
    }

    // ---------------------------------------------------------------------
    // SCALAR KALMAN FILTER FOR A CIRCULAR ANGLE
    // ---------------------------------------------------------------------
    private static class AngleKalmanFilter {
        private boolean initialized = false;
        private double angleDeg = 0.0;
        private double variance = 1.0;

        boolean isInitialized() {
            return initialized;
        }

        void reset() {
            initialized = false;
            variance = 1.0;
        }

        void reset(double angle) {
            angleDeg = angle;
            variance = 0.35;
            initialized = true;
        }

        void update(double measurementDeg, double dt, double measurementNoise) {
            if (!initialized) {
                reset(measurementDeg);
                return;
            }
            variance += BEARING_PROCESS_NOISE_PER_SEC * dt;
            double gain = variance / (variance + measurementNoise);
            double residual = wrap180(measurementDeg - angleDeg);
            angleDeg += gain * residual;
            variance *= (1.0 - gain);
        }

        double getAngle() {
            return angleDeg;
        }
    }

    // ---------------------------------------------------------------------
    // PROFILED PIDF CONTROLLER
    // ---------------------------------------------------------------------
    private static class ProfiledTurretController {
        double profilePositionDeg = 0.0;
        double profileVelocityDegPerSec = 0.0;
        double profileAccelerationDegPerSec2 = 0.0;
        double integral = 0.0;

        void reset(double positionDeg, double velocityDegPerSec) {
            profilePositionDeg = positionDeg;
            profileVelocityDegPerSec = velocityDegPerSec;
            profileAccelerationDegPerSec2 = 0.0;
            integral = 0.0;
        }

        double getStoppingPoint(double deceleration) {
            double accel = Math.max(1.0, deceleration);
            return profilePositionDeg + profileVelocityDegPerSec
                    * Math.abs(profileVelocityDegPerSec) / (2.0 * accel);
        }

        double update(double dt,
                      double measuredPositionDeg,
                      double measuredVelocityDegPerSec,
                      double goalPositionDeg,
                      double goalVelocityDegPerSec,
                      double goalAccelerationDegPerSec2,
                      double maxVelocityDegPerSec,
                      double maxAccelerationDegPerSec2,
                      double voltageCompensation) {

            dt = clamp(dt, 0.003, 0.05);
            double accelerationLimit = Math.max(100.0, maxAccelerationDegPerSec2);
            double maxVelocity = Math.max(100.0, maxVelocityDegPerSec);

            // Moving-target profile: follow the predicted target rate while adding a
            // braking-distance correction for any position error.
            double positionErrorToGoal = goalPositionDeg - profilePositionDeg;
            double correctionMagnitude = Math.min(
                    maxVelocity,
                    Math.sqrt(Math.max(0.0, 2.0 * accelerationLimit
                            * Math.abs(positionErrorToGoal)))
            );
            double correctionVelocity = Math.signum(positionErrorToGoal) * correctionMagnitude;
            double desiredProfileVelocity = clamp(
                    goalVelocityDegPerSec + correctionVelocity,
                    -maxVelocity,
                    maxVelocity
            );

            double previousProfileVelocity = profileVelocityDegPerSec;
            double maxVelocityStep = accelerationLimit * dt;
            profileVelocityDegPerSec += clamp(
                    desiredProfileVelocity - profileVelocityDegPerSec,
                    -maxVelocityStep,
                    maxVelocityStep
            );
            profileAccelerationDegPerSec2 =
                    (profileVelocityDegPerSec - previousProfileVelocity) / dt;
            profilePositionDeg += profileVelocityDegPerSec * dt;

            // Do not snap to a moving goal. Snapping is allowed only after the target
            // itself is almost stationary and the profile has effectively arrived.
            if (Math.abs(goalPositionDeg - profilePositionDeg) < 0.08
                    && Math.abs(goalVelocityDegPerSec) < 2.0
                    && Math.abs(profileVelocityDegPerSec) < 2.0) {
                profilePositionDeg = goalPositionDeg;
                profileVelocityDegPerSec = 0.0;
                profileAccelerationDegPerSec2 = 0.0;
            }

            // Anti-windup: never let the internal trajectory drift far beyond the real motor.
            double profileErrorFromHardware = profilePositionDeg - measuredPositionDeg;
            if (Math.abs(profileErrorFromHardware) > MAX_PROFILE_LAG_DEG) {
                profilePositionDeg = measuredPositionDeg
                        + Math.signum(profileErrorFromHardware) * MAX_PROFILE_LAG_DEG;
                if (Math.signum(profileVelocityDegPerSec)
                        == Math.signum(profileErrorFromHardware)) {
                    profileVelocityDegPerSec = 0.0;
                }
            }

            double positionError = profilePositionDeg - measuredPositionDeg;
            double velocityError = profileVelocityDegPerSec - measuredVelocityDegPerSec;

            if (Math.abs(positionError) < POSITION_DEADBAND_DEG
                    && Math.abs(measuredVelocityDegPerSec) < VELOCITY_DEADBAND_DEG_PER_SEC
                    && Math.abs(goalVelocityDegPerSec) < 2.0) {
                integral = 0.0;
                return 0.0;
            }

            if (TURRET_KI > 0.0 && Math.abs(positionError) < INTEGRAL_ZONE_DEG) {
                integral += positionError * dt;
                integral = clamp(integral, -INTEGRAL_MAX_ABS, INTEGRAL_MAX_ABS);
            } else {
                integral = 0.0;
            }

            double accelerationFeedforward = 0.85 * profileAccelerationDegPerSec2
                    + 0.15 * clamp(goalAccelerationDegPerSec2,
                    -MAX_ANGULAR_ACCEL_DEG_PER_SEC2,
                    MAX_ANGULAR_ACCEL_DEG_PER_SEC2);

            double output =
                    TURRET_KP * positionError
                            + TURRET_KI * integral
                            + TURRET_KD * velocityError
                            + TURRET_KV * profileVelocityDegPerSec
                            + TURRET_KA * accelerationFeedforward;

            if (TURRET_KS != 0.0 && Math.abs(profileVelocityDegPerSec) > 3.0) {
                output += TURRET_KS * Math.signum(profileVelocityDegPerSec);
            }

            output *= voltageCompensation;
            return clamp(output, -TURRET_MAX_POWER, TURRET_MAX_POWER);
        }
    }
}