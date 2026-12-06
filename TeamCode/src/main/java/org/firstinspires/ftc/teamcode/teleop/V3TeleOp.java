package org.firstinspires.ftc.teamcode.teleop;

import com.qualcomm.hardware.gobilda.GoBildaPinpointDriver;
import com.qualcomm.hardware.limelightvision.LLResult;
import com.qualcomm.hardware.limelightvision.LLResultTypes;
import com.qualcomm.hardware.limelightvision.Limelight3A;
import com.qualcomm.hardware.lynx.LynxModule;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.eventloop.opmode.Disabled;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.PIDFCoefficients;
import com.qualcomm.robotcore.hardware.Servo;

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
 * Aim priority:
 *   1) Fresh cluster detection from the active alliance hive's Limelight tags.
 *      Audience cluster: IDs 38-41.
 *      Scoring cluster: IDs 42-45.
 *   2) Pinpoint-based aim at the selected alliance HIVE coordinate
 *      when vision is unavailable.
 *
 * Hive selection:
 *   Pedro field Y below 70: Audience-side blue hive.
 *   Pedro field Y at or above 70: Scoring-side blue hive.
 *
 * Limelight MegaTag1 botpose measurements correct Pinpoint drift.
 * Limelight and Pinpoint each use their own fixed field-coordinate conversion.
 *
 * Pedro field coordinates:
 *   Bottom-left = (0, 0)
 *   Center       = (70.75, 70.75)
 *   Top-right    = (141.5, 141.5)
 *
 * Blue audience/scoring targets = (83.5, 57.65, 49.76) / (83.5, 83.85, 49.76)
 * Red audience/scoring targets  = (58.0, 57.65, 49.76) / (58.0, 83.85, 49.76)
 * Red starting heading 1.57 is interpreted as radians and converted to degrees.
 */
@TeleOp(name = "V3 TeleOp", group = "Competition")
public class V3TeleOp extends LinearOpMode {

    // ---------------------------------------------------------------------
    // HARDWARE
    // ---------------------------------------------------------------------
    private DcMotor frontLeft, frontRight, backLeft, backRight;
    private DcMotor intake, booster;
    private DcMotorEx flywheel, turret;
    private GoBildaPinpointDriver pinpoint;
    private Limelight3A limelight;

    // ---------------------------------------------------------------------
    // FIELD GEOMETRY (PEDRO COORDINATES, INCHES)
    // ---------------------------------------------------------------------
    private static final double FIELD_SIZE = 141.5;
    private static final double FIELD_CENTER = FIELD_SIZE / 2.0;

    private static final double START_PEDRO_X = 127.75;
    private static final double START_PEDRO_Y = 28.75;
    private static final double START_PEDRO_HEADING_DEG = 270.0;

    // Blue scoring HIVE target.
    // Z is retained for reference; 2D aiming uses X and Y only.
    private static final double FIELD_TARGET_X = 83.5;
    private static final double FIELD_TARGET_Y = 83.85;
    private static final double FIELD_TARGET_Z = 49.76;

    // Blue audience HIVE target.
    private static final double AUDIENCE_TARGET_X = 83.5;
    private static final double AUDIENCE_TARGET_Y = 57.65;
    private static final double AUDIENCE_TARGET_Z = 49.76;

    private static final double RED_FIELD_TARGET_X=58.0, RED_FIELD_TARGET_Y=83.85, RED_FIELD_TARGET_Z=49.76;
    private static final double RED_AUDIENCE_TARGET_X=58.0, RED_AUDIENCE_TARGET_Y=57.65, RED_AUDIENCE_TARGET_Z=49.76;
    private static final double RED_START_PEDRO_X=7.00, RED_START_PEDRO_Y=115.91;
    private static final double RED_START_PEDRO_HEADING_DEG=Math.toDegrees(1.57);
    private static final double HIVE_SELECTION_Y_BOUNDARY=70.0;

    // ---------------------------------------------------------------------
    // PINPOINT CONFIGURATION
    // Exact values from pedro/Constants.java in MasterMinds_Central.
    // ---------------------------------------------------------------------
    private static final double PINPOINT_X_OFFSET_IN = 6.1023622;
    private static final double PINPOINT_Y_OFFSET_IN = -5.59055118;

    // Pinpoint coordinates are rotated relative to Pedro's field axes:
    // PedroX = PinpointY + FIELD_CENTER
    // PedroY = FIELD_CENTER - PinpointX
    //
    // Pedro heading = Pinpoint heading + 270 degrees.
    //
    // Blue start Pedro (127.75,28.75,270) maps to Pinpoint (42.00,57.00,0).
    private static final double PINPOINT_HEADING_OFFSET_DEG = 270.0;

    // ---------------------------------------------------------------------
    // LIMELIGHT FIELD COORDINATE TRANSFORM
    // ---------------------------------------------------------------------
    // Limelight's centered field frame is rotated 90 degrees relative to Pedro.
    //
    // PedroX = FIELD_CENTER + LimelightY
    // PedroY = FIELD_CENTER - LimelightX
    //
    // Limelight coordinates are converted from meters to inches first.
    private static final double LL_TO_PEDRO_ROTATION_DEG = -90.0;
    private static final double LL_TO_PEDRO_TRANSLATION_X = FIELD_CENTER;
    private static final double LL_TO_PEDRO_TRANSLATION_Y = FIELD_CENTER;

    private static final double METERS_TO_INCHES = 39.3700787402;

    // ---------------------------------------------------------------------
    // FLYWHEEL
    // ---------------------------------------------------------------------
    private static final double FLYWHEEL_TICKS_PER_REV = 28.0;
    private static final double FLYWHEEL_TARGET_RPM = 2760.0;
    private static final double FLYWHEEL_TARGET_TPS =
            FLYWHEEL_TARGET_RPM * FLYWHEEL_TICKS_PER_REV / 60.0;
    private static final double FLYWHEEL_P = 170.0;
    private static final double FLYWHEEL_I = 0.0;
    private static final double FLYWHEEL_D = 0.0;
    private static final double FLYWHEEL_F = 12.7;

    // ---------------------------------------------------------------------
    // TURRET GEOMETRY
    // ---------------------------------------------------------------------
    private static final double MOTOR_TICKS_PER_REV = 384.5;
    private static final double TURRET_GEAR_RATIO = 2.75;
    private static final double TURRET_TICKS_PER_REV =
            MOTOR_TICKS_PER_REV * TURRET_GEAR_RATIO;
    private static final double TURRET_ANGLE_SIGN = 1.0;
    private static final double RIGHT_DIR = -TURRET_ANGLE_SIGN;

    private static final double TURRET_ZERO_OFFSET_DEG = 0.0;

    // ---------------------------------------------------------------------
    // TURRET CONTROL TUNING
    // ---------------------------------------------------------------------
    private static final double AUTO_MAX_DEG_PER_SEC = 450.0;
    private static final double AUTO_ACCEL_DEG_PER_SEC2 = 1400.0;

    private static final double MANUAL_MAX_DEG_PER_SEC = 240.0;
    private static final double MANUAL_ACCEL_DEG_PER_SEC2 = 1100.0;
    private static final double MANUAL_LEAD_DEG = 90.0;

    private static final double TURRET_KP = 0.011;
    private static final double TURRET_KI = 0.0;
    private static final double TURRET_KD = 0.00055;
    private static final double TURRET_KV = 0.0010;
    private static final double TURRET_KA = 0.0;
    private static final double TURRET_KS = 0.0;

    private static final double INTEGRAL_ZONE_DEG = 8.0;
    private static final double INTEGRAL_MAX_ABS = 2.0;
    private static final double POSITION_DEADBAND_DEG = 0.40;
    private static final double VELOCITY_DEADBAND_DEG_PER_SEC = 3.0;
    private static final double MAX_PROFILE_LAG_DEG = 45.0;
    private static final double TURRET_MAX_POWER = 0.92;
    private static final double TURRET_POWER_SLEW_PER_SEC = 12.0;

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

    private static final double BEARING_PROCESS_NOISE_PER_SEC = 0.45;
    private static final double BEARING_MEASUREMENT_NOISE_FULL = 0.08;
    private static final double BEARING_MEASUREMENT_NOISE_PARTIAL = 0.22;
    private static final double BEARING_MEASUREMENT_NOISE_COORD = 2.50;
    private static final double ROTATION_COMPENSATION_SCALE = 0.60;

    // ---------------------------------------------------------------------
    // LIMELIGHT CLUSTERS
    // ---------------------------------------------------------------------
    private static final int LIMELIGHT_PIPELINE = 9;

    // Blue audience-side tags.
    private static final int[] AUDIENCE_CLUSTER_IDS = {
            38, 39, 40, 41
    };

    private static final int[] SCORING_CLUSTER_IDS={42,43,44,45};
    private static final int[] RED_AUDIENCE_CLUSTER_IDS={30,31,32,33};
    private static final int[] RED_SCORING_CLUSTER_IDS={34,35,36,37};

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
    private static final int MIN_LOCALIZATION_TAG_COUNT = 1;
    private static final double MAX_LOCALIZATION_POSITION_RESIDUAL_IN = 24.0;
    private static final double MAX_LOCALIZATION_HEADING_RESIDUAL_DEG = 50.0;
    private static final double MULTI_TAG_CORRECTION_ALPHA = 0.38;
    private static final double SINGLE_TAG_CORRECTION_ALPHA = 0.12;
    private static final double MAX_POSITION_CORRECTION_STEP_IN = 2.0;
    private static final double MAX_HEADING_CORRECTION_STEP_DEG = 2.5;

    // Turret rotation axis relative to robot center.
    // X = forward, Y = left.
    // Measure these values if the turret pivot is not at robot center.
    private static final double TURRET_PIVOT_FORWARD_IN = 0.0;
    private static final double TURRET_PIVOT_LEFT_IN = 0.0;

    // ---------------------------------------------------------------------
    // STATE
    // ---------------------------------------------------------------------
    private boolean intakeOn=false, previousLeftTrigger=false, previousA=false, previousX=false;
    private boolean lockEnabled=false, wasManual=false;
    private enum Alliance { NONE, BLUE, RED }
    private Alliance candidateAlliance=Alliance.NONE, selectedAlliance=Alliance.NONE;
    private int consecutiveAlliancePresses=0;
    private boolean allianceLocked=false, alliancePoseInitialized=false;
    private boolean previousAllianceX=false, previousAllianceB=false, previousY=false;
    private boolean gamepad1IntakeOn=false, gamepad2IntakeOn=false;
    private boolean previousGamepad1LeftTrigger=false, previousGamepad2LeftTrigger=false;
    private Servo flower;
    private static final double FLOWER_UP_POSITION=0.6, FLOWER_DOWN_POSITION=0.2;
    private double flowerPosition=FLOWER_UP_POSITION;
    private boolean previousRightBumper=false;
    private static final double TURRET_POWER=0.35, TURRET_HOLD_POWER=0.5, TURRET_DEADZONE=0.05;
    private static final double BOOSTER_FORWARD_POWER=1.0, BOOSTER_IDLE_REVERSE_POWER=-0.1;
    private double flywheelCurrentRPM, flywheelCurrentTPS, flywheelErrorTPS, turretInput, turretManualPower;
    private String allianceSelectionStatus="WAITING FOR ALLIANCE";

    private final ProfiledTurretController turretController =
            new ProfiledTurretController();

    private double holdGoalDeg = 0.0;
    private double lastTurretPower = 0.0;

    private double pedroHeadingOffsetDeg = PINPOINT_HEADING_OFFSET_DEG;

    private double odometryX, odometryY, odometryHeading;
    private double robotX, robotY, robotHeading;

    private double fieldCorrectionX = 0.0;
    private double fieldCorrectionY = 0.0;
    private double fieldCorrectionHeadingDeg = 0.0;

    // Fixed Limelight-to-Pedro transform.
    // This is NOT calibrated against Pinpoint at startup.
    private final boolean llFieldTransformInitialized = true;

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
    private final double[] historyHeading = new double[historySize];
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
    // ---------------------------------------------------------------------
    // ALLIANCE-AWARE HIVE TARGETS AND SELECTION
    // ---------------------------------------------------------------------

    /**
     * The same field-Y boundary is used on both alliances. The current robot
     * position is always expressed in Pedro field coordinates.
     */
    private boolean isAudienceSide() {
        return robotY < HIVE_SELECTION_Y_BOUNDARY;
    }

    private double getSelectedTargetX() {
        if (selectedAlliance == Alliance.RED) {
            return isAudienceSide()
                    ? RED_AUDIENCE_TARGET_X
                    : RED_FIELD_TARGET_X;
        }

        return isAudienceSide()
                ? AUDIENCE_TARGET_X
                : FIELD_TARGET_X;
    }

    private double getSelectedTargetY() {
        if (selectedAlliance == Alliance.RED) {
            return isAudienceSide()
                    ? RED_AUDIENCE_TARGET_Y
                    : RED_FIELD_TARGET_Y;
        }

        return isAudienceSide()
                ? AUDIENCE_TARGET_Y
                : FIELD_TARGET_Y;
    }

    private double getSelectedTargetZ() {
        if (selectedAlliance == Alliance.RED) {
            return isAudienceSide()
                    ? RED_AUDIENCE_TARGET_Z
                    : RED_FIELD_TARGET_Z;
        }

        return isAudienceSide()
                ? AUDIENCE_TARGET_Z
                : FIELD_TARGET_Z;
    }

    private String getSelectedHiveName() {
        String allianceName = selectedAlliance == Alliance.RED
                ? "RED "
                : "BLUE ";

        String hiveName = isAudienceSide()
                ? "AUDIENCE HIVE"
                : "SCORING HIVE";

        return allianceName + hiveName;
    }

    /**
     * Returns the four AprilTags belonging to the currently selected hive.
     * The ordering matches the four-element tag-offset calibration arrays.
     */
    private int[] getSelectedClusterIds() {
        if (selectedAlliance == Alliance.RED) {
            return isAudienceSide()
                    ? RED_AUDIENCE_CLUSTER_IDS
                    : RED_SCORING_CLUSTER_IDS;
        }

        return isAudienceSide()
                ? AUDIENCE_CLUSTER_IDS
                : SCORING_CLUSTER_IDS;
    }

    private String getSelectedClusterName() {
        if (selectedAlliance == Alliance.RED) {
            return isAudienceSide()
                    ? "30-33 AUDIENCE"
                    : "34-37 SCORING";
        }

        return isAudienceSide()
                ? "38-41 AUDIENCE"
                : "42-45 SCORING";
    }

    private double getAllianceStartX() {
        return selectedAlliance == Alliance.RED
                ? RED_START_PEDRO_X
                : START_PEDRO_X;
    }

    private double getAllianceStartY() {
        return selectedAlliance == Alliance.RED
                ? RED_START_PEDRO_Y
                : START_PEDRO_Y;
    }

    private double getAllianceStartHeadingDeg() {
        return selectedAlliance == Alliance.RED
                ? RED_START_PEDRO_HEADING_DEG
                : START_PEDRO_HEADING_DEG;
    }

    /**
     * Initializes Pinpoint only after the driver confirms the alliance.
     *
     * Pedro -> Pinpoint:
     *   Pinpoint X = field center - Pedro Y
     *   Pinpoint Y = Pedro X - field center
     *   Pinpoint heading = Pedro heading - 270 degrees
     */
    private void initializeAlliancePose() {
        double startX = getAllianceStartX();
        double startY = getAllianceStartY();
        double startHeading = getAllianceStartHeadingDeg();

        pinpoint.setPosition(
                new Pose2D(
                        DistanceUnit.INCH,
                        FIELD_CENTER - startY,
                        startX - FIELD_CENTER,
                        AngleUnit.DEGREES,
                        startHeading - PINPOINT_HEADING_OFFSET_DEG
                )
        );

        pinpoint.update();

        // Switch from V2's stationary encoder hold to the advanced closed-loop
        // controller after the confirmed field pose has been initialized.
        turret.setMode(DcMotor.RunMode.RUN_USING_ENCODER);

        pedroHeadingOffsetDeg = PINPOINT_HEADING_OFFSET_DEG;

        // A new field pose must not inherit corrections or history from
        // before the alliance was confirmed.
        fieldCorrectionX = 0.0;
        fieldCorrectionY = 0.0;
        fieldCorrectionHeadingDeg = 0.0;

        lastLocalizationCaptureSec = Double.NEGATIVE_INFINITY;
        historyNext = 0;
        historyCount = 0;
        motionInitialized = false;
        bearingFilter.reset();

        updateRobotPoseAndMotion(0.02, false);
        applyFieldCorrectionToPose();

        double startingTurretAngle = readTurretAngleDeg();
        double startingTurretVelocity = readTurretVelocityDegPerSec();

        filteredTurretVelocity = startingTurretVelocity;
        turretController.reset(
                startingTurretAngle,
                startingTurretVelocity
        );

        holdGoalDeg = startingTurretAngle;
        alliancePoseInitialized = true;
        allianceSelectionStatus = selectedAlliance.name()
                + " POSE INITIALIZED";
    }

    /**
     * V2 alliance selection: the same alliance button must be pressed twice.
     * Pressing X and B together cancels the current selection attempt.
     */
    private void updateAllianceSelection() {
        boolean bluePressed = gamepad2.x && !previousAllianceX;
        boolean redPressed = gamepad2.b && !previousAllianceB;

        previousAllianceX = gamepad2.x;
        previousAllianceB = gamepad2.b;

        if (allianceLocked) {
            return;
        }

        if (bluePressed && redPressed) {
            candidateAlliance = Alliance.NONE;
            consecutiveAlliancePresses = 0;
            allianceSelectionStatus = "SIMULTANEOUS INPUT IGNORED";
            return;
        }

        if (!bluePressed && !redPressed) {
            return;
        }

        Alliance pressedAlliance = bluePressed
                ? Alliance.BLUE
                : Alliance.RED;

        if (pressedAlliance == candidateAlliance) {
            consecutiveAlliancePresses++;
        } else {
            candidateAlliance = pressedAlliance;
            consecutiveAlliancePresses = 1;
        }

        if (consecutiveAlliancePresses >= 2) {
            selectedAlliance = pressedAlliance;
            allianceLocked = true;
            lockEnabled = false;

            allianceSelectionStatus = selectedAlliance.name()
                    + " SELECTED";
        } else {
            allianceSelectionStatus = pressedAlliance.name()
                    + " SELECTED ONCE; PRESS AGAIN TO CONFIRM";
        }
    }

    // ---------------------------------------------------------------------
    // V2 FIELD-CENTRIC DRIVETRAIN
    // ---------------------------------------------------------------------

    private void stopDrive() {
        frontLeft.setPower(0.0);
        frontRight.setPower(0.0);
        backLeft.setPower(0.0);
        backRight.setPower(0.0);
    }

    private void driveFieldCentric() {
        // Preserve V2TeleOp's field-centric reference: raw Pinpoint heading.
        // The Pedro heading offset is used separately by predictive auto aim.
        double pinpointHeading = pinpoint.getHeading(AngleUnit.DEGREES);
        double headingRadians = Math.toRadians(pinpointHeading);

        double y = -gamepad1.right_stick_y;
        double x = gamepad1.right_stick_x;
        double rx = gamepad1.left_stick_x;

        double rotX = x * Math.cos(headingRadians)
                + y * Math.sin(headingRadians);

        double rotY = -x * Math.sin(headingRadians)
                + y * Math.cos(headingRadians);

        double denominator = Math.max(
                Math.abs(rotY)
                        + Math.abs(rotX)
                        + Math.abs(rx),
                1.0
        );

        double frontLeftPower =
                (rotY + rotX + rx) / denominator;

        double backLeftPower =
                (rotY - rotX + rx) / denominator;

        double frontRightPower =
                (rotY - rotX - rx) / denominator;

        double backRightPower =
                (rotY + rotX - rx) / denominator;

        frontLeft.setPower(frontLeftPower);
        backLeft.setPower(backLeftPower);
        frontRight.setPower(frontRightPower);
        backRight.setPower(backRightPower);
    }

    // ---------------------------------------------------------------------
    // V2 MECHANISMS
    // ---------------------------------------------------------------------

    private void updateV2Mechanisms() {
        // Intake toggles independently on either gamepad's left trigger.
        boolean gamepad1LeftTrigger = gamepad1.left_trigger > 0.5;

        if (gamepad1LeftTrigger && !previousGamepad1LeftTrigger) {
            gamepad1IntakeOn = !gamepad1IntakeOn;
        }

        previousGamepad1LeftTrigger = gamepad1LeftTrigger;

        boolean gamepad2LeftTrigger = gamepad2.left_trigger > 0.5;

        if (gamepad2LeftTrigger && !previousGamepad2LeftTrigger) {
            gamepad2IntakeOn = !gamepad2IntakeOn;
        }

        previousGamepad2LeftTrigger = gamepad2LeftTrigger;

        intakeOn = gamepad1IntakeOn || gamepad2IntakeOn;

        // Either left bumper reverses the intake and takes priority over ON.
        boolean intakeReverse = gamepad1.left_bumper
                || gamepad2.left_bumper;

        if (intakeReverse) {
            intake.setPower(-1.0);
        } else if (intakeOn) {
            intake.setPower(1.0);
        } else {
            intake.setPower(0.0);
        }

        // Either right trigger runs the booster. Otherwise retain V2's
        // small reverse idle power.
        boolean boosterOn = gamepad1.right_trigger > 0.5
                || gamepad2.right_trigger > 0.5;

        double boosterPower = boosterOn
                ? BOOSTER_FORWARD_POWER
                : BOOSTER_IDLE_REVERSE_POWER;

        booster.setPower(boosterPower);

        // V2's SDK velocity controller and tuned PIDF values.
        flywheel.setVelocity(FLYWHEEL_TARGET_TPS);

        flywheelCurrentTPS = flywheel.getVelocity();
        flywheelCurrentRPM = flywheelCurrentTPS
                * 60.0 / FLYWHEEL_TICKS_PER_REV;

        flywheelErrorTPS = FLYWHEEL_TARGET_TPS
                - flywheelCurrentTPS;

        // Either right bumper toggles the flower servo.
        boolean rightBumperPressed = gamepad1.right_bumper
                || gamepad2.right_bumper;

        if (rightBumperPressed && !previousRightBumper) {
            if (flowerPosition == FLOWER_UP_POSITION) {
                flowerPosition = FLOWER_DOWN_POSITION;
            } else {
                flowerPosition = FLOWER_UP_POSITION;
            }

            flower.setPosition(flowerPosition);
        }

        previousRightBumper = rightBumperPressed;
    }

    // ---------------------------------------------------------------------
    // V2 TELEMETRY: DRIVE, MECHANISMS, TURRET ENCODERS, FLOWER, ALLIANCE
    // ---------------------------------------------------------------------

    private void reportV2Telemetry(
            double heading,
            double rotX,
            double rotY,
            double turretAngle,
            double turretVelocity,
            double goal,
            double power,
            String status
    ) {
        int turretTicks = turret.getCurrentPosition();

        double motorRotations = turretTicks / MOTOR_TICKS_PER_REV;

        double turretRotations = turretTicks
                / TURRET_TICKS_PER_REV
                * TURRET_ANGLE_SIGN;

        double turretDegrees = turretRotations * 360.0;

        double turretHeading = ((turretDegrees % 360.0) + 360.0)
                % 360.0;

        double motorRPM = turret.getVelocity()
                * 60.0 / MOTOR_TICKS_PER_REV;

        double turretRPM = motorRPM
                / TURRET_GEAR_RATIO
                * TURRET_ANGLE_SIGN;

        double turretDegreesPerSecond = turretRPM * 6.0;

        telemetry.addLine("===== V2 FIELD-CENTRIC DRIVE =====");
        telemetry.addData("Drive Mode", "FIELD CENTRIC");
        telemetry.addData("Pedro Field Heading", "%.2f degrees", heading);
        telemetry.addData("Field X", "%.2f", rotX);
        telemetry.addData("Field Y", "%.2f", rotY);

        telemetry.addLine("===== V2 MECHANISMS =====");
        telemetry.addData("Gamepad 1 Intake",
                gamepad1IntakeOn ? "ON" : "OFF");
        telemetry.addData("Gamepad 2 Intake",
                gamepad2IntakeOn ? "ON" : "OFF");
        telemetry.addData("Intake", intakeOn ? "ON" : "OFF");
        telemetry.addData("Intake Reverse",
                gamepad1.left_bumper || gamepad2.left_bumper);

        telemetry.addData("Booster",
                gamepad1.right_trigger > 0.5
                        || gamepad2.right_trigger > 0.5
                        ? "FORWARD"
                        : "IDLE REVERSE");
        telemetry.addData("Booster Power", "%.2f", booster.getPower());

        telemetry.addLine("===== V2 FLYWHEEL PIDF =====");
        telemetry.addData("Controller", "SDK RUN_USING_ENCODER");
        telemetry.addData("Target RPM", "%.1f", FLYWHEEL_TARGET_RPM);
        telemetry.addData("Current RPM", "%.1f", flywheelCurrentRPM);
        telemetry.addData("Target TPS", "%.2f", FLYWHEEL_TARGET_TPS);
        telemetry.addData("Current TPS", "%.2f", flywheelCurrentTPS);
        telemetry.addData("Error TPS", "%.2f", flywheelErrorTPS);
        telemetry.addData(
                "P / I / D / F",
                "%.2f / %.2f / %.2f / %.2f",
                FLYWHEEL_P,
                FLYWHEEL_I,
                FLYWHEEL_D,
                FLYWHEEL_F
        );

        telemetry.addLine("===== V2 TURRET =====");
        telemetry.addData("Turret Status", status);
        telemetry.addData("Auto Aim Enabled", lockEnabled);
        telemetry.addData("Turret Input", "%.2f", turretInput);
        telemetry.addData("Turret Manual Power", "%.3f", turretManualPower);
        telemetry.addData("Turret Hold Goal", "%.2f", goal);
        telemetry.addData(
                "Turret Angle / Velocity",
                "%.2f / %.2f",
                turretAngle,
                turretVelocity
        );
        telemetry.addData("Encoder Ticks", turretTicks);
        telemetry.addData("Motor Rotations", "%.3f", motorRotations);
        telemetry.addData("Turret Rotations", "%.3f", turretRotations);
        telemetry.addData("Total Turret Degrees", "%.2f", turretDegrees);
        telemetry.addData("Turret Heading", "%.2f", turretHeading);
        telemetry.addData("Motor RPM", "%.2f", motorRPM);
        telemetry.addData("Turret RPM", "%.2f", turretRPM);
        telemetry.addData(
                "Turret Degrees/Second",
                "%.2f",
                turretDegreesPerSecond
        );
        telemetry.addData(
                "Ticks/Revolution",
                "%.2f",
                TURRET_TICKS_PER_REV
        );

        telemetry.addLine("===== V2 FLOWER SERVO =====");
        telemetry.addData(
                "Flower State",
                flowerPosition == FLOWER_UP_POSITION ? "UP" : "DOWN"
        );
        telemetry.addData("Flower Position", "%.2f", flowerPosition);
        telemetry.addData("Flower Control", "Gamepad 1/2 RB: Toggle");

        telemetry.addLine("===== V2 ALLIANCE SELECTION =====");
        telemetry.addData(
                "Alliance",
                allianceLocked ? selectedAlliance.name() : "NOT LOCKED"
        );
        telemetry.addData("Alliance Status", allianceSelectionStatus);
        telemetry.addData(
                "Alliance Controls",
                "Gamepad 2 X twice = BLUE; B twice = RED"
        );

        telemetry.update();
    }

    // ---------------------------------------------------------------------
    // OP MODE
    // ---------------------------------------------------------------------

    @Override
    public void runOpMode() {
        mapHardware();
        configureMotors();
        configurePinpoint();
        configureLimelight();

        flower.setPosition(flowerPosition);

        telemetry.addLine("V3TeleOp initialized");
        telemetry.addLine("After START: Gamepad 2 X twice = BLUE; B twice = RED");
        telemetry.addLine("Drivetrain locked until alliance is confirmed.");
        telemetry.addLine("Gamepad 2 Y toggles predictive auto aim.");
        telemetry.addLine("Gamepad 2 Left Stick X manually controls turret when auto aim is OFF.");
        telemetry.addLine("Gamepad 1 X resets heading while facing the selected alliance start heading.");

        telemetry.addData(
                "Blue start Pedro pose",
                "(%.2f, %.2f, %.2f deg)",
                START_PEDRO_X,
                START_PEDRO_Y,
                START_PEDRO_HEADING_DEG
        );

        telemetry.addData(
                "Red start Pedro pose",
                "(%.2f, %.2f, %.2f deg)",
                RED_START_PEDRO_X,
                RED_START_PEDRO_Y,
                RED_START_PEDRO_HEADING_DEG
        );

        telemetry.addData(
                "Blue scoring / audience targets",
                "(%.2f, %.2f, %.2f) / (%.2f, %.2f, %.2f)",
                FIELD_TARGET_X,
                FIELD_TARGET_Y,
                FIELD_TARGET_Z,
                AUDIENCE_TARGET_X,
                AUDIENCE_TARGET_Y,
                AUDIENCE_TARGET_Z
        );

        telemetry.addData(
                "Red scoring / audience targets",
                "(%.2f, %.2f, %.2f) / (%.2f, %.2f, %.2f)",
                RED_FIELD_TARGET_X,
                RED_FIELD_TARGET_Y,
                RED_FIELD_TARGET_Z,
                RED_AUDIENCE_TARGET_X,
                RED_AUDIENCE_TARGET_Y,
                RED_AUDIENCE_TARGET_Z
        );

        telemetry.addData("Hive Y boundary", HIVE_SELECTION_Y_BOUNDARY);
        telemetry.addData("Limelight pipeline", LIMELIGHT_PIPELINE);
        telemetry.update();

        waitForStart();

        if (isStopRequested()) {
            stopAll();
            return;
        }

        long lastLoopNanos = System.nanoTime();
        lastTelemetryNanos = lastLoopNanos;

        while (opModeIsActive()) {
            long nowNanos = System.nanoTime();
            double nowSec = nowNanos * 1e-9;

            double dt = clamp(
                    (nowNanos - lastLoopNanos) * 1e-9,
                    0.003,
                    0.05
            );

            lastLoopNanos = nowNanos;
            loopHz = 1.0 / dt;

            // Keep Pinpoint updating while the driver confirms the alliance.
            pinpoint.update();
            updateAllianceSelection();

            if (allianceLocked && !alliancePoseInitialized) {
                initializeAlliancePose();

                lastLoopNanos = System.nanoTime();
                nowNanos = lastLoopNanos;
                nowSec = nowNanos * 1e-9;
            }

            updateV2Mechanisms();

            // The drivetrain and turret stay inactive until the field pose
            // is initialized from the confirmed alliance.
            if (!allianceLocked || !alliancePoseInitialized) {
                stopDrive();

                telemetry.addLine("Waiting for alliance confirmation");
                telemetry.addData("Alliance", allianceSelectionStatus);
                telemetry.addData("Drive", "LOCKED");
                telemetry.addData("Flywheel RPM", "%.1f", flywheelCurrentRPM);
                telemetry.addData("Intake", intakeOn ? "ON" : "OFF");
                telemetry.addData(
                        "Flower",
                        flowerPosition == FLOWER_UP_POSITION ? "UP" : "DOWN"
                );
                telemetry.update();
                continue;
            }

            // V2 gamepad 1 X heading reset, retaining the correct Pedro
            // field-heading offset for the selected alliance.
            boolean headingResetPressed = gamepad1.x;

            if (headingResetPressed && !previousX) {
                pinpoint.setHeading(0.0, AngleUnit.DEGREES);

                pedroHeadingOffsetDeg = getAllianceStartHeadingDeg();

                motionInitialized = false;
                bearingFilter.reset();
                fieldCorrectionHeadingDeg = 0.0;
            }

            previousX = headingResetPressed;

            pinpoint.update();

            updateRobotPoseAndMotion(dt, true);
            updateLimelightLocalization(nowSec);
            applyFieldCorrectionToPose();

            double turretAngle = readTurretAngleDeg();
            double rawTurretVelocity = readTurretVelocityDegPerSec();

            double turretVelocityAlpha = dt / (0.018 + dt);

            filteredTurretVelocity += turretVelocityAlpha
                    * (rawTurretVelocity - filteredTurretVelocity);

            recordHistory(
                    nowSec,
                    odometryX,
                    odometryY,
                    odometryHeading,
                    robotHeading,
                    turretAngle
            );

            // V2 field-centric drive uses the Pedro field heading derived
            // from Pinpoint and the alliance-specific heading offset.
            driveFieldCentric();

            // Advanced aim pipeline: fresh AprilTag cluster bearing first,
            // then predictive Pinpoint coordinate aiming as fallback.
            double visionFieldBearing = updateClusterFieldBearing(nowSec);
            boolean visionValid = !Double.isNaN(visionFieldBearing);

            PredictedAim predicted = predictCoordinateAim();

            double selectedFieldBearing = visionValid
                    ? visionFieldBearing
                    : predicted.fieldBearingDeg;

            if (!bearingFilter.isInitialized()) {
                bearingFilter.reset(selectedFieldBearing);
            } else {
                double measurementNoise = visionValid
                        ? (tagsVisible == 4
                            ? BEARING_MEASUREMENT_NOISE_FULL
                            : BEARING_MEASUREMENT_NOISE_PARTIAL)
                        : BEARING_MEASUREMENT_NOISE_COORD;

                bearingFilter.update(
                        selectedFieldBearing,
                        dt,
                        measurementNoise
                );
            }

            double filteredFieldBearing = bearingFilter.getAngle();

            double desiredRelativeAngle = nearestEquivalent(
                    filteredFieldBearing - predicted.futureHeadingDeg,
                    turretAngle
            );

            double targetRelativeVelocity = visionValid
                    ? -predicted.futureOmegaDegPerSec
                    : predicted.relativeVelocityDegPerSec;

            double targetRelativeAcceleration = visionValid
                    ? -predicted.futureAlphaDegPerSec2
                    : predicted.relativeAccelerationDegPerSec2;

            // V2 gamepad 2 Y toggles auto aim after alliance confirmation.
            boolean autoAimTogglePressed = gamepad2.y;

            if (autoAimTogglePressed && !previousY) {
                lockEnabled = !lockEnabled;

                holdGoalDeg = lockEnabled
                        ? desiredRelativeAngle
                        : turretAngle;

                turretController.reset(
                        turretAngle,
                        filteredTurretVelocity
                );

                lastTurretPower = 0.0;
            }

            previousY = autoAimTogglePressed;

            turretInput = gamepad2.left_stick_x;

            String turretStatus;
            double requestedGoal;
            double requestedGoalVelocity = 0.0;
            double requestedGoalAcceleration = 0.0;
            double turretPower;

            if (!lockEnabled && Math.abs(turretInput) > TURRET_DEADZONE) {
                // Preserve V2's direct manual turret-stick response.
                turretManualPower = -turretInput * TURRET_POWER;
                turret.setPower(turretManualPower);

                wasManual = true;
                holdGoalDeg = turretAngle;
                requestedGoal = holdGoalDeg;
                turretPower = turretManualPower;
                turretStatus = "V2 MANUAL";

                lastTurretPower = 0.0;
            } else {
                turretManualPower = 0.0;

                if (wasManual) {
                    // Capture the manual release position, then hold it with
                    // the advanced profiled controller.
                    holdGoalDeg = turretAngle;

                    turretController.reset(
                            turretAngle,
                            filteredTurretVelocity
                    );

                    lastTurretPower = 0.0;
                    wasManual = false;
                }

                if (lockEnabled) {
                    holdGoalDeg = desiredRelativeAngle;
                    requestedGoalVelocity = targetRelativeVelocity;
                    requestedGoalAcceleration = targetRelativeAcceleration;

                    turretStatus = visionValid
                            ? "PREDICTIVE VISION TRACKING"
                            : "PREDICTIVE COORDINATE FALLBACK";
                } else {
                    turretStatus = "POSITION HOLD";
                }

                requestedGoal = holdGoalDeg;

                if (ENABLE_SOFT_LIMITS) {
                    requestedGoal = clamp(
                            requestedGoal,
                            TURRET_MIN_DEG,
                            TURRET_MAX_DEG
                    );

                    holdGoalDeg = clamp(
                            holdGoalDeg,
                            TURRET_MIN_DEG,
                            TURRET_MAX_DEG
                    );
                }

                if (nowNanos - lastVoltageReadNanos >= 500_000_000L) {
                    batteryVoltage = getBatteryVoltage();
                    lastVoltageReadNanos = nowNanos;
                }

                double voltageCompensation = clamp(
                        12.0 / Math.max(9.0, batteryVoltage),
                        0.85,
                        1.30
                );

                turretPower = turretController.update(
                        dt,
                        turretAngle,
                        filteredTurretVelocity,
                        requestedGoal,
                        requestedGoalVelocity,
                        requestedGoalAcceleration,
                        AUTO_MAX_DEG_PER_SEC,
                        AUTO_ACCEL_DEG_PER_SEC2,
                        voltageCompensation
                );

                double maxPowerStep = TURRET_POWER_SLEW_PER_SEC * dt;

                turretPower = lastTurretPower + clamp(
                        turretPower - lastTurretPower,
                        -maxPowerStep,
                        maxPowerStep
                );

                turretPower = clamp(
                        turretPower,
                        -TURRET_MAX_POWER,
                        TURRET_MAX_POWER
                );

                lastTurretPower = turretPower;
                turret.setPower(turretPower * TURRET_ANGLE_SIGN);
            }

            if (nowNanos - lastTelemetryNanos >= 80_000_000L) {
                lastTelemetryNanos = nowNanos;

                reportTelemetry(
                        turretStatus,
                        visionValid,
                        turretAngle,
                        filteredTurretVelocity,
                        requestedGoal,
                        turretPower,
                        filteredFieldBearing,
                        predicted
                );

                double heading = pinpoint.getHeading(AngleUnit.DEGREES);
                double headingRadians = Math.toRadians(heading);

                double driveY = -gamepad1.right_stick_y;
                double driveX = gamepad1.right_stick_x;

                double rotX = driveX * Math.cos(headingRadians)
                        + driveY * Math.sin(headingRadians);

                double rotY = -driveX * Math.sin(headingRadians)
                        + driveY * Math.cos(headingRadians);

                reportV2Telemetry(
                        heading,
                        rotX,
                        rotY,
                        turretAngle,
                        filteredTurretVelocity,
                        requestedGoal,
                        turretPower,
                        turretStatus
                );
            }
        }

        stopAll();
    }

    // ---------------------------------------------------------------------
        // INITIALIZATION    // ---------------------------------------------------------------------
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

        pinpoint = hardwareMap.get(
                GoBildaPinpointDriver.class,
                "pinpoint"
        );

        limelight = hardwareMap.get(
                Limelight3A.class,
                "limelight"
        );
        flower = hardwareMap.get(Servo.class, "flower");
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
        turret.setTargetPosition(turret.getCurrentPosition());
        turret.setMode(DcMotor.RunMode.RUN_TO_POSITION);
        turret.setPower(TURRET_HOLD_POWER);

        frontLeft.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        frontRight.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        backLeft.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        backRight.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);

        turret.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);

        flywheel.setPIDFCoefficients(
                DcMotor.RunMode.RUN_USING_ENCODER,
                new PIDFCoefficients(
                        FLYWHEEL_P,
                        FLYWHEEL_I,
                        FLYWHEEL_D,
                        FLYWHEEL_F
                )
        );

        // Keep the flywheel stopped before START, matching V2TeleOp.
        // updateV2Mechanisms() applies the target velocity in the active loop.
        flywheel.setPower(0.0);
    }

    private void configurePinpoint() {
        pinpoint.setEncoderResolution(
                GoBildaPinpointDriver.GoBildaOdometryPods.goBILDA_4_BAR_POD
        );

        // Exact directions from pedro/Constants.java.
        pinpoint.setEncoderDirections(
                GoBildaPinpointDriver.EncoderDirection.REVERSED,
                GoBildaPinpointDriver.EncoderDirection.FORWARD
        );

        // Exact offsets from pedro/Constants.java.
        pinpoint.setOffsets(
                PINPOINT_X_OFFSET_IN,
                PINPOINT_Y_OFFSET_IN,
                DistanceUnit.INCH
        );

        // Keep the robot still during IMU calibration.
        pinpoint.recalibrateIMU();
        sleep(350);
    }

    private void configureLimelight() {
        limelight.pipelineSwitch(LIMELIGHT_PIPELINE);
        limelight.setPollRateHz(100);
        limelight.start();
    }

    // ---------------------------------------------------------------------
    // DRIVE + MECHANISMS
    // ---------------------------------------------------------------------
    private void driveRobotCentric() {
        double y = -gamepad1.right_stick_y;
        double x = gamepad1.right_stick_x;
        double rx = gamepad1.left_stick_x;

        double denominator = Math.max(
                Math.abs(y) + Math.abs(x) + Math.abs(rx),
                1.0
        );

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

        booster.setPower(
                gamepad1.right_trigger > 0.5 ? 1.0 : 0.0
        );

        flywheel.setVelocity(FLYWHEEL_TARGET_TPS);
    }

    // ---------------------------------------------------------------------
    // PINPOINT FIELD POSE + MOTION FILTERS
    // ---------------------------------------------------------------------
    private void updateRobotPoseAndMotion(double dt, boolean updateMotion) {
        double pinX = pinpoint.getPosX(DistanceUnit.INCH);
        double pinY = pinpoint.getPosY(DistanceUnit.INCH);

        double rawPinHeading = pinpoint.getHeading(
                UnnormalizedAngleUnit.DEGREES
        );

        // Pinpoint -> Pedro position conversion.
        odometryX = pinY + FIELD_CENTER;
        odometryY = FIELD_CENTER - pinX;

        odometryHeading = rawPinHeading + pedroHeadingOffsetDeg;

        applyFieldCorrectionToPose();

        if (!updateMotion) {
            robotVx = pinpoint.getVelY(DistanceUnit.INCH);
            robotVy = -pinpoint.getVelX(DistanceUnit.INCH);

            robotOmega = pinpoint.getHeadingVelocity(
                    UnnormalizedAngleUnit.DEGREES
            );

            previousVx = robotVx;
            previousVy = robotVy;
            previousOmega = robotOmega;

            robotAx = 0.0;
            robotAy = 0.0;
            robotAlpha = 0.0;

            motionInitialized = true;
            return;
        }

        double measuredVx = pinpoint.getVelY(DistanceUnit.INCH);
        double measuredVy = -pinpoint.getVelX(DistanceUnit.INCH);

        double measuredOmega = pinpoint.getHeadingVelocity(
                UnnormalizedAngleUnit.DEGREES
        );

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

        robotAx += accelAlpha * (
                clamp(
                        rawAx,
                        -MAX_LINEAR_ACCEL_IN_PER_SEC2,
                        MAX_LINEAR_ACCEL_IN_PER_SEC2
                ) - robotAx
        );

        robotAy += accelAlpha * (
                clamp(
                        rawAy,
                        -MAX_LINEAR_ACCEL_IN_PER_SEC2,
                        MAX_LINEAR_ACCEL_IN_PER_SEC2
                ) - robotAy
        );

        robotAlpha += accelAlpha * (
                clamp(
                        rawAlpha,
                        -MAX_ANGULAR_ACCEL_DEG_PER_SEC2,
                        MAX_ANGULAR_ACCEL_DEG_PER_SEC2
                ) - robotAlpha
        );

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

        // Translational prediction remains unchanged.
        double futureX = robotX
                + robotVx * t
                + 0.5 * robotAx * t * t;

        double futureY = robotY
                + robotVy * t
                + 0.5 * robotAy * t * t;

        // Apply reduced compensation ONLY to robot rotation.
        double futureAlpha = ROTATION_COMPENSATION_SCALE * robotAlpha;

        double futureHeading = robotHeading
                + ROTATION_COMPENSATION_SCALE * (
                robotOmega * t
                        + 0.5 * robotAlpha * t * t
        );

        double futureVx = robotVx + robotAx * t;
        double futureVy = robotVy + robotAy * t;

        double futureOmega = ROTATION_COMPENSATION_SCALE
                * (robotOmega + robotAlpha * t);

        // Select the target dynamically based on the current field Y position.
        double targetX = getSelectedTargetX();
        double targetY = getSelectedTargetY();

        double dx = targetX - futureX;
        double dy = targetY - futureY;

        double radiusSquared = Math.max(
                dx * dx + dy * dy,
                1.0
        );

        double fieldBearingRad = Math.atan2(dy, dx);
        double fieldBearingDeg = Math.toDegrees(fieldBearingRad);

        double fieldBearingRateRad =
                (dy * futureVx - dx * futureVy) / radiusSquared;

        double radialDot =
                (-dx * futureVx - dy * futureVy) / radiusSquared;

        double fieldBearingAccelRad =
                (-dx * robotAy + dy * robotAx) / radiusSquared
                        - 2.0 * fieldBearingRateRad * radialDot;

        PredictedAim result = new PredictedAim();

        result.fieldBearingDeg = fieldBearingDeg;
        result.futureHeadingDeg = futureHeading;
        result.futureOmegaDegPerSec = futureOmega;
        result.futureAlphaDegPerSec2 = futureAlpha;

        result.relativeVelocityDegPerSec =
                Math.toDegrees(fieldBearingRateRad) - futureOmega;

        result.relativeAccelerationDegPerSec2 =
                Math.toDegrees(fieldBearingAccelRad) - futureAlpha;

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

        List<LLResultTypes.FiducialResult> fiducials =
                result.getFiducialResults();

        if (fiducials == null || fiducials.isEmpty()) {
            visionStatus = "NO TAGS";
            return Double.NaN;
        }

        // Select the appropriate four-tag cluster for the active hive.
        int[] activeClusterIds = getSelectedClusterIds();

        double[] area = new double[4];

        LLResultTypes.FiducialResult largestTag = null;
        double largestArea = -1.0;

        for (LLResultTypes.FiducialResult tag : fiducials) {
            int slot = clusterSlot(
                    tag.getFiducialId(),
                    activeClusterIds
            );

            if (slot < 0) {
                continue;
            }

            seenSlot[slot] = true;
            rawTx[slot] = tag.getTargetXDegrees();
            area[slot] = Math.max(tag.getTargetArea(), 1e-6);

            if (tag.getTargetArea() > largestArea) {
                largestArea = tag.getTargetArea();
                largestTag = tag;
            }
        }

        for (boolean seen : seenSlot) {
            if (seen) tagsVisible++;
        }

        if (tagsVisible == 0) {
            visionStatus = isAudienceSide()
                    ? "NO AUDIENCE CLUSTER TAGS"
                    : "NO SCORING CLUSTER TAGS";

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

        if (ENABLE_ORIENTATION_CHECK
                && !Double.isNaN(clusterRoll)
                && Math.abs(clusterRoll) > MAX_ABS_ROLL_DEG) {

            visionStatus = "ORIENTATION REJECTED";
            return Double.NaN;
        }

        // Learn each tag's horizontal displacement from the cluster center
        // only when all four tags are visible.
        if (tagsVisible == 4) {
            double meanTx = 0.0;

            for (double tx : rawTx) {
                meanTx += tx;
            }

            meanTx /= 4.0;

            for (int i = 0; i < 4; i++) {
                double relativeOffset = rawTx[i] - meanTx;

                if (!offsetsLearned) {
                    tagOffsetDeg[i] = relativeOffset;
                } else {
                    tagOffsetDeg[i] += OFFSET_LEARN_ALPHA
                            * (relativeOffset - tagOffsetDeg[i]);
                }
            }

            offsetsLearned = true;
        }

        double[] estimates = new double[4];
        boolean[] use = new boolean[4];

        int count = 0;

        for (int i = 0; i < 4; i++) {
            if (!seenSlot[i]) {
                continue;
            }

            estimates[i] = rawTx[i]
                    - (offsetsLearned ? tagOffsetDeg[i] : 0.0);

            use[i] = true;
            count++;
        }

        if (count >= 3) {
            double[] sorted = new double[count];

            int index = 0;

            for (int i = 0; i < 4; i++) {
                if (use[i]) {
                    sorted[index++] = estimates[i];
                }
            }

            Arrays.sort(sorted);

            double median = count % 2 == 1
                    ? sorted[count / 2]
                    : 0.5 * (
                    sorted[count / 2 - 1]
                    + sorted[count / 2]
            );

            for (int i = 0; i < 4; i++) {
                if (use[i]
                        && Math.abs(estimates[i] - median)
                        > OUTLIER_REJECT_DEG) {

                    use[i] = false;
                }
            }
        }

        double weightedSum = 0.0;
        double weightSum = 0.0;

        for (int i = 0; i < 4; i++) {
            if (!use[i]) {
                continue;
            }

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

        double captureHeading = interpolateHistory(
                historyHeading,
                captureTimeSec
        );

        double captureTurretAngle = interpolateHistory(
                historyTurretAngle,
                captureTimeSec
        );

        if (Double.isNaN(captureHeading)
                || Double.isNaN(captureTurretAngle)) {

            visionStatus = "NO CAPTURE HISTORY";
            return Double.NaN;
        }

        double aimSign = AUTO_REVERSE ? -1.0 : 1.0;

        double turretBearingAtCapture = CAMERA_ON_TURRET
                ? captureTurretAngle
                : 0.0;

        double fieldBearing = captureHeading
                + turretBearingAtCapture
                + RIGHT_DIR * aimSign * (
                clusterTxDeg + AIM_OFFSET_DEG
        )
                + CAMERA_YAW_OFFSET_DEG;

        visionStatus = tagsVisible == 4
                ? "FULL CLUSTER"
                : "PARTIAL CLUSTER";

        return fieldBearing;
    }

    private int clusterSlot(int id, int[] activeClusterIds) {
        for (int i = 0; i < activeClusterIds.length; i++) {
            if (activeClusterIds[i] == id) {
                return i;
            }
        }

        return -1;
    }

    private double getTagRoll(
            LLResultTypes.FiducialResult tag
    ) {
        try {
            Pose3D targetPose = tag.getTargetPoseCameraSpace();

            if (targetPose == null) {
                return Double.NaN;
            }

            return targetPose.getOrientation().getRoll(
                    AngleUnit.DEGREES
            );

        } catch (Exception ignored) {
            return Double.NaN;
        }
    }

    // ---------------------------------------------------------------------
    // CAPTURE-TIME HISTORY
    // ---------------------------------------------------------------------
    private void recordHistory(
            double timeSec,
            double odomX,
            double odomY,
            double odomHeadingDeg,
            double correctedHeadingDeg,
            double turretAngleDeg
    ) {
        historyTime[historyNext] = timeSec;
        historyOdomX[historyNext] = odomX;
        historyOdomY[historyNext] = odomY;
        historyOdomHeading[historyNext] = odomHeadingDeg;
        historyHeading[historyNext] = correctedHeadingDeg;
        historyTurretAngle[historyNext] = turretAngleDeg;

        historyNext = (historyNext + 1) % historySize;

        if (historyCount < historySize) {
            historyCount++;
        }
    }

    private double interpolateHistory(
            double[] values,
            double requestedTime
    ) {
        if (historyCount == 0) {
            return Double.NaN;
        }

        int newest = (historyNext - 1 + historySize) % historySize;
        int oldest = (historyNext - historyCount + historySize)
                % historySize;

        if (requestedTime <= historyTime[oldest]) {
            return values[oldest];
        }

        if (requestedTime >= historyTime[newest]) {
            return values[newest];
        }

        int newer = newest;

        for (int k = 1; k < historyCount; k++) {
            int older = (newest - k + historySize) % historySize;

            if (historyTime[older] <= requestedTime) {
                double span = historyTime[newer] - historyTime[older];

                if (span <= 1e-6) {
                    return values[older];
                }

                double fraction =
                        (requestedTime - historyTime[older]) / span;

                return values[older]
                        + fraction * (values[newer] - values[older]);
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
            localizationStatus = "NOT ENOUGH MAPPED TAGS";
            return;
        }

        if (!Double.isFinite(localizationAvgDistanceM)
                || localizationAvgDistanceM
                > MAX_LOCALIZATION_AVG_TAG_DISTANCE_M) {

            localizationStatus = "TAGS TOO FAR FOR POSE UPDATE";
            return;
        }

        if (localizationAgeMs < 0.0
                || localizationAgeMs > MAX_LOCALIZATION_AGE_MS) {

            localizationStatus = "STALE POSE";
            return;
        }

        // A single-tag botpose is useful as a gentle correction only at
        // close range, where its field-position estimate is more dependable.
        if (localizationTagCount == 1
                && localizationAvgDistanceM > 3.5) {

            localizationStatus = "SINGLE TAG TOO FAR FOR POSE UPDATE";
            return;
        }

        double captureTimeSec = nowSec - localizationAgeMs / 1000.0;

        if (captureTimeSec <= lastLocalizationCaptureSec + 0.001) {
            localizationStatus = "WAITING FOR NEW FRAME";
            return;
        }

        Pose3D llBotPose = result.getBotpose();

        if (llBotPose == null) {
            localizationStatus = "NO BOTPOSE (CHECK FIELD MAP)";
            return;
        }

        // Limelight botpose coordinates are meters in its centered FTC field frame.
        double llXIn = llBotPose.getPosition().x * METERS_TO_INCHES;
        double llYIn = llBotPose.getPosition().y * METERS_TO_INCHES;

        double llYawDeg = llBotPose.getOrientation().getYaw(
                AngleUnit.DEGREES
        );

        double captureOdomX = interpolateHistory(
                historyOdomX,
                captureTimeSec
        );

        double captureOdomY = interpolateHistory(
                historyOdomY,
                captureTimeSec
        );

        double captureOdomHeading = interpolateHistory(
                historyOdomHeading,
                captureTimeSec
        );

        double captureTurretAngle = interpolateHistory(
                historyTurretAngle,
                captureTimeSec
        );

        if (!Double.isFinite(captureOdomX)
                || !Double.isFinite(captureOdomY)
                || !Double.isFinite(captureOdomHeading)
                || !Double.isFinite(captureTurretAngle)) {

            localizationStatus = "NO CAPTURE-TIME ODOMETRY HISTORY";
            return;
        }

        // Fixed Limelight -> Pedro transform.
        // No startup alignment to Pinpoint is performed.
        double[] rotated = rotateFieldPoint(
                llXIn,
                llYIn,
                LL_TO_PEDRO_ROTATION_DEG
        );

        double turretAtCapture = CAMERA_ON_TURRET
                ? captureTurretAngle
                : 0.0;

        // Limelight yaw is converted into Pedro heading.
        double rawMappedHeading =
                llYawDeg + LL_TO_PEDRO_ROTATION_DEG;

        // Correct the camera's turret rotation to recover chassis heading.
        double visionPedroHeading =
                rawMappedHeading - turretAtCapture;

        // Account for the camera rotating around an off-center turret pivot.
        double[] pivotCorrection = getTurretPivotCorrection(
                visionPedroHeading,
                turretAtCapture
        );

        double visionPedroX =
                rotated[0]
                        + LL_TO_PEDRO_TRANSLATION_X
                        + pivotCorrection[0];

        double visionPedroY =
                rotated[1]
                        + LL_TO_PEDRO_TRANSLATION_Y
                        + pivotCorrection[1];

        double residualX = visionPedroX - captureOdomX;
        double residualY = visionPedroY - captureOdomY;

        double positionResidual = Math.hypot(
                residualX,
                residualY
        );

        double headingResidual = wrap180(
                visionPedroHeading - captureOdomHeading
        );

        localizationResidualIn = positionResidual;
        localizationHeadingResidualDeg = headingResidual;

        lastLocalizationCaptureSec = captureTimeSec;

        if (positionResidual > MAX_LOCALIZATION_POSITION_RESIDUAL_IN
                || Math.abs(headingResidual)
                > MAX_LOCALIZATION_HEADING_RESIDUAL_DEG) {

            localizationStatus = "REJECTED: POSE DISAGREES WITH PINPOINT";
            return;
        }

        double alpha = localizationTagCount >= 2
                ? MULTI_TAG_CORRECTION_ALPHA
                : SINGLE_TAG_CORRECTION_ALPHA;

        fieldCorrectionX += clamp(
                alpha * (residualX - fieldCorrectionX),
                -MAX_POSITION_CORRECTION_STEP_IN,
                MAX_POSITION_CORRECTION_STEP_IN
        );

        fieldCorrectionY += clamp(
                alpha * (residualY - fieldCorrectionY),
                -MAX_POSITION_CORRECTION_STEP_IN,
                MAX_POSITION_CORRECTION_STEP_IN
        );

        fieldCorrectionHeadingDeg += clamp(
                alpha * wrap180(
                        headingResidual - fieldCorrectionHeadingDeg
                ),
                -MAX_HEADING_CORRECTION_STEP_DEG,
                MAX_HEADING_CORRECTION_STEP_DEG
        );

        localizationStatus = localizationTagCount >= 2
                ? "FUSED MULTI-TAG POSE"
                : "FUSED SINGLE-TAG POSE (LOWER WEIGHT)";
    }

    private double[] rotateFieldPoint(
            double x,
            double y,
            double rotationDeg
    ) {
        double radians = Math.toRadians(rotationDeg);

        double c = Math.cos(radians);
        double s = Math.sin(radians);

        return new double[] {
                c * x - s * y,
                s * x + c * y
        };
    }

    /**
     * Correction to add to Limelight's field robot position when the camera
     * rotates about an off-center turret pivot.
     *
     * Hardware Manager camera pose must describe the camera at turret zero.
     */
    private double[] getTurretPivotCorrection(
            double chassisHeadingDeg,
            double turretAngleDeg
    ) {
        if (!CAMERA_ON_TURRET) {
            return new double[] {0.0, 0.0};
        }

        double theta = Math.toRadians(turretAngleDeg);

        double c = Math.cos(theta);
        double s = Math.sin(theta);

        double localDx = TURRET_PIVOT_FORWARD_IN
                - (
                c * TURRET_PIVOT_FORWARD_IN
                        + s * TURRET_PIVOT_LEFT_IN
        );

        double localDy = TURRET_PIVOT_LEFT_IN
                - (
                -s * TURRET_PIVOT_FORWARD_IN
                        + c * TURRET_PIVOT_LEFT_IN
        );

        double heading = Math.toRadians(chassisHeadingDeg);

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
        return turret.getCurrentPosition()
                / TURRET_TICKS_PER_REV
                * 360.0
                * TURRET_ANGLE_SIGN
                + TURRET_ZERO_OFFSET_DEG;
    }

    private double readTurretVelocityDegPerSec() {
        return turret.getVelocity()
                / TURRET_TICKS_PER_REV
                * 360.0
                * TURRET_ANGLE_SIGN;
    }

    private double getBatteryVoltage() {
        double lowest = Double.POSITIVE_INFINITY;

        for (com.qualcomm.robotcore.hardware.VoltageSensor sensor
                : hardwareMap.voltageSensor) {

            double value = sensor.getVoltage();

            if (value > 0.0 && value < lowest) {
                lowest = value;
            }
        }

        return Double.isFinite(lowest) ? lowest : 12.0;
    }

    // ---------------------------------------------------------------------
    // TELEMETRY
    // ---------------------------------------------------------------------
    private void reportTelemetry(
            String turretStatus,
            boolean visionValid,
            double turretAngle,
            double turretVelocity,
            double goal,
            double power,
            double fieldBearing,
            PredictedAim predicted
    ) {
        telemetry.addLine("===== AIM =====");

        telemetry.addData(
                "Source",
                visionValid
                        ? "LIMELIGHT"
                        : "PINPOINT COORDINATE FALLBACK"
        );

        telemetry.addData("Vision status", visionStatus);
        telemetry.addData(
                "Tags visible / used",
                "%d / %d",
                tagsVisible,
                tagsUsed
        );

        telemetry.addData("Cluster tx", "%.2f deg", clusterTxDeg);
        telemetry.addData("Vision age", "%.1f ms", visionAgeMs);
        telemetry.addData(
                "Filtered world bearing",
                "%.2f deg",
                fieldBearing
        );

        telemetry.addData(
                "Selected alliance hive",
                getSelectedHiveName()
        );

        telemetry.addData(
                "Hive selection field Y",
                "%.2f (boundary %.2f)",
                robotY,
                HIVE_SELECTION_Y_BOUNDARY
        );

        telemetry.addData(
                "Active hive target",
                "(%.2f, %.2f, %.2f)",
                getSelectedTargetX(),
                getSelectedTargetY(),
                getSelectedTargetZ()
        );

        telemetry.addData(
                "Active Limelight cluster",
                getSelectedClusterName()
        );

        telemetry.addData(
                "Field target distance",
                "%.2f in",
                predicted.distanceToTarget
        );

        telemetry.addLine("===== PINPOINT / PREDICTION =====");

        telemetry.addData(
                "Pedro pose",
                "X %.2f  Y %.2f  H %.2f",
                robotX,
                robotY,
                wrap360(robotHeading)
        );

        telemetry.addData(
                "Pedro velocity",
                "X %.1f  Y %.1f  H %.1f deg/s",
                robotVx,
                robotVy,
                robotOmega
        );

        telemetry.addData(
                "Pedro acceleration",
                "X %.1f  Y %.1f  H %.1f deg/s^2",
                robotAx,
                robotAy,
                robotAlpha
        );

        telemetry.addData(
                "Predicted pose",
                "X %.2f  Y %.2f  H %.2f",
                predicted.futureX,
                predicted.futureY,
                wrap360(predicted.futureHeadingDeg)
        );

        telemetry.addData(
                "Lookahead",
                "%.0f ms",
                CONTROL_LOOKAHEAD_SEC * 1000.0
        );

        telemetry.addLine("===== PINPOINT CONFIGURATION =====");

        telemetry.addData("Pod type", "goBILDA 4-Bar");
        telemetry.addData(
                "Pod offsets",
                "X %.5f / Y %.5f in",
                PINPOINT_X_OFFSET_IN,
                PINPOINT_Y_OFFSET_IN
        );

        telemetry.addData(
                "Encoder directions",
                "X REVERSED / Y FORWARD"
        );

        telemetry.addData(
                "Pinpoint field center",
                "(%.2f, %.2f)",
                FIELD_CENTER,
                FIELD_CENTER
        );

        telemetry.addLine("===== LIMELIGHT LOCALIZATION =====");

        telemetry.addData("Pipeline", LIMELIGHT_PIPELINE);
        telemetry.addData(
                "Pose fusion",
                localizationStatus
        );

        telemetry.addData(
                "Mapped tags / avg dist",
                "%d / %.2f m",
                localizationTagCount,
                localizationAvgDistanceM
        );

        telemetry.addData("Pose age", "%.1f ms", localizationAgeMs);

        telemetry.addData(
                "Pose residual",
                "%.2f in / %.2f deg",
                localizationResidualIn,
                localizationHeadingResidualDeg
        );

        telemetry.addData(
                "Applied field correction",
                "X %.2f / Y %.2f / H %.2f",
                fieldCorrectionX,
                fieldCorrectionY,
                fieldCorrectionHeadingDeg
        );

        telemetry.addData(
                "LL -> Pedro transform",
                "ROT %.1f / TRANS %.2f, %.2f",
                LL_TO_PEDRO_ROTATION_DEG,
                LL_TO_PEDRO_TRANSLATION_X,
                LL_TO_PEDRO_TRANSLATION_Y
        );

        telemetry.addLine("===== TURRET PIDF =====");

        telemetry.addData("Status", turretStatus);

        telemetry.addData(
                "Angle / goal",
                "%.2f / %.2f deg",
                turretAngle,
                goal
        );

        telemetry.addData(
                "Position error",
                "%.2f deg",
                goal - turretAngle
        );

        telemetry.addData(
                "Measured velocity",
                "%.1f deg/s",
                turretVelocity
        );

        telemetry.addData(
                "Profile pos / vel",
                "%.2f / %.1f",
                turretController.profilePositionDeg,
                turretController.profileVelocityDegPerSec
        );

        telemetry.addData(
                "Profile acceleration",
                "%.1f deg/s^2",
                turretController.profileAccelerationDegPerSec2
        );

        telemetry.addData("Motor power", "%.3f", power);

        telemetry.addData(
                "P / I / D / Kv",
                "%.4f / %.4f / %.5f / %.5f",
                TURRET_KP,
                TURRET_KI,
                TURRET_KD,
                TURRET_KV
        );

        telemetry.addData("Loop frequency", "%.1f Hz", loopHz);

        telemetry.addLine("===== OTHER MECHANISMS =====");

        telemetry.addData("Intake", intakeOn ? "ON" : "OFF");
        telemetry.addData("Reverse", gamepad1.left_bumper);

        telemetry.addData(
                "Booster",
                gamepad1.right_trigger > 0.5 ? "ON" : "OFF"
        );

        telemetry.addData("Flywheel target RPM", FLYWHEEL_TARGET_RPM);

        telemetry.addData(
                "Flywheel current RPM",
                "%.1f",
                flywheel.getVelocity()
                        * 60.0 / FLYWHEEL_TICKS_PER_REV
        );

        telemetry.addData("Auto aim", lockEnabled ? "ON" : "OFF");

        telemetry.addLine(
                "Gamepad 1 X: reset heading while physically facing selected alliance start heading."
        );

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

        if (limelight != null) {
            limelight.stop();
        }
    }

    // ---------------------------------------------------------------------
    // NUMERIC HELPERS
    // ---------------------------------------------------------------------
    private static double clamp(
            double value,
            double min,
            double max
    ) {
        return Math.max(min, Math.min(max, value));
    }

    private static double wrap180(double degrees) {
        double result = degrees % 360.0;

        if (result >= 180.0) {
            result -= 360.0;
        }

        if (result < -180.0) {
            result += 360.0;
        }

        return result;
    }

    private static double wrap360(double degrees) {
        double result = degrees % 360.0;

        return result < 0.0
                ? result + 360.0
                : result;
    }

    private static double nearestEquivalent(
            double targetDeg,
            double currentDeg
    ) {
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

        void update(
                double measurementDeg,
                double dt,
                double measurementNoise
        ) {
            if (!initialized) {
                reset(measurementDeg);
                return;
            }

            variance += BEARING_PROCESS_NOISE_PER_SEC * dt;

            double gain = variance / (variance + measurementNoise);

            double residual = wrap180(
                    measurementDeg - angleDeg
            );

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

        void reset(
                double positionDeg,
                double velocityDegPerSec
        ) {
            profilePositionDeg = positionDeg;
            profileVelocityDegPerSec = velocityDegPerSec;
            profileAccelerationDegPerSec2 = 0.0;
            integral = 0.0;
        }

        double getStoppingPoint(double deceleration) {
            double accel = Math.max(1.0, deceleration);

            return profilePositionDeg
                    + profileVelocityDegPerSec
                    * Math.abs(profileVelocityDegPerSec)
                    / (2.0 * accel);
        }

        double update(
                double dt,
                double measuredPositionDeg,
                double measuredVelocityDegPerSec,
                double goalPositionDeg,
                double goalVelocityDegPerSec,
                double goalAccelerationDegPerSec2,
                double maxVelocityDegPerSec,
                double maxAccelerationDegPerSec2,
                double voltageCompensation
        ) {
            dt = clamp(dt, 0.003, 0.05);

            double accelerationLimit = Math.max(
                    100.0,
                    maxAccelerationDegPerSec2
            );

            double maxVelocity = Math.max(
                    100.0,
                    maxVelocityDegPerSec
            );

            double positionErrorToGoal =
                    goalPositionDeg - profilePositionDeg;

            double correctionMagnitude = Math.min(
                    maxVelocity,
                    Math.sqrt(
                            Math.max(
                                    0.0,
                                    2.0 * accelerationLimit
                                            * Math.abs(positionErrorToGoal)
                            )
                    )
            );

            double correctionVelocity =
                    Math.signum(positionErrorToGoal)
                            * correctionMagnitude;

            double desiredProfileVelocity = clamp(
                    goalVelocityDegPerSec + correctionVelocity,
                    -maxVelocity,
                    maxVelocity
            );

            double previousProfileVelocity =
                    profileVelocityDegPerSec;

            double maxVelocityStep = accelerationLimit * dt;

            profileVelocityDegPerSec += clamp(
                    desiredProfileVelocity - profileVelocityDegPerSec,
                    -maxVelocityStep,
                    maxVelocityStep
            );

            profileAccelerationDegPerSec2 =
                    (profileVelocityDegPerSec - previousProfileVelocity)
                            / dt;

            profilePositionDeg += profileVelocityDegPerSec * dt;

            if (Math.abs(goalPositionDeg - profilePositionDeg) < 0.08
                    && Math.abs(goalVelocityDegPerSec) < 2.0
                    && Math.abs(profileVelocityDegPerSec) < 2.0) {

                profilePositionDeg = goalPositionDeg;
                profileVelocityDegPerSec = 0.0;
                profileAccelerationDegPerSec2 = 0.0;
            }

            double profileErrorFromHardware =
                    profilePositionDeg - measuredPositionDeg;

            if (Math.abs(profileErrorFromHardware)
                    > MAX_PROFILE_LAG_DEG) {

                profilePositionDeg = measuredPositionDeg
                        + Math.signum(profileErrorFromHardware)
                        * MAX_PROFILE_LAG_DEG;

                if (Math.signum(profileVelocityDegPerSec)
                        == Math.signum(profileErrorFromHardware)) {

                    profileVelocityDegPerSec = 0.0;
                }
            }

            double positionError =
                    profilePositionDeg - measuredPositionDeg;

            double velocityError =
                    profileVelocityDegPerSec
                            - measuredVelocityDegPerSec;

            if (Math.abs(positionError) < POSITION_DEADBAND_DEG
                    && Math.abs(measuredVelocityDegPerSec)
                    < VELOCITY_DEADBAND_DEG_PER_SEC
                    && Math.abs(goalVelocityDegPerSec) < 2.0) {

                integral = 0.0;
                return 0.0;
            }

            if (TURRET_KI > 0.0
                    && Math.abs(positionError) < INTEGRAL_ZONE_DEG) {

                integral += positionError * dt;

                integral = clamp(
                        integral,
                        -INTEGRAL_MAX_ABS,
                        INTEGRAL_MAX_ABS
                );

            } else {
                integral = 0.0;
            }

            double accelerationFeedforward =
                    0.85 * profileAccelerationDegPerSec2
                            + 0.15 * clamp(
                            goalAccelerationDegPerSec2,
                            -MAX_ANGULAR_ACCEL_DEG_PER_SEC2,
                            MAX_ANGULAR_ACCEL_DEG_PER_SEC2
                    );

            double output =
                    TURRET_KP * positionError
                            + TURRET_KI * integral
                            + TURRET_KD * velocityError
                            + TURRET_KV * profileVelocityDegPerSec
                            + TURRET_KA * accelerationFeedforward;

            if (TURRET_KS != 0.0
                    && Math.abs(profileVelocityDegPerSec) > 3.0) {

                output += TURRET_KS
                        * Math.signum(profileVelocityDegPerSec);
            }

            output *= voltageCompensation;

            return clamp(
                    output,
                    -TURRET_MAX_POWER,
                    TURRET_MAX_POWER
            );
        }
    }
}
