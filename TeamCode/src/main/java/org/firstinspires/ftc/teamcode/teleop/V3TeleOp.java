package org.firstinspires.ftc.teamcode.teleop;

import com.qualcomm.hardware.gobilda.GoBildaPinpointDriver;
import com.qualcomm.hardware.limelightvision.LLResult;
import com.qualcomm.hardware.limelightvision.LLResultTypes;
import com.qualcomm.hardware.limelightvision.Limelight3A;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.PIDFCoefficients;
import com.qualcomm.robotcore.hardware.Servo;

import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
import org.firstinspires.ftc.robotcore.external.navigation.Pose2D;
import org.firstinspires.ftc.robotcore.external.navigation.Pose3D;
import org.firstinspires.ftc.robotcore.external.navigation.Position;
import org.firstinspires.ftc.robotcore.external.navigation.UnnormalizedAngleUnit;

import java.util.List;

@TeleOp(name = "Super V3 Teleop", group = "Competition")
public class V3TeleOp extends LinearOpMode {

    // =========================================================
    // DRIVETRAIN
    // =========================================================

    private DcMotor frontLeft;
    private DcMotor frontRight;
    private DcMotor backLeft;
    private DcMotor backRight;

    // =========================================================
    // MECHANISMS
    // =========================================================

    private DcMotor intake;
    private DcMotor booster;
    private DcMotorEx flywheel;

    // =========================================================
    // TURRET
    // =========================================================

    private DcMotorEx turret;

    private static final double TURRET_POWER = 0.35;
    private static final double TURRET_HOLD_POWER = 0.5;
    private static final double TURRET_DEADZONE = 0.05;

    private static final double MOTOR_TICKS_PER_REV = 384.5;
    private static final double TURRET_GEAR_RATIO = 2.75;

    private static final double TURRET_TICKS_PER_REV =
            MOTOR_TICKS_PER_REV * TURRET_GEAR_RATIO;

    private static final double TURRET_ANGLE_SIGN = 1.0;

    private static final double TURRET_ZERO_OFFSET_DEGREES = 0.0;

    private boolean turretWasMoving = false;

    // =========================================================
    // LIMELIGHT
    // =========================================================

    private Limelight3A limelight;

    private static final int LOCALIZATION_PIPELINE = 9;

    // =========================================================
    // LIMELIGHT FIELD COORDINATE CALIBRATION
    // =========================================================

    private static final double BOTPOSE_X_OFFSET_IN = 0.0;
    private static final double BOTPOSE_Y_OFFSET_IN = 0.0;

    private static final double BOTPOSE_YAW_OFFSET_DEGREES = 0.0;
    private static final double BOTPOSE_YAW_SIGN = 1.0;

    // =========================================================
    // PINPOINT / VISION LOCALIZATION FUSION
    // =========================================================

    private GoBildaPinpointDriver pinpoint;

    private boolean pinpointFieldInitialized = false;

    private static final double VISION_CORRECTION_GAIN = 0.30;

    private static final long MAX_BOTPOSE_STALENESS_MS = 250;

    private static final double MAX_VISION_EXTRAPOLATION_SECONDS = 0.12;

    private long lastProcessedFrameTimestamp = Long.MIN_VALUE;

    private long lastFallbackFrameTimeNanos = 0;

    private long lastVisionUpdateTimeMillis = 0;

    private int botposeTagCount = 0;

    private double botposeAverageDistanceInches = 0.0;

    private double botposeX = 0.0;
    private double botposeY = 0.0;
    private double botposeZ = 0.0;
    private double botposeYaw = 0.0;

    private String localizationStatus = "WAITING FOR BOTPOSE";

    private boolean previousX = false;

    // Driver-relative heading offset.
    // This does not change the absolute field heading used by
    // localization or field-coordinate auto-aim.

    private double driverHeadingOffsetDegrees = 0.0;

    // =========================================================
    // BIOBUZZ HIVE TAG GROUPS
    // =========================================================

    private static final int[] BLUE_HIVE_1_TAGS = {
            38, 39, 40, 41
    };

    private static final int[] BLUE_HIVE_2_TAGS = {
            42, 43, 44, 45
    };

    private static final int[] RED_HIVE_1_TAGS = {
            30, 31, 32, 33
    };

    private static final int[] RED_HIVE_2_TAGS = {
            34, 35, 36, 37
    };

    private int[] HIVE_1_TAGS = new int[0];
    private int[] HIVE_2_TAGS = new int[0];

    // =========================================================
    // BIOBUZZ HIVE FIELD COORDINATES
    // ALL COORDINATES ARE IN INCHES
    // ONLY UP POSITIONS ARE USED
    // =========================================================

    private static final double RED_AUDIENCE_X = 58.0;
    private static final double RED_AUDIENCE_Y = 57.65;
    private static final double RED_AUDIENCE_Z = 49.76;

    private static final double RED_SCORING_X = 58.0;
    private static final double RED_SCORING_Y = 83.85;
    private static final double RED_SCORING_Z = 49.76;

    private static final double BLUE_AUDIENCE_X = 83.5;
    private static final double BLUE_AUDIENCE_Y = 57.65;
    private static final double BLUE_AUDIENCE_Z = 49.76;

    private static final double BLUE_SCORING_X = 83.5;
    private static final double BLUE_SCORING_Y = 83.85;
    private static final double BLUE_SCORING_Z = 49.76;

    // =========================================================
    // ALLIANCE SELECTION
    // =========================================================

    private enum Alliance {
        NONE,
        BLUE,
        RED
    }

    private Alliance candidateAlliance = Alliance.NONE;
    private Alliance selectedAlliance = Alliance.NONE;

    private int consecutiveAlliancePresses = 0;

    private boolean allianceLocked = false;

    private boolean previousAllianceX = false;
    private boolean previousAllianceB = false;

    // =========================================================
    // AUTO AIM SETTINGS
    // =========================================================

    private boolean autoAimEnabled = false;
    private boolean previousY = false;

    private static final double AUTO_AIM_DEADBAND = 1.0;

    private static final double AUTO_AIM_KP = 0.018;

    private static final double AUTO_AIM_MIN_POWER = 0.07;

    private static final double AUTO_AIM_MAX_POWER = 0.25;

    private static final double AUTO_AIM_DIRECTION = 1.0;

    private static final double AUTO_AIM_VELOCITY_FF = 0.0008;

    private double autoAimError = 0.0;
    private double autoAimPower = 0.0;

    private double autoAimDistance = 0.0;
    private double autoAimDistance3D = 0.0;

    private double autoAimFieldBearing = 0.0;
    private double autoAimRelativeBearing = 0.0;

    private double autoAimDesiredTurretVelocity = 0.0;

    private double autoAimTranslationBearingRate = 0.0;

    private int selectedHive = 0;
    private int selectedTagCount = 0;

    private double selectedHiveX = 0.0;
    private double selectedHiveY = 0.0;
    private double selectedHiveZ = 0.0;

    // =========================================================
    // FLOWER SERVO
    // =========================================================

    private Servo flower;

    private static final double FLOWER_UP_POSITION = 0.6;
    private static final double FLOWER_DOWN_POSITION = 0.2;

    private double flowerPosition = FLOWER_UP_POSITION;

    private boolean previousRightBumper = false;

    // =========================================================
    // BOOSTER SETTINGS
    // =========================================================

    private static final double BOOSTER_FORWARD_POWER = 1.0;
    private static final double BOOSTER_IDLE_REVERSE_POWER = -0.1;

    // =========================================================
    // FLYWHEEL PIDF SETTINGS
    // =========================================================

    private static final double FLYWHEEL_TICKS_PER_REV = 28.0;

    private static final double FLYWHEEL_TARGET_RPM = 2760.0;

    private static final double FLYWHEEL_TARGET_TPS =
            FLYWHEEL_TARGET_RPM * FLYWHEEL_TICKS_PER_REV / 60.0;

    private static final double FLYWHEEL_P = 170.0;
    private static final double FLYWHEEL_I = 0.0;
    private static final double FLYWHEEL_D = 0.0;
    private static final double FLYWHEEL_F = 12.7;

    // =========================================================
    // INTAKE SETTINGS
    // =========================================================

    private boolean gamepad1IntakeOn = false;
    private boolean gamepad2IntakeOn = false;

    private boolean previousGamepad1LeftTrigger = false;
    private boolean previousGamepad2LeftTrigger = false;

    // =========================================================
    // FLYWHEEL VELOCITY CONTROLLER
    // =========================================================

    private void updateFlywheelController() {
        flywheel.setVelocity(FLYWHEEL_TARGET_TPS);
    }

    // =========================================================
    // GENERAL MATH HELPERS
    // =========================================================

    private double wrapDegrees(double angle) {

        while (angle > 180.0) {
            angle -= 360.0;
        }

        while (angle < -180.0) {
            angle += 360.0;
        }

        return angle;
    }

    private double clamp(
            double value,
            double minimum,
            double maximum
    ) {

        return Math.max(
                minimum,
                Math.min(maximum, value)
        );
    }

    // =========================================================
    // APRILTAG CLUSTER DATA
    // =========================================================

    private static class ClusterData {

        int count = 0;

        double totalArea = 0.0;

        void add(double area) {

            count++;

            totalArea += area;
        }
    }

    private boolean containsTag(int id, int[] cluster) {

        for (int tag : cluster) {

            if (id == tag) {
                return true;
            }
        }

        return false;
    }

    // =========================================================
    // SELECT HIVE FROM APRILTAG DETECTIONS
    // =========================================================

    private void updateSelectedHive(LLResult result) {

        if (!allianceLocked) {
            return;
        }

        ClusterData hive1 = new ClusterData();
        ClusterData hive2 = new ClusterData();

        List<LLResultTypes.FiducialResult> detections =
                result.getFiducialResults();

        for (LLResultTypes.FiducialResult detection : detections) {

            int id = detection.getFiducialId();

            double area = detection.getTargetArea();

            if (containsTag(id, HIVE_1_TAGS)) {

                hive1.add(area);

            } else if (containsTag(id, HIVE_2_TAGS)) {

                hive2.add(area);
            }
        }

        if (hive1.count == 0 && hive2.count == 0) {

            selectedTagCount = 0;

            return;
        }

        if (hive1.count > hive2.count) {

            selectedHive = 1;
            selectedTagCount = hive1.count;

        } else if (hive2.count > hive1.count) {

            selectedHive = 2;
            selectedTagCount = hive2.count;

        } else {

            if (hive1.totalArea >= hive2.totalArea) {

                selectedHive = 1;
                selectedTagCount = hive1.count;

            } else {

                selectedHive = 2;
                selectedTagCount = hive2.count;
            }
        }
    }

    // =========================================================
    // GET SELECTED HIVE FIELD COORDINATES
    // =========================================================

    private void updateSelectedHiveCoordinates() {

        if (selectedAlliance == Alliance.BLUE) {

            if (selectedHive == 1) {

                selectedHiveX = BLUE_AUDIENCE_X;
                selectedHiveY = BLUE_AUDIENCE_Y;
                selectedHiveZ = BLUE_AUDIENCE_Z;

            } else if (selectedHive == 2) {

                selectedHiveX = BLUE_SCORING_X;
                selectedHiveY = BLUE_SCORING_Y;
                selectedHiveZ = BLUE_SCORING_Z;
            }

        } else if (selectedAlliance == Alliance.RED) {

            if (selectedHive == 1) {

                selectedHiveX = RED_SCORING_X;
                selectedHiveY = RED_SCORING_Y;
                selectedHiveZ = RED_SCORING_Z;

            } else if (selectedHive == 2) {

                selectedHiveX = RED_AUDIENCE_X;
                selectedHiveY = RED_AUDIENCE_Y;
                selectedHiveZ = RED_AUDIENCE_Z;
            }
        }
    }

    // =========================================================
    // LIMELIGHT -> PINPOINT LOCALIZATION
    // =========================================================

    private void updateVisionLocalization() {

        LLResult result = limelight.getLatestResult();

        if (result == null || !result.isValid()) {
            return;
        }

        long frameTimestamp = result.getControlHubTimeStamp();

        if (frameTimestamp != 0) {

            if (frameTimestamp == lastProcessedFrameTimestamp) {
                return;
            }

            lastProcessedFrameTimestamp = frameTimestamp;

        } else {

            long now = System.nanoTime();

            if (now - lastFallbackFrameTimeNanos < 30_000_000L) {
                return;
            }

            lastFallbackFrameTimeNanos = now;
        }

        updateSelectedHive(result);

        botposeTagCount = result.getBotposeTagCount();

        botposeAverageDistanceInches =
                result.getBotposeAvgDist() * 39.3701;

        if (botposeTagCount <= 0) {

            localizationStatus = "NO BOTPOSE TAGS";

            return;
        }

        long staleness = result.getStaleness();

        if (staleness > MAX_BOTPOSE_STALENESS_MS) {

            localizationStatus = "STALE BOTPOSE";

            return;
        }

        Pose3D pose = result.getBotpose();

        if (pose == null) {

            localizationStatus = "NULL BOTPOSE";

            return;
        }

        Position position =
                pose.getPosition().toUnit(DistanceUnit.INCH);

        double visionX =
                position.x + BOTPOSE_X_OFFSET_IN;

        double visionY =
                position.y + BOTPOSE_Y_OFFSET_IN;

        double visionZ = position.z;

        double visionYaw =
                pose.getOrientation().getYaw(AngleUnit.DEGREES);

        visionYaw =
                wrapDegrees(
                        visionYaw * BOTPOSE_YAW_SIGN
                                + BOTPOSE_YAW_OFFSET_DEGREES
                );

        botposeX = visionX;
        botposeY = visionY;
        botposeZ = visionZ;
        botposeYaw = visionYaw;

        // =====================================================
        // FIRST LOCALIZATION
        // =====================================================

        if (!pinpointFieldInitialized) {

            pinpoint.setPosition(
                    new Pose2D(
                            DistanceUnit.INCH,
                            visionX,
                            visionY,
                            AngleUnit.DEGREES,
                            visionYaw
                    )
            );

            pinpoint.update();

            pinpointFieldInitialized = true;

            lastVisionUpdateTimeMillis = System.currentTimeMillis();

            localizationStatus = "INITIALIZED FROM LIMELIGHT";

            return;
        }

        // =====================================================
        // SUBSEQUENT VISION CORRECTIONS
        // =====================================================

        double visionAgeSeconds =
                Math.min(
                        Math.max(0.0, staleness / 1000.0),
                        MAX_VISION_EXTRAPOLATION_SECONDS
                );

        double velocityX =
                pinpoint.getVelX(DistanceUnit.INCH);

        double velocityY =
                pinpoint.getVelY(DistanceUnit.INCH);

        double headingVelocity =
                pinpoint.getHeadingVelocity(
                        UnnormalizedAngleUnit.DEGREES
                );

        visionX += velocityX * visionAgeSeconds;

        visionY += velocityY * visionAgeSeconds;

        visionYaw = wrapDegrees(
                visionYaw + headingVelocity * visionAgeSeconds
        );

        Pose2D currentPose = pinpoint.getPosition();

        double currentX =
                currentPose.getX(DistanceUnit.INCH);

        double currentY =
                currentPose.getY(DistanceUnit.INCH);

        double currentHeading =
                currentPose.getHeading(AngleUnit.DEGREES);

        double fusedX =
                currentX
                        + VISION_CORRECTION_GAIN
                        * (visionX - currentX);

        double fusedY =
                currentY
                        + VISION_CORRECTION_GAIN
                        * (visionY - currentY);

        double headingError =
                wrapDegrees(visionYaw - currentHeading);

        double fusedHeading =
                wrapDegrees(
                        currentHeading
                                + VISION_CORRECTION_GAIN * headingError
                );

        pinpoint.setPosition(
                new Pose2D(
                        DistanceUnit.INCH,
                        fusedX,
                        fusedY,
                        AngleUnit.DEGREES,
                        fusedHeading
                )
        );

        pinpoint.update();

        lastVisionUpdateTimeMillis = System.currentTimeMillis();

        localizationStatus = "LIMELIGHT + PINPOINT FUSION";
    }

    // =========================================================
    // TURRET POSITION HOLD
    // =========================================================

    private void lockTurret() {

        int currentPosition = turret.getCurrentPosition();

        turret.setTargetPosition(currentPosition);

        turret.setMode(DcMotor.RunMode.RUN_TO_POSITION);

        turret.setPower(TURRET_HOLD_POWER);

        turretWasMoving = false;
    }

    // =========================================================
    // AUTO AIM USING FIELD POSITION
    // =========================================================

    private void updateAutoAim() {

        if (!pinpointFieldInitialized || selectedHive == 0) {

            autoAimError = 0.0;
            autoAimPower = 0.0;

            autoAimDistance = 0.0;
            autoAimDistance3D = 0.0;

            autoAimDesiredTurretVelocity = 0.0;

            turret.setPower(0.0);

            return;
        }

        updateSelectedHiveCoordinates();

        Pose2D robotPose = pinpoint.getPosition();

        double robotX =
                robotPose.getX(DistanceUnit.INCH);

        double robotY =
                robotPose.getY(DistanceUnit.INCH);

        double robotHeading =
                robotPose.getHeading(AngleUnit.DEGREES);

        double dx = selectedHiveX - robotX;

        double dy = selectedHiveY - robotY;

        autoAimDistance =
                Math.sqrt(dx * dx + dy * dy);

        autoAimDistance3D =
                Math.sqrt(
                        dx * dx
                                + dy * dy
                                + (selectedHiveZ - botposeZ)
                                * (selectedHiveZ - botposeZ)
                );

        if (autoAimDistance < 1.0) {

            turret.setPower(0.0);

            autoAimError = 0.0;
            autoAimPower = 0.0;

            return;
        }

        autoAimFieldBearing =
                Math.toDegrees(
                        Math.atan2(dy, dx)
                );

        autoAimRelativeBearing =
                wrapDegrees(
                        autoAimFieldBearing - robotHeading
                );

        int turretTicks = turret.getCurrentPosition();

        double turretRotations =
                (turretTicks / TURRET_TICKS_PER_REV)
                        * TURRET_ANGLE_SIGN;

        double turretDegrees =
                turretRotations * 360.0;

        turretDegrees += TURRET_ZERO_OFFSET_DEGREES;

        autoAimError =
                wrapDegrees(
                        autoAimRelativeBearing - turretDegrees
                );

        double velocityX =
                pinpoint.getVelX(DistanceUnit.INCH);

        double velocityY =
                pinpoint.getVelY(DistanceUnit.INCH);

        double bearingRateRadians =
                (dy * velocityX - dx * velocityY)
                        / (autoAimDistance * autoAimDistance);

        autoAimTranslationBearingRate =
                Math.toDegrees(bearingRateRadians);

        double robotAngularVelocity =
                pinpoint.getHeadingVelocity(
                        UnnormalizedAngleUnit.DEGREES
                );

        autoAimDesiredTurretVelocity =
                autoAimTranslationBearingRate
                        - robotAngularVelocity;

        double proportionalTerm = 0.0;

        if (Math.abs(autoAimError) > AUTO_AIM_DEADBAND) {

            proportionalTerm =
                    autoAimError * AUTO_AIM_KP;
        }

        double velocityFeedforward =
                autoAimDesiredTurretVelocity
                        * AUTO_AIM_VELOCITY_FF;

        double rawPower =
                (proportionalTerm + velocityFeedforward)
                        * AUTO_AIM_DIRECTION;

        if (Math.abs(autoAimError) > AUTO_AIM_DEADBAND
                && Math.abs(rawPower) < AUTO_AIM_MIN_POWER) {

            double minimumDirection =
                    Math.signum(rawPower);

            if (minimumDirection == 0.0) {

                minimumDirection =
                        Math.signum(
                                AUTO_AIM_DIRECTION * autoAimError
                        );
            }

            rawPower =
                    minimumDirection * AUTO_AIM_MIN_POWER;
        }

        autoAimPower =
                clamp(
                        rawPower,
                        -AUTO_AIM_MAX_POWER,
                        AUTO_AIM_MAX_POWER
                );

        if (turret.getMode()
                != DcMotor.RunMode.RUN_USING_ENCODER) {

            turret.setMode(
                    DcMotor.RunMode.RUN_USING_ENCODER
            );
        }

        turret.setPower(autoAimPower);

        turretWasMoving = true;
    }

    // =========================================================
    // MAIN
    // =========================================================

    @Override
    public void runOpMode() {

        // =====================================================
        // HARDWARE MAPPING
        // =====================================================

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

        flower = hardwareMap.get(Servo.class, "flower");

        limelight = hardwareMap.get(
                Limelight3A.class,
                "limelight"
        );

        // =====================================================
        // MOTOR DIRECTIONS
        // =====================================================

        frontLeft.setDirection(DcMotor.Direction.REVERSE);
        backLeft.setDirection(DcMotor.Direction.REVERSE);

        frontRight.setDirection(DcMotor.Direction.FORWARD);
        backRight.setDirection(DcMotor.Direction.FORWARD);

        intake.setDirection(DcMotor.Direction.REVERSE);
        booster.setDirection(DcMotor.Direction.FORWARD);
        flywheel.setDirection(DcMotor.Direction.FORWARD);
        turret.setDirection(DcMotor.Direction.FORWARD);

        // =====================================================
        // MOTOR MODES
        // =====================================================

        frontLeft.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        frontRight.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        backLeft.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        backRight.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);

        intake.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        booster.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);

        flywheel.setMode(DcMotor.RunMode.RUN_USING_ENCODER);

        flywheel.setPIDFCoefficients(
                DcMotor.RunMode.RUN_USING_ENCODER,
                new PIDFCoefficients(
                        FLYWHEEL_P,
                        FLYWHEEL_I,
                        FLYWHEEL_D,
                        FLYWHEEL_F
                )
        );

        flywheel.setZeroPowerBehavior(
                DcMotor.ZeroPowerBehavior.FLOAT
        );

        flywheel.setPower(0.0);

        // =====================================================
        // TURRET INITIALIZATION
        // =====================================================

        turret.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);

        turret.setZeroPowerBehavior(
                DcMotor.ZeroPowerBehavior.BRAKE
        );

        int initialTurretPosition =
                turret.getCurrentPosition();

        turret.setTargetPosition(initialTurretPosition);

        turret.setMode(DcMotor.RunMode.RUN_TO_POSITION);

        turret.setPower(TURRET_HOLD_POWER);

        // =====================================================
        // ZERO POWER BEHAVIOR
        // =====================================================

        frontLeft.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        frontRight.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        backLeft.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        backRight.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);

        // =====================================================
        // FLOWER INITIALIZATION
        // =====================================================

        flowerPosition = FLOWER_UP_POSITION;

        flower.setPosition(flowerPosition);

        // =====================================================
        // LIMELIGHT INITIALIZATION
        // =====================================================

        limelight.pipelineSwitch(LOCALIZATION_PIPELINE);

        limelight.start();

        // =====================================================
        // TELEMETRY BEFORE START
        // =====================================================

        telemetry.addLine("BIOBUZZ V3 TELEOP INITIALIZED");

        telemetry.addData(
                "Flywheel Target RPM",
                FLYWHEEL_TARGET_RPM
        );

        telemetry.addData(
                "Flower Position",
                "%.2f",
                flowerPosition
        );

        telemetry.addData(
                "Limelight Pipeline",
                LOCALIZATION_PIPELINE
        );

        telemetry.addData(
                "Localization",
                "Waiting for first valid MT1 botpose"
        );

        telemetry.addLine("Alliance selection happens after START:");
        telemetry.addLine("Gamepad 2 X twice: BLUE");
        telemetry.addLine("Gamepad 2 B twice: RED");
        telemetry.addLine("Gamepad 2 Y: Toggle Auto Aim");
        telemetry.addLine("Gamepad 2 Left Stick X: Manual Turret");
        telemetry.addLine("Gamepad 1 X: Reset driver heading");
        telemetry.addLine("Gamepad 1/2 Right Bumper: Toggle Flower");

        telemetry.update();

        waitForStart();

        if (isStopRequested()) {

            limelight.stop();

            return;
        }

        // =====================================================
        // MAIN CONTROL LOOP
        // =====================================================

        while (opModeIsActive()) {

            // =================================================
            // ALLIANCE SELECTION
            // GAMEPAD 2: X TWICE = BLUE, B TWICE = RED
            // =================================================

            boolean allianceXPressed =
                    gamepad2.x && !previousAllianceX;

            boolean allianceBPressed =
                    gamepad2.b && !previousAllianceB;

            previousAllianceX = gamepad2.x;
            previousAllianceB = gamepad2.b;

            if (!allianceLocked) {

                if (allianceXPressed && allianceBPressed) {

                    candidateAlliance = Alliance.NONE;

                    consecutiveAlliancePresses = 0;

                } else if (allianceXPressed || allianceBPressed) {

                    Alliance pressedAlliance =
                            allianceXPressed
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

                        if (selectedAlliance == Alliance.BLUE) {

                            HIVE_1_TAGS = BLUE_HIVE_1_TAGS;
                            HIVE_2_TAGS = BLUE_HIVE_2_TAGS;

                        } else {

                            HIVE_1_TAGS = RED_HIVE_1_TAGS;
                            HIVE_2_TAGS = RED_HIVE_2_TAGS;
                        }

                        selectedHive = 0;
                        selectedTagCount = 0;

                        autoAimEnabled = false;

                        autoAimError = 0.0;
                        autoAimPower = 0.0;
                    }
                }
            }

            // =================================================
            // PINPOINT UPDATE
            // =================================================

            pinpoint.update();

            // =================================================
            // LIMELIGHT LOCALIZATION + PINPOINT CORRECTION
            // =================================================

            updateVisionLocalization();

            // =================================================
            // DRIVER HEADING RESET
            // GAMEPAD 1 X
            // =================================================

            boolean xPressed = gamepad1.x;

            if (xPressed && !previousX) {

                // Save the current absolute field heading as the
                // driver's new zero reference.
                //
                // Do not reset Pinpoint itself. Limelight needs
                // its absolute field heading for localization.

                driverHeadingOffsetDegrees =
                        pinpoint.getHeading(AngleUnit.DEGREES);
            }

            previousX = xPressed;

            // =================================================
            // DRIVER-RELATIVE HEADING
            // =================================================

            double absoluteHeading =
                    pinpoint.getHeading(AngleUnit.DEGREES);

            double heading =
                    wrapDegrees(
                            absoluteHeading - driverHeadingOffsetDegrees
                    );

            double headingRadians =
                    Math.toRadians(heading);

            // =================================================
            // FIELD-CENTRIC DRIVETRAIN
            // GAMEPAD 1
            // =================================================

            double y = -gamepad1.right_stick_y;

            double x = gamepad1.right_stick_x;

            double rx = gamepad1.left_stick_x;

            double rotX =
                    x * Math.cos(headingRadians)
                            + y * Math.sin(headingRadians);

            double rotY =
                    -x * Math.sin(headingRadians)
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

            // =================================================
            // INTAKE
            // GAMEPAD 1 + GAMEPAD 2
            // =================================================

            boolean gamepad1LeftTrigger =
                    gamepad1.left_trigger > 0.5;

            if (gamepad1LeftTrigger
                    && !previousGamepad1LeftTrigger) {

                gamepad1IntakeOn = !gamepad1IntakeOn;
            }

            previousGamepad1LeftTrigger =
                    gamepad1LeftTrigger;

            boolean gamepad2LeftTrigger =
                    gamepad2.left_trigger > 0.5;

            if (gamepad2LeftTrigger
                    && !previousGamepad2LeftTrigger) {

                gamepad2IntakeOn = !gamepad2IntakeOn;
            }

            previousGamepad2LeftTrigger =
                    gamepad2LeftTrigger;

            boolean intakeOn =
                    gamepad1IntakeOn || gamepad2IntakeOn;

            boolean intakeReverse =
                    gamepad1.left_bumper
                            || gamepad2.left_bumper;

            if (intakeReverse) {

                intake.setPower(-1.0);

            } else if (intakeOn) {

                intake.setPower(1.0);

            } else {

                intake.setPower(0.0);
            }

            // =================================================
            // BOOSTER
            // =================================================

            boolean boosterOn =
                    gamepad1.right_trigger > 0.5
                            || gamepad2.right_trigger > 0.5;

            double boosterPower;

            if (boosterOn) {

                boosterPower = BOOSTER_FORWARD_POWER;

            } else {

                boosterPower = BOOSTER_IDLE_REVERSE_POWER;
            }

            booster.setPower(boosterPower);

            // =================================================
            // FLYWHEEL PIDF
            // =================================================

            updateFlywheelController();

            double flywheelCurrentTPS =
                    flywheel.getVelocity();

            double flywheelCurrentRPM =
                    flywheelCurrentTPS
                            * 60.0
                            / FLYWHEEL_TICKS_PER_REV;

            double flywheelError =
                    FLYWHEEL_TARGET_TPS
                            - flywheelCurrentTPS;

            // =================================================
            // AUTO AIM TOGGLE
            // GAMEPAD 2 Y
            // =================================================

            boolean yPressed = gamepad2.y;

            if (yPressed && !previousY) {

                if (allianceLocked) {

                    autoAimEnabled = !autoAimEnabled;

                    if (autoAimEnabled) {

                        turret.setMode(
                                DcMotor.RunMode.RUN_USING_ENCODER
                        );

                        turret.setPower(0.0);

                        turretWasMoving = true;

                        selectedHive = 0;
                        selectedTagCount = 0;

                    } else {

                        lockTurret();
                    }
                }
            }

            previousY = yPressed;

            // =================================================
            // TURRET CONTROL
            // =================================================

            double turretInput = gamepad2.left_stick_x;

            if (autoAimEnabled) {

                updateAutoAim();

            } else {

                if (Math.abs(turretInput) > TURRET_DEADZONE) {

                    if (turret.getMode()
                            != DcMotor.RunMode.RUN_USING_ENCODER) {

                        turret.setMode(
                                DcMotor.RunMode.RUN_USING_ENCODER
                        );
                    }

                    turret.setPower(
                            -turretInput * TURRET_POWER
                    );

                    turretWasMoving = true;

                } else {

                    if (turretWasMoving) {

                        lockTurret();
                    }
                }
            }

            // =================================================
            // FLOWER SERVO TOGGLE
            // GAMEPAD 1 + GAMEPAD 2 RIGHT BUMPER
            // =================================================

            boolean rightBumperPressed =
                    gamepad1.right_bumper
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

            // =================================================
            // TURRET ENCODER CALCULATIONS
            // =================================================

            int turretTicks =
                    turret.getCurrentPosition();

            double motorRotations =
                    turretTicks / MOTOR_TICKS_PER_REV;

            double turretRotations =
                    (turretTicks / TURRET_TICKS_PER_REV)
                            * TURRET_ANGLE_SIGN;

            double turretDegrees =
                    turretRotations * 360.0;

            double turretHeading =
                    ((turretDegrees % 360.0) + 360.0) % 360.0;

            double motorVelocityTPS =
                    turret.getVelocity();

            double motorRPM =
                    motorVelocityTPS
                            * 60.0
                            / MOTOR_TICKS_PER_REV;

            double turretRPM =
                    (motorRPM / TURRET_GEAR_RATIO)
                            * TURRET_ANGLE_SIGN;

            double turretDegreesPerSecond =
                    turretRPM * 6.0;

            // =================================================
            // PINPOINT FIELD POSITION
            // =================================================

            double robotX =
                    pinpoint.getPosX(DistanceUnit.INCH);

            double robotY =
                    pinpoint.getPosY(DistanceUnit.INCH);

            double robotHeading =
                    pinpoint.getHeading(AngleUnit.DEGREES);

            double robotVelocityX =
                    pinpoint.getVelX(DistanceUnit.INCH);

            double robotVelocityY =
                    pinpoint.getVelY(DistanceUnit.INCH);

            double robotAngularVelocity =
                    pinpoint.getHeadingVelocity(
                            UnnormalizedAngleUnit.DEGREES
                    );

            // =================================================
            // TELEMETRY
            // =================================================

            telemetry.addLine("===== BIOBUZZ V3 =====");

            telemetry.addLine("===== DRIVETRAIN =====");

            telemetry.addData("Drive Mode", "FIELD CENTRIC");

            telemetry.addData(
                    "Field Heading",
                    "%.2f degrees",
                    heading
            );

            telemetry.addData("Front Left", "%.2f", frontLeftPower);
            telemetry.addData("Front Right", "%.2f", frontRightPower);
            telemetry.addData("Back Left", "%.2f", backLeftPower);
            telemetry.addData("Back Right", "%.2f", backRightPower);

            telemetry.addData("Drive Input X", "%.2f", rotX);
            telemetry.addData("Drive Input Y", "%.2f", rotY);

            telemetry.addLine("===== MECHANISMS =====");

            telemetry.addData("Intake", intakeOn ? "ON" : "OFF");

            telemetry.addData(
                    "Gamepad 1 Intake",
                    gamepad1IntakeOn ? "ON" : "OFF"
            );

            telemetry.addData(
                    "Gamepad 2 Intake",
                    gamepad2IntakeOn ? "ON" : "OFF"
            );

            telemetry.addData("Intake Reverse", intakeReverse);

            telemetry.addData(
                    "Booster",
                    boosterOn ? "FORWARD" : "IDLE REVERSE"
            );

            telemetry.addData("Booster Power", "%.2f", boosterPower);

            telemetry.addLine("===== FLYWHEEL PIDF =====");

            telemetry.addData(
                    "Controller",
                    "SDK RUN_USING_ENCODER"
            );

            telemetry.addData(
                    "Target RPM",
                    "%.1f",
                    FLYWHEEL_TARGET_RPM
            );

            telemetry.addData(
                    "Current RPM",
                    "%.1f",
                    flywheelCurrentRPM
            );

            telemetry.addData(
                    "Target TPS",
                    "%.2f",
                    FLYWHEEL_TARGET_TPS
            );

            telemetry.addData(
                    "Current TPS",
                    "%.2f",
                    flywheelCurrentTPS
            );

            telemetry.addData(
                    "Error TPS",
                    "%.2f",
                    flywheelError
            );

            telemetry.addData("P", FLYWHEEL_P);
            telemetry.addData("I", FLYWHEEL_I);
            telemetry.addData("D", FLYWHEEL_D);
            telemetry.addData("F", FLYWHEEL_F);

            telemetry.addLine("===== FIELD LOCALIZATION =====");

            telemetry.addData(
                    "Localization Status",
                    localizationStatus
            );

            telemetry.addData(
                    "Pinpoint Initialized",
                    pinpointFieldInitialized
            );

            telemetry.addData(
                    "Robot X",
                    "%.2f inches",
                    robotX
            );

            telemetry.addData(
                    "Robot Y",
                    "%.2f inches",
                    robotY
            );

            telemetry.addData(
                    "Robot Heading",
                    "%.2f degrees",
                    robotHeading
            );

            telemetry.addData(
                    "Robot Velocity X",
                    "%.2f in/s",
                    robotVelocityX
            );

            telemetry.addData(
                    "Robot Velocity Y",
                    "%.2f in/s",
                    robotVelocityY
            );

            telemetry.addData(
                    "Robot Angular Velocity",
                    "%.2f deg/s",
                    robotAngularVelocity
            );

            telemetry.addData(
                    "Raw Limelight X",
                    "%.2f inches",
                    botposeX
            );

            telemetry.addData(
                    "Raw Limelight Y",
                    "%.2f inches",
                    botposeY
            );

            telemetry.addData(
                    "Raw Limelight Z",
                    "%.2f inches",
                    botposeZ
            );

            telemetry.addData(
                    "Raw Limelight Yaw",
                    "%.2f degrees",
                    botposeYaw
            );

            telemetry.addData(
                    "Botpose Tags",
                    botposeTagCount
            );

            telemetry.addData(
                    "Botpose Average Distance",
                    "%.2f inches",
                    botposeAverageDistanceInches
            );

            telemetry.addData(
                    "Vision Correction Gain",
                    "%.2f",
                    VISION_CORRECTION_GAIN
            );

            telemetry.addLine("===== HIVE TARGET =====");

            telemetry.addData(
                    "Selected Hive",
                    selectedHive
            );

            telemetry.addData(
                    "Selected Tag Count",
                    selectedTagCount
            );

            telemetry.addData(
                    "Hive X",
                    "%.2f inches",
                    selectedHiveX
            );

            telemetry.addData(
                    "Hive Y",
                    "%.2f inches",
                    selectedHiveY
            );

            telemetry.addData(
                    "Hive Z",
                    "%.2f inches",
                    selectedHiveZ
            );

            telemetry.addData(
                    "Horizontal Distance",
                    "%.2f inches",
                    autoAimDistance
            );

            telemetry.addData(
                    "3D Distance",
                    "%.2f inches",
                    autoAimDistance3D
            );

            telemetry.addLine("===== TURRET =====");

            telemetry.addData(
                    "Turret Status",
                    autoAimEnabled
                            ? "FIELD-BASED AUTO AIM"
                            : turretWasMoving
                              ? "MANUAL MOVEMENT"
                              : "POSITION HOLD"
            );

            telemetry.addData(
                    "Auto Aim Enabled",
                    autoAimEnabled
            );

            telemetry.addData(
                    "Turret Input",
                    "%.2f",
                    turretInput
            );

            telemetry.addData(
                    "Encoder Ticks",
                    turretTicks
            );

            telemetry.addData(
                    "Motor Rotations",
                    "%.3f",
                    motorRotations
            );

            telemetry.addData(
                    "Turret Rotations",
                    "%.3f",
                    turretRotations
            );

            telemetry.addData(
                    "Total Turret Degrees",
                    "%.2f",
                    turretDegrees
            );

            telemetry.addData(
                    "Turret Heading",
                    "%.2f",
                    turretHeading
            );

            telemetry.addData(
                    "Motor RPM",
                    "%.2f",
                    motorRPM
            );

            telemetry.addData(
                    "Turret RPM",
                    "%.2f",
                    turretRPM
            );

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

            telemetry.addLine("===== FIELD-BASED AUTO AIM =====");

            telemetry.addData(
                    "Auto Aim",
                    autoAimEnabled ? "ON" : "OFF"
            );

            telemetry.addData(
                    "Field Bearing",
                    "%.2f degrees",
                    autoAimFieldBearing
            );

            telemetry.addData(
                    "Relative Bearing",
                    "%.2f degrees",
                    autoAimRelativeBearing
            );

            telemetry.addData(
                    "Turret Error",
                    "%.2f degrees",
                    autoAimError
            );

            telemetry.addData(
                    "Translation Bearing Rate",
                    "%.2f deg/s",
                    autoAimTranslationBearingRate
            );

            telemetry.addData(
                    "Desired Turret Velocity",
                    "%.2f deg/s",
                    autoAimDesiredTurretVelocity
            );

            telemetry.addData(
                    "Auto Aim Power",
                    "%.3f",
                    autoAimPower
            );

            telemetry.addData(
                    "Aim Status",
                    !autoAimEnabled
                            ? "DISABLED"
                            : !pinpointFieldInitialized
                              ? "WAITING FOR LOCALIZATION"
                              : selectedHive == 0
                                ? "WAITING FOR HIVE"
                                : Math.abs(autoAimError) <= AUTO_AIM_DEADBAND
                                  ? "CENTERED"
                                  : "ALIGNING"
            );

            telemetry.addLine("===== FLOWER SERVO =====");

            telemetry.addData(
                    "Flower State",
                    flowerPosition == FLOWER_UP_POSITION
                            ? "UP"
                            : "DOWN"
            );

            telemetry.addData(
                    "Flower Position",
                    "%.2f",
                    flowerPosition
            );

            telemetry.addLine("===== ALLIANCE SELECTION =====");

            telemetry.addData(
                    "Alliance",
                    allianceLocked
                            ? selectedAlliance.name()
                            : "NOT LOCKED"
            );

            telemetry.addData(
                    "Alliance Input",
                    allianceLocked
                            ? "LOCKED"
                            : candidateAlliance == Alliance.NONE
                              ? "G2 X twice = BLUE | G2 B twice = RED"
                              : candidateAlliance.name()
                                + " selected once; press same button again"
            );

            telemetry.addLine("===== CONTROLLER MAP =====");

            telemetry.addData(
                    "Gamepad 1",
                    "Drive + Heading Reset + Intake + Booster + Flower"
            );

            telemetry.addData(
                    "Gamepad 2",
                    "Alliance + Intake + Booster + Turret + Auto Aim + Flower"
            );

            telemetry.addData(
                    "Gamepad 2 X / B",
                    "Select BLUE / RED (press twice to lock)"
            );

            telemetry.addData(
                    "Gamepad 2 Y",
                    "Toggle Auto Aim (after alliance lock)"
            );

            telemetry.addData(
                    "Gamepad 2 Left Stick X",
                    "Manual Turret (Auto Aim OFF)"
            );

            telemetry.addData(
                    "Gamepad 1/2 Right Bumper",
                    "Toggle Flower"
            );

            telemetry.update();
        }

        // =====================================================
        // STOP ALL MOTORS
        // =====================================================

        frontLeft.setPower(0.0);
        frontRight.setPower(0.0);
        backLeft.setPower(0.0);
        backRight.setPower(0.0);

        intake.setPower(0.0);
        booster.setPower(0.0);
        flywheel.setPower(0.0);
        turret.setPower(0.0);

        limelight.stop();
    }
}