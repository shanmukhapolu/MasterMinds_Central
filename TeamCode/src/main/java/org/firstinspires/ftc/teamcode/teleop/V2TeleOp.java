
package org.firstinspires.ftc.teamcode.teleop;

import com.qualcomm.hardware.gobilda.GoBildaPinpointDriver;
import com.qualcomm.hardware.limelightvision.LLResult;
import com.qualcomm.hardware.limelightvision.LLResultTypes;
import com.qualcomm.hardware.limelightvision.Limelight3A;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.eventloop.opmode.Disabled;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.PIDFCoefficients;
import com.qualcomm.robotcore.hardware.Servo;

import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;

import java.util.List;

@TeleOp(name = "BioBuzz Dec 6 Teleop", group = "Competition")
public class V2TeleOp extends LinearOpMode {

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

    private boolean turretWasMoving = false;

    // =========================================================
    // LIMELIGHT AUTO AIM
    // =========================================================

    private Limelight3A limelight;

    private static final int APRILTAG_PIPELINE = 9;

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

    private enum Alliance {
        NONE,
        BLUE,
        RED
    }

    private Alliance candidateAlliance = Alliance.NONE;
    private Alliance selectedAlliance = Alliance.NONE;
    private int consecutiveAlliancePresses = 0;
    private boolean allianceLocked = false;

    private boolean autoAimEnabled = false;
    private boolean previousY = false;
    private boolean previousAllianceX = false;
    private boolean previousAllianceB = false;

    // These are retained from the working V1TeleOpAutoAim.
    private static final double AUTO_AIM_DEADBAND = 1.0;
    private static final double AUTO_AIM_KP = 0.018;
    private static final double AUTO_AIM_MIN_POWER = 0.07;
    private static final double AUTO_AIM_MAX_POWER = 0.25;
    private static final double AUTO_AIM_DIRECTION = -1.0;

    private double autoAimError = 0.0;
    private double autoAimPower = 0.0;

    private int selectedHive = 0;
    private int selectedTagCount = 0;

    // =========================================================
    // PINPOINT
    // =========================================================

    private GoBildaPinpointDriver pinpoint;

    private boolean previousX = false;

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
    // APRILTAG CLUSTER DATA
    // =========================================================

    private static class ClusterData {

        int count = 0;

        double totalArea = 0.0;
        double totalX = 0.0;

        void add(double x, double area) {

            count++;

            totalArea += area;
            totalX += x;
        }

        double getCenterX() {

            if (count == 0) {
                return 0.0;
            }

            return totalX / count;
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
    // LIMELIGHT AUTO AIM
    // =========================================================

    private void updateAutoAim() {

        LLResult result = limelight.getLatestResult();

        ClusterData hive1 = new ClusterData();
        ClusterData hive2 = new ClusterData();

        boolean validResult =
                result != null && result.isValid();

        if (validResult) {

            List<LLResultTypes.FiducialResult> detections =
                    result.getFiducialResults();

            for (LLResultTypes.FiducialResult detection : detections) {

                int id = detection.getFiducialId();

                double targetX = detection.getTargetXDegrees();

                double area = detection.getTargetArea();

                // Keep the two hive groups separate.
                if (containsTag(id, HIVE_1_TAGS)) {

                    hive1.add(targetX, area);

                } else if (containsTag(id, HIVE_2_TAGS)) {

                    hive2.add(targetX, area);
                }
            }
        }

        // Select one hive.
        ClusterData selectedCluster = null;

        if (hive1.count == 0 && hive2.count == 0) {

            selectedHive = 0;
            selectedTagCount = 0;

        } else if (hive1.count > hive2.count) {

            selectedCluster = hive1;
            selectedHive = 1;

        } else if (hive2.count > hive1.count) {

            selectedCluster = hive2;
            selectedHive = 2;

        } else {

            // If tag counts are equal, use combined target area.
            if (hive1.totalArea >= hive2.totalArea) {

                selectedCluster = hive1;
                selectedHive = 1;

            } else {

                selectedCluster = hive2;
                selectedHive = 2;
            }
        }

        // No recognized AprilTags.
        if (selectedCluster == null) {

            autoAimError = 0.0;
            autoAimPower = 0.0;

            // Stop turret movement until a valid target is found.
            turret.setPower(0.0);

            return;
        }

        selectedTagCount = selectedCluster.count;

        // Calculate average horizontal angular offset.
        double hiveCenterX = selectedCluster.getCenterX();

        autoAimError = hiveCenterX;

        // Proportional control.
        if (Math.abs(autoAimError) <= AUTO_AIM_DEADBAND) {

            autoAimPower = 0.0;

        } else {

            autoAimPower =
                    autoAimError
                            * AUTO_AIM_KP
                            * AUTO_AIM_DIRECTION;

            // Minimum power to overcome friction.
            if (Math.abs(autoAimPower) < AUTO_AIM_MIN_POWER) {

                autoAimPower =
                        Math.signum(autoAimPower)
                                * AUTO_AIM_MIN_POWER;
            }

            // Limit maximum turret power.
            autoAimPower = Math.max(
                    -AUTO_AIM_MAX_POWER,
                    Math.min(AUTO_AIM_MAX_POWER, autoAimPower)
            );
        }

        // Switch to open-loop turret control.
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

        // Use the SDK velocity controller with the tuned PIDF values.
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

        int initialTurretPosition = turret.getCurrentPosition();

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

        limelight.pipelineSwitch(APRILTAG_PIPELINE);
        limelight.start();

        // =====================================================
        // TELEMETRY BEFORE START
        // =====================================================

        telemetry.addLine("V2TeleOp Initialized");

        telemetry.addData(
                "Flywheel Target RPM",
                FLYWHEEL_TARGET_RPM
        );

        telemetry.addData(
                "Flower Position",
                "%.2f",
                flowerPosition
        );

        telemetry.addData("Auto Aim", "OFF");

        telemetry.addData(
                "Limelight Pipeline",
                APRILTAG_PIPELINE
        );

        telemetry.addLine("Alliance selection happens after START:");
        telemetry.addLine("Gamepad 2 X twice: BLUE | B twice: RED");
        telemetry.addLine("Gamepad 2 Y: Toggle Auto Aim (after alliance lock)");
        telemetry.addLine("Gamepad 2 Left Stick X: Manual Turret");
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

                    // Ignore simultaneous alliance selections.
                    candidateAlliance = Alliance.NONE;
                    consecutiveAlliancePresses = 0;

                } else if (allianceXPressed || allianceBPressed) {

                    Alliance pressedAlliance =
                            allianceXPressed ? Alliance.BLUE : Alliance.RED;

                    if (pressedAlliance == candidateAlliance) {

                        consecutiveAlliancePresses++;

                    } else {

                        candidateAlliance = pressedAlliance;
                        consecutiveAlliancePresses = 1;
                    }

                    // The same alliance button must be pressed twice
                    // consecutively before the selection is locked.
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
            // PINPOINT HEADING
            // =================================================

            pinpoint.update();

            boolean xPressed = gamepad1.x;

            if (xPressed && !previousX) {

                pinpoint.setHeading(
                        0,
                        AngleUnit.DEGREES
                );
            }

            previousX = xPressed;

            double heading =
                    pinpoint.getHeading(AngleUnit.DEGREES);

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
            // GAMEPAD 1 + GAMEPAD 2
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
            // FLYWHEEL PIDF VELOCITY CONTROL
            // =================================================

            updateFlywheelController();

            double flywheelCurrentTPS = flywheel.getVelocity();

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

                // Autoaim is unavailable until an alliance is confirmed.
                if (allianceLocked) {

                    autoAimEnabled = !autoAimEnabled;

                    if (autoAimEnabled) {

                        // Enable Limelight-controlled turret movement.
                        turret.setMode(
                                DcMotor.RunMode.RUN_USING_ENCODER
                        );

                        turret.setPower(0.0);

                        turretWasMoving = true;

                        selectedHive = 0;
                        selectedTagCount = 0;

                    } else {

                        // Disable auto aim and hold current position.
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

                // Limelight AprilTags control the turret.
                updateAutoAim();

            } else {

                // Manual turret control.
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

                    // Hold the position when the stick is released.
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

            int turretTicks = turret.getCurrentPosition();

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
            // TELEMETRY
            // =================================================

            telemetry.addLine("===== DRIVETRAIN =====");

            telemetry.addData("Drive Mode", "FIELD CENTRIC");
            telemetry.addData("Field Heading", "%.2f degrees", heading);

            telemetry.addData("Front Left", "%.2f", frontLeftPower);
            telemetry.addData("Front Right", "%.2f", frontRightPower);
            telemetry.addData("Back Left", "%.2f", backLeftPower);
            telemetry.addData("Back Right", "%.2f", backRightPower);

            telemetry.addData("Field X", "%.2f", rotX);
            telemetry.addData("Field Y", "%.2f", rotY);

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

            telemetry.addLine("===== TURRET =====");

            telemetry.addData(
                    "Turret Status",
                    autoAimEnabled ? "AUTO AIM"
                            : turretWasMoving ? "MANUAL MOVEMENT"
                              : "POSITION HOLD"
            );

            telemetry.addData("Auto Aim Enabled", autoAimEnabled);

            telemetry.addData("Turret Input", "%.2f", turretInput);
            telemetry.addData("Turret Manual Power", TURRET_POWER);
            telemetry.addData("Turret Hold Power", TURRET_HOLD_POWER);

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

            telemetry.addLine("===== LIMELIGHT AUTO AIM =====");

            telemetry.addData("Camera", "Limelight 3A");
            telemetry.addData("Pipeline", APRILTAG_PIPELINE);

            telemetry.addData(
                    "Auto Aim",
                    autoAimEnabled ? "ON" : "OFF"
            );

            telemetry.addData(
                    "Selected Hive",
                    selectedHive == 1
                            ? "HIVE 1 (" + (selectedAlliance == Alliance.BLUE
                                            ? "38-41" : "30-33") + ")"
                            : selectedHive == 2
                              ? "HIVE 2 (" + (selectedAlliance == Alliance.BLUE
                                              ? "42-45" : "34-37") + ")"
                              : "NONE"
            );

            telemetry.addData("Tags Detected", selectedTagCount);

            telemetry.addData(
                    "Horizontal Error",
                    "%.2f degrees",
                    autoAimError
            );

            telemetry.addData(
                    "Auto Aim Power",
                    "%.3f",
                    autoAimPower
            );

            telemetry.addData(
                    "Aim Status",
                    !autoAimEnabled ? "DISABLED"
                            : selectedTagCount == 0 ? "NO APRILTAGS"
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

            telemetry.addData(
                    "Flower Control",
                    "Gamepad 1/2 RB: Toggle"
            );

            telemetry.addLine("===== PINPOINT IMU =====");

            telemetry.addData(
                    "Robot Heading",
                    "%.2f degrees",
                    heading
            );

            telemetry.addData(
                    "Reset Heading",
                    "Gamepad 1 X"
            );

            telemetry.addLine("===== ALLIANCE SELECTION =====");

            telemetry.addData(
                    "Alliance",
                    allianceLocked ? selectedAlliance.name() : "NOT LOCKED"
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