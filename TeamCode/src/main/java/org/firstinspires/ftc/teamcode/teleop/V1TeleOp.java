package org.firstinspires.ftc.teamcode.teleop;

import com.qualcomm.hardware.gobilda.GoBildaPinpointDriver;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.eventloop.opmode.Disabled;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.Servo;

import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;

@TeleOp(name = "V1TeleOp", group = "Competition")
@Disabled
public class V1TeleOp extends LinearOpMode {

    // ==============================
    // DRIVETRAIN
    // ==============================

    private DcMotor frontLeft;
    private DcMotor frontRight;
    private DcMotor backLeft;
    private DcMotor backRight;

    // ==============================
    // MECHANISMS
    // ==============================

    private DcMotor intake;
    private DcMotor booster;
    private DcMotorEx flywheel;

    // ==============================
    // TURRET
    // ==============================

    private DcMotorEx turret;

    // ==============================
    // PINPOINT
    // ==============================

    private GoBildaPinpointDriver pinpoint;

    private boolean previousX = false;

    // ==============================
    // FLOWER SERVO
    // ==============================

    private Servo flower;

    private static final double FLOWER_UP_POSITION = 0.6;
    private static final double FLOWER_DOWN_POSITION = 0.2;

    private double flowerPosition = FLOWER_UP_POSITION;
    private boolean previousRightBumper = false;

    // ==============================
    // BOOSTER SETTINGS
    // ==============================

    private static final double BOOSTER_FORWARD_POWER = 1.0;
    private static final double BOOSTER_IDLE_REVERSE_POWER = -0.1;

    // ==============================
    // CUSTOM FLYWHEEL PIDF SETTINGS
    // Same Java-side gains as CustomPIDFTuner; not REV Hub PIDF values.
    // ==============================

    private static final double FLYWHEEL_TICKS_PER_REV = 28.0;
    private static final double FLYWHEEL_TARGET_RPM = 2800.0;

    private static final double FLYWHEEL_TARGET_TPS =
            FLYWHEEL_TARGET_RPM * FLYWHEEL_TICKS_PER_REV / 60.0;

    private static final double FLYWHEEL_P = 0.00020;
    private static final double FLYWHEEL_I = 0.0;
    private static final double FLYWHEEL_D = 0.0;
    private static final double FLYWHEEL_F = 0.00040;

    private static final double MAX_FLYWHEEL_POWER = 0.85;
    private static final double VELOCITY_FILTER_TAU_SEC = 0.045;

    private long previousFlywheelLoopNs = 0;
    private double flywheelLoopDt = 0.02;
    private double flywheelRawTPS = 0.0;
    private double flywheelFilteredTPS = 0.0;
    private double previousFlywheelFilteredTPS = 0.0;
    private boolean flywheelFilterInitialized = false;

    private double flywheelIntegralError = 0.0;
    private double flywheelPOutput = 0.0;
    private double flywheelIOutput = 0.0;
    private double flywheelDOutput = 0.0;
    private double flywheelFOutput = 0.0;
    private double flywheelRequestedPower = 0.0;
    private double flywheelAppliedPower = 0.0;

    // ==============================
    // TURRET SETTINGS
    // ==============================

    private static final double TURRET_POWER = 0.35;
    private static final double TURRET_HOLD_POWER = 0.5;
    private static final double TURRET_DEADZONE = 0.05;

    private static final double MOTOR_TICKS_PER_REV = 384.5;
    private static final double TURRET_GEAR_RATIO = 2.75;

    private static final double TURRET_TICKS_PER_REV =
            MOTOR_TICKS_PER_REV * TURRET_GEAR_RATIO;

    private static final double TURRET_ANGLE_SIGN = 1.0;

    private boolean turretWasMoving = false;

    // ==============================
    // INTAKE SETTINGS
    // ==============================

    private boolean gamepad1IntakeOn = false;
    private boolean gamepad2IntakeOn = false;

    private boolean previousGamepad1LeftTrigger = false;
    private boolean previousGamepad2LeftTrigger = false;

    // ==============================
    // CUSTOM FLYWHEEL PIDF CONTROLLER
    // ==============================

    private double clamp(double value, double min, double max) {
        return Math.max(min, Math.min(max, value));
    }

    private void updateFlywheelController() {
        long now = System.nanoTime();

        if (previousFlywheelLoopNs != 0) {
            flywheelLoopDt = clamp(
                    (now - previousFlywheelLoopNs) / 1e9,
                    0.002,
                    0.100
            );
        }
        previousFlywheelLoopNs = now;

        // Encoder velocity is readable in RUN_WITHOUT_ENCODER.
        // The Hub's built-in closed-loop velocity controller is not used.
        flywheelRawTPS = flywheel.getVelocity();

        if (!flywheelFilterInitialized) {
            flywheelFilteredTPS = flywheelRawTPS;
            previousFlywheelFilteredTPS = flywheelRawTPS;
            flywheelFilterInitialized = true;
        } else {
            double alpha = flywheelLoopDt
                    / (VELOCITY_FILTER_TAU_SEC + flywheelLoopDt);
            flywheelFilteredTPS += alpha
                    * (flywheelRawTPS - flywheelFilteredTPS);
        }

        double errorTPS = FLYWHEEL_TARGET_TPS - flywheelFilteredTPS;

        // PIDF = P*error + I*integral - D*d(measured speed)/dt + F*target.
        // Derivative on measured speed avoids derivative kick on target changes.
        flywheelPOutput = FLYWHEEL_P * errorTPS;
        flywheelFOutput = FLYWHEEL_F * FLYWHEEL_TARGET_TPS;

        double candidateIntegral =
                flywheelIntegralError + errorTPS * flywheelLoopDt;
        double candidateIOutput =
                clamp(FLYWHEEL_I * candidateIntegral, -0.20, 0.20);
        double candidateDOutput =
                -FLYWHEEL_D
                        * (flywheelFilteredTPS - previousFlywheelFilteredTPS)
                        / flywheelLoopDt;
        double candidateTotal =
                flywheelFOutput + flywheelPOutput
                        + candidateIOutput + candidateDOutput;

        // Conditional integration prevents integral windup at the power limit.
        if ((candidateTotal >= 0 && candidateTotal <= MAX_FLYWHEEL_POWER)
                || (candidateTotal > MAX_FLYWHEEL_POWER && errorTPS < 0)
                || (candidateTotal < 0 && errorTPS > 0)) {
            flywheelIntegralError = candidateIntegral;
        }

        flywheelIOutput =
                clamp(FLYWHEEL_I * flywheelIntegralError, -0.20, 0.20);
        flywheelDOutput = candidateDOutput;
        flywheelRequestedPower =
                flywheelFOutput + flywheelPOutput
                        + flywheelIOutput + flywheelDOutput;
        flywheelAppliedPower =
                clamp(flywheelRequestedPower, 0.0, MAX_FLYWHEEL_POWER);

        flywheel.setPower(flywheelAppliedPower);
        previousFlywheelFilteredTPS = flywheelFilteredTPS;
    }

    // ==============================
    // MAIN
    // ==============================

    @Override
    public void runOpMode() {

        // ==============================
        // HARDWARE MAPPING
        // ==============================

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

        // ==============================
        // MOTOR DIRECTIONS
        // ==============================

        frontLeft.setDirection(DcMotor.Direction.REVERSE);
        backLeft.setDirection(DcMotor.Direction.REVERSE);

        frontRight.setDirection(DcMotor.Direction.FORWARD);
        backRight.setDirection(DcMotor.Direction.FORWARD);

        intake.setDirection(DcMotor.Direction.REVERSE);
        booster.setDirection(DcMotor.Direction.FORWARD);
        flywheel.setDirection(DcMotor.Direction.FORWARD);
        turret.setDirection(DcMotor.Direction.FORWARD);

        // ==============================
        // MOTOR MODES
        // ==============================

        frontLeft.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        frontRight.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        backLeft.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        backRight.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);

        intake.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        booster.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);

        flywheel.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        flywheel.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);
        flywheel.setPower(0);

        // ==============================
        // TURRET INITIALIZATION
        // ==============================

        turret.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);

        turret.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);

        // Record the starting position.
        int initialTurretPosition = turret.getCurrentPosition();

        // Lock the turret at its starting position.
        turret.setTargetPosition(initialTurretPosition);
        turret.setMode(DcMotor.RunMode.RUN_TO_POSITION);
        turret.setPower(TURRET_HOLD_POWER);

        // ==============================
        // ZERO POWER BEHAVIOR
        // ==============================

        frontLeft.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        frontRight.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        backLeft.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        backRight.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);

        // ==============================
        // FLOWER INITIALIZATION
        // ==============================

        flowerPosition = FLOWER_UP_POSITION;
        flower.setPosition(flowerPosition);

        // ==============================
        // PINPOINT INITIALIZATION
        // ==============================

        // Keep robot stationary during initialization.
        // Pinpoint heading is used for field-centric driving.

        // ==============================
        // FLYWHEEL STARTUP
        // ==============================

        // Custom controller begins maintaining the target after start.

        telemetry.addLine("V1TeleOp Initialized");
        telemetry.addData("Flywheel Target RPM", FLYWHEEL_TARGET_RPM);
        telemetry.addData("Flower Position", "%.2f", flowerPosition);
        telemetry.addLine("Gamepad 1: Drivetrain + Mechanisms");
        telemetry.addLine("Gamepad 2: Intake + Booster + Turret");
        telemetry.addLine("Turret: Gamepad 2 Left Stick X");
        telemetry.addLine("Turret: Automatic Position Hold Enabled");
        telemetry.addLine("Flower: Gamepad 1 RB");
        telemetry.update();

        waitForStart();

        if (isStopRequested()) return;

        // ==============================
        // MAIN CONTROL LOOP
        // ==============================

        while (opModeIsActive()) {

            // ==============================
            // PINPOINT HEADING
            // ==============================

            pinpoint.update();

            boolean xPressed = gamepad1.x;

            if (xPressed && !previousX) {
                pinpoint.setHeading(0, AngleUnit.DEGREES);
            }

            previousX = xPressed;

            double heading = pinpoint.getHeading(AngleUnit.DEGREES);
            double headingRadians = Math.toRadians(heading);

            // ==============================
            // FIELD-CENTRIC DRIVETRAIN
            // GAMEPAD 1
            // ==============================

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
                    Math.abs(rotY) + Math.abs(rotX) + Math.abs(rx),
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

            // ==============================
            // INTAKE
            // GAMEPAD 1 + GAMEPAD 2
            // ==============================

            boolean gamepad1LeftTrigger =
                    gamepad1.left_trigger > 0.5;

            if (gamepad1LeftTrigger && !previousGamepad1LeftTrigger) {
                gamepad1IntakeOn = !gamepad1IntakeOn;
            }

            previousGamepad1LeftTrigger = gamepad1LeftTrigger;

            boolean gamepad2LeftTrigger =
                    gamepad2.left_trigger > 0.5;

            if (gamepad2LeftTrigger && !previousGamepad2LeftTrigger) {
                gamepad2IntakeOn = !gamepad2IntakeOn;
            }

            previousGamepad2LeftTrigger = gamepad2LeftTrigger;

            boolean intakeOn =
                    gamepad1IntakeOn || gamepad2IntakeOn;

            boolean intakeReverse =
                    gamepad1.left_bumper || gamepad2.left_bumper;

            if (intakeReverse) {
                intake.setPower(-1.0);
            } else if (intakeOn) {
                intake.setPower(1.0);
            } else {
                intake.setPower(0);
            }

            // ==============================
            // BOOSTER
            // GAMEPAD 1 + GAMEPAD 2
            // ==============================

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

            // ==============================
            // CUSTOM FLYWHEEL PIDF VELOCITY CONTROL
            // ==============================

            updateFlywheelController();

            double flywheelCurrentTPS = flywheelFilteredTPS;
            double flywheelCurrentRPM =
                    flywheelCurrentTPS * 60.0 / FLYWHEEL_TICKS_PER_REV;
            double flywheelError =
                    FLYWHEEL_TARGET_TPS - flywheelCurrentTPS;

            // ==============================
            // TURRET CONTROLS
            // GAMEPAD 2 LEFT STICK X
            // ==============================

            double turretInput = gamepad2.left_stick_x;

            if (Math.abs(turretInput) > TURRET_DEADZONE) {

                // Switch to manual control.

                if (turret.getMode() != DcMotor.RunMode.RUN_USING_ENCODER) {
                    turret.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
                }

                // Reduced manual movement sensitivity.

                turret.setPower(-turretInput * TURRET_POWER);

                turretWasMoving = true;

            } else {

                // When the joystick is released, lock the current position.

                if (turretWasMoving) {

                    int stoppingPosition = turret.getCurrentPosition();

                    turret.setTargetPosition(stoppingPosition);
                    turret.setMode(DcMotor.RunMode.RUN_TO_POSITION);
                    turret.setPower(TURRET_HOLD_POWER);

                    turretWasMoving = false;
                }
            }

            // ==============================
            // FLOWER SERVO TOGGLE
            // GAMEPAD 1 RIGHT BUMPER
            // ==============================

            boolean rightBumperPressed = gamepad1.right_bumper;

            if (rightBumperPressed && !previousRightBumper) {

                if (flowerPosition == FLOWER_UP_POSITION) {
                    flowerPosition = FLOWER_DOWN_POSITION;
                } else {
                    flowerPosition = FLOWER_UP_POSITION;
                }

                flower.setPosition(flowerPosition);
            }

            previousRightBumper = rightBumperPressed;

            // ==============================
            // TURRET ENCODER CALCULATIONS
            // ==============================

            int turretTicks = turret.getCurrentPosition();

            double motorRotations =
                    turretTicks / MOTOR_TICKS_PER_REV;

            double turretRotations =
                    (turretTicks / TURRET_TICKS_PER_REV)
                            * TURRET_ANGLE_SIGN;

            double turretDegrees = turretRotations * 360.0;

            double turretHeading =
                    ((turretDegrees % 360.0) + 360.0) % 360.0;

            double motorVelocityTPS = turret.getVelocity();

            double motorRPM =
                    motorVelocityTPS * 60.0 / MOTOR_TICKS_PER_REV;

            double turretRPM =
                    (motorRPM / TURRET_GEAR_RATIO)
                            * TURRET_ANGLE_SIGN;

            double turretDegreesPerSecond =
                    turretRPM * 6.0;

            // ==============================
            // TELEMETRY
            // ==============================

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
            telemetry.addData("Gamepad 1 Intake", gamepad1IntakeOn ? "ON" : "OFF");
            telemetry.addData("Gamepad 2 Intake", gamepad2IntakeOn ? "ON" : "OFF");

            telemetry.addData("Intake Reverse", intakeReverse);

            telemetry.addData(
                    "Booster",
                    boosterOn ? "FORWARD" : "IDLE REVERSE"
            );

            telemetry.addData("Booster Power", "%.2f", boosterPower);
            telemetry.addData("Gamepad 1 Booster", gamepad1.right_trigger > 0.5);
            telemetry.addData("Gamepad 2 Booster", gamepad2.right_trigger > 0.5);

            telemetry.addData("Flywheel Target RPM", "%.1f", FLYWHEEL_TARGET_RPM);
            telemetry.addData("Flywheel Current RPM", "%.1f", flywheelCurrentRPM);
            telemetry.addData("Flywheel Target TPS", "%.2f", FLYWHEEL_TARGET_TPS);
            telemetry.addData("Flywheel Current TPS", "%.2f", flywheelCurrentTPS);
            telemetry.addData("Flywheel Error TPS", "%.2f", flywheelError);

            telemetry.addData("Flywheel P", FLYWHEEL_P);
            telemetry.addData("Flywheel I", FLYWHEEL_I);
            telemetry.addData("Flywheel D", FLYWHEEL_D);
            telemetry.addData("Flywheel F", FLYWHEEL_F);
            telemetry.addData("Flywheel Output", "%.3f / %.2f max",
                    flywheelAppliedPower, MAX_FLYWHEEL_POWER);
            telemetry.addData("PIDF Contributions", "P %.3f | I %.3f | D %.3f | F %.3f",
                    flywheelPOutput, flywheelIOutput, flywheelDOutput, flywheelFOutput);
            telemetry.addData("Flywheel Raw RPM", "%.1f",
                    flywheelRawTPS * 60.0 / FLYWHEEL_TICKS_PER_REV);
            telemetry.addData("Flywheel Loop", "%.1f ms", flywheelLoopDt * 1000.0);

            telemetry.addLine("===== TURRET =====");

            telemetry.addData(
                    "Turret Status",
                    turretWasMoving ? "MANUAL MOVEMENT" : "POSITION HOLD"
            );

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
                    "Turret Ticks/Revolution",
                    "%.2f",
                    TURRET_TICKS_PER_REV
            );

            telemetry.addLine("===== FLOWER SERVO =====");

            telemetry.addData(
                    "Flower State",
                    flowerPosition == FLOWER_UP_POSITION ? "UP" : "DOWN"
            );

            telemetry.addData("Flower Position", "%.2f", flowerPosition);
            telemetry.addData("Flower Control", "Gamepad 1 RB: Toggle");

            telemetry.addLine("===== PINPOINT IMU =====");

            telemetry.addData("Robot Heading", "%.2f degrees", heading);
            telemetry.addData("Reset Heading", "Gamepad 1 X");

            telemetry.addLine("===== CONTROLLER MAP =====");
            telemetry.addData("Gamepad 1", "Drive + Intake + Booster + Flower");
            telemetry.addData("Gamepad 2", "Intake + Booster + Turret");

            telemetry.update();
        }

        // ==============================
        // STOP ALL MOTORS
        // ==============================

        frontLeft.setPower(0);
        frontRight.setPower(0);
        backLeft.setPower(0);
        backRight.setPower(0);

        intake.setPower(0);
        booster.setPower(0);
        flywheel.setPower(0);
        turret.setPower(0);
    }
}