
package org.firstinspires.ftc.teamcode.testing;

import com.qualcomm.hardware.rev.RevHubOrientationOnRobot;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.eventloop.opmode.Disabled;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.IMU;
import com.qualcomm.robotcore.hardware.Servo;

import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;

@Disabled
@TeleOp(name = "TurretPositionTest", group = "Test")
public class TurretPositionTest extends LinearOpMode {

    // Drivetrain
    private DcMotor frontLeft;
    private DcMotor frontRight;
    private DcMotor backLeft;
    private DcMotor backRight;

    // Turret
    private Servo turret;

    // IMU
    private IMU imu;

    // Turret calibration
    private static final double TURRET_MIN = 0.22;
    private static final double TURRET_MAX = 0.829;
    private static final double TURRET_CENTER = 0.53;

    // Based on the assumption that the two endpoints
    // represent equivalent orientations one revolution apart.
    private static final double SERVO_UNITS_PER_DEGREE =
            (TURRET_MAX - TURRET_MIN) / 360.0;

    // Manual adjustment per D-pad press
    private static final double MANUAL_STEP = 0.01;

    // Change this to -1 if turret compensation goes the wrong way.
    private static final double TURRET_DIRECTION = 1.0;

    private double turretPosition = TURRET_CENTER;

    private double previousHeading = 0.0;

    private boolean previousDpadLeft = false;
    private boolean previousDpadRight = false;

    @Override
    public void runOpMode() {

        // Initialize drivetrain
        frontLeft = hardwareMap.get(DcMotor.class, "front_left");
        frontRight = hardwareMap.get(DcMotor.class, "front_right");
        backLeft = hardwareMap.get(DcMotor.class, "back_left");
        backRight = hardwareMap.get(DcMotor.class, "back_right");

        // Motor directions
        frontLeft.setDirection(DcMotor.Direction.REVERSE);
        backLeft.setDirection(DcMotor.Direction.REVERSE);

        frontRight.setDirection(DcMotor.Direction.FORWARD);
        backRight.setDirection(DcMotor.Direction.FORWARD);

        // Initialize turret
        turret = hardwareMap.get(Servo.class, "turret1");

        turret.setPosition(TURRET_CENTER);
        turretPosition = TURRET_CENTER;

        // Initialize IMU
        imu = hardwareMap.get(IMU.class, "imu");

        RevHubOrientationOnRobot orientation =
                new RevHubOrientationOnRobot(
                        RevHubOrientationOnRobot.LogoFacingDirection.LEFT,
                        RevHubOrientationOnRobot.UsbFacingDirection.FORWARD
                );

        imu.initialize(
                new IMU.Parameters(orientation)
        );

        telemetry.addLine("Turret Position Test");
        telemetry.addLine("Initializing...");
        telemetry.update();

        waitForStart();

        if (isStopRequested()) {
            return;
        }

        // Establish initial heading reference
        previousHeading = imu.getRobotYawPitchRollAngles()
                .getYaw(AngleUnit.DEGREES);

        while (opModeIsActive()) {

            // =====================================
            // 1. DRIVETRAIN
            // =====================================

            double y = -gamepad1.right_stick_y;
            double x = gamepad1.right_stick_x;
            double rx = gamepad1.left_stick_x;

            double denominator = Math.max(
                    Math.abs(y) + Math.abs(x) + Math.abs(rx),
                    1.0
            );

            double frontLeftPower =
                    (y + x + rx) / denominator;

            double backLeftPower =
                    (y - x + rx) / denominator;

            double frontRightPower =
                    (y - x - rx) / denominator;

            double backRightPower =
                    (y + x - rx) / denominator;

            frontLeft.setPower(frontLeftPower);
            backLeft.setPower(backLeftPower);

            frontRight.setPower(frontRightPower);
            backRight.setPower(backRightPower);


            // =====================================
            // 2. READ IMU HEADING
            // =====================================

            double currentHeading =
                    imu.getRobotYawPitchRollAngles()
                            .getYaw(AngleUnit.DEGREES);

            double headingChange =
                    currentHeading - previousHeading;

            // Correct for crossing the +180/-180 boundary
            if (headingChange > 180) {
                headingChange -= 360;
            }

            if (headingChange < -180) {
                headingChange += 360;
            }

            previousHeading = currentHeading;


            // =====================================
            // 3. AUTOMATIC TURRET STABILIZATION
            // =====================================

            // Counter-rotate the turret when the robot rotates.
            double turretCorrection =
                    -headingChange
                            * SERVO_UNITS_PER_DEGREE
                            * TURRET_DIRECTION;

            turretPosition += turretCorrection;


            // =====================================
            // 4. MANUAL D-PAD CONTROLS
            // =====================================

            boolean dpadLeft = gamepad1.dpad_left;
            boolean dpadRight = gamepad1.dpad_right;

            // Only adjust once per button press.
            if (dpadLeft && !previousDpadLeft) {
                turretPosition -= MANUAL_STEP;
            }

            if (dpadRight && !previousDpadRight) {
                turretPosition += MANUAL_STEP;
            }

            previousDpadLeft = dpadLeft;
            previousDpadRight = dpadRight;


            // =====================================
            // 5. TURRET ENDPOINT WRAPPING
            // =====================================

            if (turretPosition < TURRET_MIN) {
                turretPosition = TURRET_MAX;
            }

            if (turretPosition > TURRET_MAX) {
                turretPosition = TURRET_MIN;
            }


            // =====================================
            // 6. COMMAND TURRET SERVO
            // =====================================

            turret.setPosition(turretPosition);


            // =====================================
            // 7. TELEMETRY
            // =====================================

            telemetry.addData("Robot Heading", "%.2f", currentHeading);
            telemetry.addData("Heading Change", "%.2f", headingChange);
            telemetry.addData("Turret Position", "%.3f", turretPosition);
            telemetry.addData("D-pad Left", gamepad1.dpad_left);
            telemetry.addData("D-pad Right", gamepad1.dpad_right);

            telemetry.update();
        }
    }
}