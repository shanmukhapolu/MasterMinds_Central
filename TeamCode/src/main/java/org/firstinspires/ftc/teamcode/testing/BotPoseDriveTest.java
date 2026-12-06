
package org.firstinspires.ftc.teamcode.testing;

import com.qualcomm.hardware.gobilda.GoBildaPinpointDriver;
import com.qualcomm.hardware.limelightvision.LLResult;
import com.qualcomm.hardware.limelightvision.Limelight3A;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.eventloop.opmode.Disabled;
import com.qualcomm.robotcore.hardware.DcMotor;

import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
import org.firstinspires.ftc.robotcore.external.navigation.Pose2D;
import org.firstinspires.ftc.robotcore.external.navigation.Position;
import org.firstinspires.ftc.robotcore.external.navigation.Pose3D;

@Disabled
@TeleOp(name = " 12/5 BotPose Drive Test", group = "Testing")
public class BotPoseDriveTest extends LinearOpMode {

    // Limelight
    private static final int LIMELIGHT_PIPELINE = 9;

    // If Limelight's field map uses a different coordinate origin,
    // adjust these offsets to match the robot's field coordinate system.
    private static final double FIELD_X_OFFSET_IN = 0.0;
    private static final double FIELD_Y_OFFSET_IN = 0.0;
    private static final double FIELD_YAW_OFFSET_DEG = 0.0;

    private DcMotor frontLeft;
    private DcMotor frontRight;
    private DcMotor backLeft;
    private DcMotor backRight;

    private GoBildaPinpointDriver pinpoint;
    private Limelight3A limelight;

    @Override
    public void runOpMode() {

        // -----------------------------
        // Hardware initialization
        // -----------------------------

        frontLeft = hardwareMap.get(DcMotor.class, "front_left");
        frontRight = hardwareMap.get(DcMotor.class, "front_right");
        backLeft = hardwareMap.get(DcMotor.class, "back_left");
        backRight = hardwareMap.get(DcMotor.class, "back_right");

        pinpoint = hardwareMap.get(
                GoBildaPinpointDriver.class,
                "pinpoint"
        );

        limelight = hardwareMap.get(
                Limelight3A.class,
                "limelight"
        );

        // Drivetrain directions
        frontLeft.setDirection(DcMotor.Direction.REVERSE);
        backLeft.setDirection(DcMotor.Direction.REVERSE);

        frontRight.setDirection(DcMotor.Direction.FORWARD);
        backRight.setDirection(DcMotor.Direction.FORWARD);

        frontLeft.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        frontRight.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        backLeft.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        backRight.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);

        // Pinpoint initialization
        pinpoint.resetPosAndIMU();

        // Limelight initialization
        limelight.pipelineSwitch(LIMELIGHT_PIPELINE);
        limelight.start();

        telemetry.addLine("BotPose Drive Test");
        telemetry.addLine("Limelight pipeline: 9");
        telemetry.addLine("Waiting for start...");
        telemetry.update();

        waitForStart();

        if (isStopRequested()) {
            limelight.stop();
            return;
        }

        // -----------------------------
        // Main loop
        // -----------------------------

        while (opModeIsActive()) {

            // Update Pinpoint continuously
            pinpoint.update();

            // Read latest Limelight result
            LLResult result = limelight.getLatestResult();

            boolean botPoseValid = false;

            double limelightX = 0;
            double limelightY = 0;
            double limelightHeading = 0;

            int tagCount = 0;

            if (result != null && result.isValid()) {

                tagCount = result.getBotposeTagCount();

                Pose3D botPose = result.getBotpose();

                if (botPose != null && tagCount > 0) {

                    // Limelight BotPose position is converted to inches
                    Position position = botPose.getPosition().toUnit(
                            DistanceUnit.INCH
                    );

                    limelightX = position.x + FIELD_X_OFFSET_IN;
                    limelightY = position.y + FIELD_Y_OFFSET_IN;

                    limelightHeading =
                            botPose.getOrientation().getYaw(AngleUnit.DEGREES)
                                    + FIELD_YAW_OFFSET_DEG;

                    // Update Pinpoint's field position using Limelight
                    pinpoint.setPosition(
                            new Pose2D(
                                    DistanceUnit.INCH,
                                    limelightX,
                                    limelightY,
                                    AngleUnit.DEGREES,
                                    limelightHeading
                            )
                    );

                    botPoseValid = true;

                    // Refresh Pinpoint after correcting its position
                    pinpoint.update();
                }
            }

            // -----------------------------
            // Field-centric drivetrain
            // -----------------------------

            double heading = pinpoint.getHeading(AngleUnit.RADIANS);

            double y = -gamepad1.right_stick_y;
            double x = gamepad1.right_stick_x;
            double rx = gamepad1.left_stick_x;

            double rotX = x * Math.cos(heading) + y * Math.sin(heading);
            double rotY = -x * Math.sin(heading) + y * Math.cos(heading);

            double denominator = Math.max(
                    Math.abs(rotY) + Math.abs(rotX) + Math.abs(rx),
                    1.0
            );

            double frontLeftPower = (rotY + rotX + rx) / denominator;
            double backLeftPower = (rotY - rotX + rx) / denominator;
            double frontRightPower = (rotY - rotX - rx) / denominator;
            double backRightPower = (rotY + rotX - rx) / denominator;

            frontLeft.setPower(frontLeftPower);
            backLeft.setPower(backLeftPower);
            frontRight.setPower(frontRightPower);
            backRight.setPower(backRightPower);

            // X resets Pinpoint heading.
            // The next valid BotPose measurement will restore the
            // Limelight-reported field heading.
            if (gamepad1.x) {
                pinpoint.setHeading(0, AngleUnit.DEGREES);
            }

            // -----------------------------
            // Telemetry
            // -----------------------------

            telemetry.addData("BotPose Valid", botPoseValid);
            telemetry.addData("Limelight Tag Count", tagCount);

            if (botPoseValid) {
                telemetry.addData("Limelight X (in)", "%.2f", limelightX);
                telemetry.addData("Limelight Y (in)", "%.2f", limelightY);
                telemetry.addData("Limelight Heading", "%.2f", limelightHeading);
            }

            telemetry.addData(
                    "Pinpoint X (in)",
                    "%.2f",
                    pinpoint.getPosX(DistanceUnit.INCH)
            );

            telemetry.addData(
                    "Pinpoint Y (in)",
                    "%.2f",
                    pinpoint.getPosY(DistanceUnit.INCH)
            );

            telemetry.addData(
                    "Pinpoint Heading",
                    "%.2f",
                    pinpoint.getHeading(AngleUnit.DEGREES)
            );

            telemetry.addData(
                    "Pinpoint X Velocity",
                    "%.2f in/s",
                    pinpoint.getVelX(DistanceUnit.INCH)
            );

            telemetry.addData(
                    "Pinpoint Y Velocity",
                    "%.2f in/s",
                    pinpoint.getVelY(DistanceUnit.INCH)
            );

            telemetry.update();
        }

        // Stop drivetrain
        frontLeft.setPower(0);
        frontRight.setPower(0);
        backLeft.setPower(0);
        backRight.setPower(0);

        limelight.stop();
    }
}