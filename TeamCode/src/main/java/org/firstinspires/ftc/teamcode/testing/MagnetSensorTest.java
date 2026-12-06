
package org.firstinspires.ftc.teamcode.testing;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.eventloop.opmode.Disabled;
import com.qualcomm.robotcore.hardware.DigitalChannel;

@Disabled
@TeleOp(name = "Dual Magnet Turret Center Test")
public class MagnetSensorTest extends LinearOpMode {

    private DigitalChannel magnetLeft;
    private DigitalChannel magnetRight;

    @Override
    public void runOpMode() {

        // Initialize both Hall Effect sensors
        magnetLeft = hardwareMap.get(DigitalChannel.class, "magnet_left");
        magnetRight = hardwareMap.get(DigitalChannel.class, "magnet_right");

        magnetLeft.setMode(DigitalChannel.Mode.INPUT);
        magnetRight.setMode(DigitalChannel.Mode.INPUT);

        telemetry.addLine("Dual Hall Effect Sensors Initialized");
        telemetry.update();

        waitForStart();

        while (opModeIsActive()) {

            // Read both sensors
            boolean leftRaw = magnetLeft.getState();
            boolean rightRaw = magnetRight.getState();

            // Active-LOW detection logic
            boolean leftDetected = !leftRaw;
            boolean rightDetected = !rightRaw;

            // Turret is centered ONLY when both detect their magnets
            boolean centered = leftDetected && rightDetected;

            // Individual sensor telemetry
            telemetry.addData("Left Magnet", leftDetected ? "DETECTED" : "NOT DETECTED");
            telemetry.addData("Right Magnet", rightDetected ? "DETECTED" : "NOT DETECTED");

            telemetry.addLine("------------------------------");

            telemetry.addData("Left Raw State", leftRaw);
            telemetry.addData("Right Raw State", rightRaw);

            telemetry.addLine("------------------------------");

            telemetry.addData("TURRET STATUS",
                    centered ? "CENTERED" : "NOT CENTERED");

            telemetry.update();

            idle();
        }
    }
}