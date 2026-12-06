package org.firstinspires.ftc.teamcode.Advanced;

import android.util.Size;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.eventloop.opmode.Disabled;
import org.firstinspires.ftc.robotcore.external.hardware.camera.WebcamName;
import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
import org.firstinspires.ftc.vision.VisionPortal;
import org.firstinspires.ftc.vision.apriltag.AprilTagClusterDetection;
import org.firstinspires.ftc.vision.apriltag.AprilTagDetection;
import org.firstinspires.ftc.vision.apriltag.AprilTagProcessor;

import java.util.List;

/**
 * Camera-only diagnostic for the C270. Does not initialize or move robot
 * mechanisms. Use this to verify the cluster identity, roll, range, and
 * percent-visible values before using AdvancedTeleOp.
 */

@Disabled
@TeleOp(name = "Advanced: C270 Cluster Diagnostic", group = "Vision")
public class AdvancedC270Diagnostic extends LinearOpMode {
    @Override
    public void runOpMode() {
        AprilTagProcessor processor = new AprilTagProcessor.Builder()
                .setOutputUnits(DistanceUnit.INCH, AngleUnit.DEGREES)
                .setDrawAxes(true)
                .setDrawTagOutline(true)
                .build();

        processor.setDecimation(AdvancedTuning.APRILTAG_DECIMATION);

        VisionPortal portal = new VisionPortal.Builder()
                .setCamera(hardwareMap.get(
                        WebcamName.class, AdvancedTuning.WEBCAM))
                .setCameraResolution(new Size(
                        AdvancedTuning.CAMERA_WIDTH,
                        AdvancedTuning.CAMERA_HEIGHT))
                .addProcessor(processor)
                .enableLiveView(true)
                .build();

        try {
            while (!isStopRequested()
                    && portal.getCameraState()
                    != VisionPortal.CameraState.STREAMING) {
                telemetry.addData("Camera", portal.getCameraState());
                telemetry.update();
                sleep(20);
            }

            telemetry.addLine("C270 CLUSTER DIAGNOSTIC READY");
            telemetry.addLine("Point the camera at one CELL cluster.");
            telemetry.update();

            waitForStart();

            while (opModeIsActive()) {
                List<AprilTagDetection> detections = processor.getDetections();
                int clusters = 0;

                telemetry.addData("Camera", portal.getCameraState());
                telemetry.addData("Detection count", detections.size());

                for (AprilTagDetection detection : detections) {
                    if (!(detection instanceof AprilTagClusterDetection)) continue;

                    AprilTagClusterDetection cluster =
                            (AprilTagClusterDetection) detection;
                    clusters++;

                    telemetry.addLine("------------------------------");
                    telemetry.addData("Cluster", cluster.metadata == null
                            ? "metadata unavailable" : cluster.metadata.name);
                    telemetry.addData("Visible", "%d%%",
                            cluster.percentClusterFound);
                    telemetry.addData("Capture age", "%.1f ms",
                            Math.max(0.0,
                                    (System.nanoTime()
                                            - cluster.frameAcquisitionNanoTime)
                                            / 1_000_000.0));

                    if (cluster.ftcPose != null) {
                        telemetry.addData("X right", "%.2f in",
                                cluster.ftcPose.x);
                        telemetry.addData("Y forward", "%.2f in",
                                cluster.ftcPose.y);
                        telemetry.addData("Z up", "%.2f in",
                                cluster.ftcPose.z);
                        telemetry.addData("Range", "%.2f in",
                                cluster.ftcPose.range);
                        telemetry.addData("Bearing", "%.2f deg",
                                cluster.ftcPose.bearing);
                        telemetry.addData("Pitch", "%.2f deg",
                                cluster.ftcPose.pitch);
                        telemetry.addData("Roll", "%.2f deg",
                                cluster.ftcPose.roll);
                        telemetry.addData("Yaw", "%.2f deg",
                                cluster.ftcPose.yaw);
                    }
                }

                telemetry.addData("Clusters", clusters);
                telemetry.update();
                sleep(20);
            }
        } finally {
            portal.close();
        }
    }
}
