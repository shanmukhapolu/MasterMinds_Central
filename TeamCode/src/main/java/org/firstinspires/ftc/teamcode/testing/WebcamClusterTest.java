
package org.firstinspires.ftc.teamcode.testing;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import org.firstinspires.ftc.robotcore.external.hardware.camera.WebcamName;

import org.firstinspires.ftc.vision.VisionPortal;
import org.firstinspires.ftc.vision.apriltag.AprilTagProcessor;
import org.firstinspires.ftc.vision.apriltag.AprilTagDetection;
import org.firstinspires.ftc.vision.apriltag.AprilTagClusterDetection;

import java.util.List;

@TeleOp(name = "Webcam Cluster Test", group = "Vision")
public class WebcamClusterTest extends LinearOpMode {

    private VisionPortal visionPortal;
    private AprilTagProcessor aprilTag;

    @Override
    public void runOpMode() {

        // Initialize AprilTag processor.
        aprilTag = new AprilTagProcessor.Builder()
                .build();

        // Initialize USB webcam.
        WebcamName webcam = hardwareMap.get(
                WebcamName.class,
                "Webcam 1"
        );

        // Create VisionPortal.
        visionPortal = new VisionPortal.Builder()
                .setCamera(webcam)
                .addProcessor(aprilTag)
                .setCameraResolution(
                        new android.util.Size(640, 480)
                )
                .build();

        telemetry.addLine("Webcam initialized.");
        telemetry.addLine("Waiting for camera...");
        telemetry.update();

        waitForStart();

        while (opModeIsActive()) {

            List<AprilTagDetection> detections =
                    aprilTag.getDetections();

            telemetry.addData(
                    "Camera",
                    visionPortal.getCameraState()
            );

            telemetry.addData(
                    "Total detections",
                    detections.size()
            );

            int clusterCount = 0;

            for (AprilTagDetection detection : detections) {

                // BioBuzz cluster detection.
                if (detection instanceof AprilTagClusterDetection) {

                    AprilTagClusterDetection cluster =
                            (AprilTagClusterDetection) detection;

                    clusterCount++;

                    telemetry.addLine(
                            "============================"
                    );

                    telemetry.addData(
                            "Cluster",
                            cluster.metadata.name
                    );

                    telemetry.addData(
                            "Tags detected",
                            "%d%%",
                            cluster.percentClusterFound
                    );

                    if (detection.ftcPose != null) {

                        // Position relative to camera, in inches.
                        telemetry.addData(
                                "X (Right)",
                                "%.2f in",
                                detection.ftcPose.x
                        );

                        telemetry.addData(
                                "Y (Forward)",
                                "%.2f in",
                                detection.ftcPose.y
                        );

                        telemetry.addData(
                                "Z (Up)",
                                "%.2f in",
                                detection.ftcPose.z
                        );

                        // Orientation relative to camera.
                        telemetry.addData(
                                "Pitch",
                                "%.2f deg",
                                detection.ftcPose.pitch
                        );

                        telemetry.addData(
                                "Roll",
                                "%.2f deg",
                                detection.ftcPose.roll
                        );

                        telemetry.addData(
                                "Yaw",
                                "%.2f deg",
                                detection.ftcPose.yaw
                        );

                        // Convenient polar measurements.
                        telemetry.addData(
                                "Range",
                                "%.2f in",
                                detection.ftcPose.range
                        );

                        telemetry.addData(
                                "Bearing",
                                "%.2f deg",
                                detection.ftcPose.bearing
                        );

                        telemetry.addData(
                                "Elevation",
                                "%.2f deg",
                                detection.ftcPose.elevation
                        );
                    } else {
                        telemetry.addLine("Cluster pose unavailable.");
                    }

                } else {
                    telemetry.addLine(
                            "Non-cluster AprilTag detected."
                    );
                }
            }

            telemetry.addData(
                    "Clusters found",
                    clusterCount
            );

            if (clusterCount == 0) {
                telemetry.addLine("No AprilTag clusters visible.");
            }

            telemetry.update();

            sleep(20);
        }

        // Release camera resources.
        if (visionPortal != null) {
            visionPortal.close();
        }
    }
}