
package org.firstinspires.ftc.teamcode.testing;

import android.util.Size;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.eventloop.opmode.Disabled;
import org.firstinspires.ftc.robotcore.external.hardware.camera.WebcamName;
import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;

import org.firstinspires.ftc.vision.VisionPortal;
import org.firstinspires.ftc.vision.apriltag.AprilTagProcessor;
import org.firstinspires.ftc.vision.apriltag.AprilTagDetection;
import org.firstinspires.ftc.vision.apriltag.AprilTagClusterDetection;

import java.util.List;

@Disabled
@TeleOp(name = "Webcam Cluster Test", group = "Vision")
public class WebcamClusterTest extends LinearOpMode {

    // Camera configuration
    private static final String CAMERA_NAME = "Webcam 1";
    private static final int CAMERA_WIDTH = 640;
    private static final int CAMERA_HEIGHT = 480;

    private VisionPortal visionPortal;
    private AprilTagProcessor aprilTag;

    @Override
    public void runOpMode() {

        // Initialize AprilTag processor.
        aprilTag = new AprilTagProcessor.Builder()
                .setOutputUnits(
                        DistanceUnit.INCH,
                        AngleUnit.DEGREES
                )
                .setDrawTagOutline(true)
                .setDrawAxes(true)
                .build();

        // Retrieve Logitech C270 webcam.
        WebcamName webcam = hardwareMap.get(
                WebcamName.class,
                CAMERA_NAME
        );

        // Initialize VisionPortal.
        visionPortal = new VisionPortal.Builder()
                .setCamera(webcam)
                .setCameraResolution(
                        new Size(CAMERA_WIDTH, CAMERA_HEIGHT)
                )
                .addProcessor(aprilTag)
                .build();

        telemetry.addLine("WEBCAM CLUSTER TEST");
        telemetry.addLine("----------------------------");
        telemetry.addData("Camera", CAMERA_NAME);
        telemetry.addData(
                "Resolution",
                "%d x %d",
                CAMERA_WIDTH,
                CAMERA_HEIGHT
        );
        telemetry.addLine("Initializing camera...");
        telemetry.update();

        // Wait for camera to start streaming.
        while (!isStopRequested()
                && visionPortal.getCameraState()
                != VisionPortal.CameraState.STREAMING) {

            telemetry.addData(
                    "Camera State",
                    visionPortal.getCameraState()
            );
            telemetry.update();

            sleep(50);
        }

        if (isStopRequested()) {
            visionPortal.close();
            return;
        }

        telemetry.addLine("Camera streaming successfully.");
        telemetry.addLine("Waiting for AprilTag clusters...");
        telemetry.update();

        waitForStart();

        while (opModeIsActive()) {

            List<AprilTagDetection> detections =
                    aprilTag.getDetections();

            telemetry.addLine("========== CAMERA ==========");

            telemetry.addData(
                    "Camera State",
                    visionPortal.getCameraState()
            );

            telemetry.addData(
                    "Total Detections",
                    detections.size()
            );

            int clusterCount = 0;
            int normalTagCount = 0;

            for (AprilTagDetection detection : detections) {

                if (detection instanceof AprilTagClusterDetection) {

                    AprilTagClusterDetection cluster =
                            (AprilTagClusterDetection) detection;

                    clusterCount++;

                    telemetry.addLine(
                            "========== CLUSTER =========="
                    );

                    // Cluster metadata.
                    telemetry.addData(
                            "Cluster",
                            cluster.metadata != null
                                    ? cluster.metadata.name
                                    : "Unknown"
                    );

                    telemetry.addData(
                            "Tags Found",
                            "%d%%",
                            cluster.percentClusterFound
                    );

                    if (detection.ftcPose != null) {

                        // Camera-relative position.
                        telemetry.addLine("--- POSITION ---");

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

                        // Camera-relative orientation.
                        telemetry.addLine("--- ORIENTATION ---");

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

                        // Polar measurements.
                        telemetry.addLine("--- POLAR DATA ---");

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
                        telemetry.addLine(
                                "Cluster pose unavailable."
                        );
                    }

                } else {
                    normalTagCount++;
                }
            }

            telemetry.addLine("========== SUMMARY ==========");

            telemetry.addData(
                    "Clusters Found",
                    clusterCount
            );

            telemetry.addData(
                    "Individual Tags",
                    normalTagCount
            );

            if (clusterCount == 0) {
                telemetry.addLine(
                        "No AprilTag clusters currently visible."
                );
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