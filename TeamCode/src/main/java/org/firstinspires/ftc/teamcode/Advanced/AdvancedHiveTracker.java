package org.firstinspires.ftc.teamcode.Advanced;

import android.util.Size;

import com.qualcomm.robotcore.hardware.HardwareMap;

import org.firstinspires.ftc.robotcore.external.hardware.camera.WebcamName;
import org.firstinspires.ftc.robotcore.external.hardware.camera.controls.ExposureControl;
import org.firstinspires.ftc.robotcore.external.hardware.camera.controls.GainControl;
import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
import org.firstinspires.ftc.vision.VisionPortal;
import org.firstinspires.ftc.vision.apriltag.AprilTagClusterDetection;
import org.firstinspires.ftc.vision.apriltag.AprilTagDetection;
import org.firstinspires.ftc.vision.apriltag.AprilTagProcessor;

import java.util.List;
import java.util.concurrent.TimeUnit;

/**
 * C270 target tracker for BIOBUZZ.
 *
 * The SDK's AprilTagClusterDetection.ftcPose describes the CELL opening
 * relative to the camera. This class transforms that live observation into
 * Pedro field coordinates using the robot pose and turret angle from the
 * image-capture timestamp.
 *
 * It intentionally does not use fixed HIVE field coordinates: the HIVE tips,
 * and its CELL targets move during a match.
 */
public final class AdvancedHiveTracker {
    public static final class Target {
        public final String clusterName;
        public final double fieldX;
        public final double fieldY;
        public final double fieldZ;
        public final double cameraRangeIn;
        public final double cameraBearingDeg;
        public final double rollDeg;
        public final int percentFound;
        public final long captureTimeNs;

        private Target(String clusterName, double fieldX, double fieldY,
                       double fieldZ, double cameraRangeIn,
                       double cameraBearingDeg, double rollDeg,
                       int percentFound, long captureTimeNs) {
            this.clusterName = clusterName;
            this.fieldX = fieldX;
            this.fieldY = fieldY;
            this.fieldZ = fieldZ;
            this.cameraRangeIn = cameraRangeIn;
            this.cameraBearingDeg = cameraBearingDeg;
            this.rollDeg = rollDeg;
            this.percentFound = percentFound;
            this.captureTimeNs = captureTimeNs;
        }
    }

    private final AprilTagProcessor processor;
    private final VisionPortal portal;

    private String alliance = "BLUE";
    private String lockedClusterName;
    private long lockedLastSeenNs;
    private static final long LOCK_GRACE_NS = 200_000_000L;
    private Target estimate;
    private long lastProcessedFrameNs;
    private long lastAcceptedFrameNs;
    private int detectionCount;
    private int clusterCount;
    private String status = "INITIALIZING";
    private double lastRawX;
    private double lastRawY;
    private double lastRawZ;
    private double lastRawRoll;

    public AdvancedHiveTracker(HardwareMap hardwareMap) {
        processor = new AprilTagProcessor.Builder()
                .setOutputUnits(DistanceUnit.INCH, AngleUnit.DEGREES)
                .setDrawAxes(true)
                .setDrawTagOutline(true)
                .build();

        processor.setDecimation(AdvancedTuning.APRILTAG_DECIMATION);

        portal = new VisionPortal.Builder()
                .setCamera(hardwareMap.get(WebcamName.class, AdvancedTuning.WEBCAM))
                .setCameraResolution(new Size(
                        AdvancedTuning.CAMERA_WIDTH,
                        AdvancedTuning.CAMERA_HEIGHT))
                .addProcessor(processor)
                .enableLiveView(true)
                .build();
    }

    public void setAlliance(String alliance) {
        if (!"RED".equals(alliance) && !"BLUE".equals(alliance)) {
            throw new IllegalArgumentException("Alliance must be RED or BLUE");
        }
        if (!this.alliance.equals(alliance)) {
            this.alliance = alliance;
            estimate = null;
            lastAcceptedFrameNs = 0;
            lastProcessedFrameNs = 0;
            lockedClusterName = null;
            lockedLastSeenNs = 0;
        }
    }

    /** Clear a field-frame estimate after a heading reference is changed. */
    public void resetTarget() {
        estimate = null;
        lastAcceptedFrameNs = 0;
        lastProcessedFrameNs = 0;
        lockedClusterName = null;
        lockedLastSeenNs = 0;
        status = "TARGET RESET";
    }

    public String getAlliance() {
        return alliance;
    }

    public void update(AdvancedPoseHistory history) {
        if (portal.getCameraState() != VisionPortal.CameraState.STREAMING) {
            status = "CAMERA " + portal.getCameraState();
            return;
        }

        List<AprilTagDetection> detections = processor.getDetections();
        detectionCount = detections.size();
        clusterCount = 0;

        AprilTagClusterDetection best = null;
        AprilTagClusterDetection lockedCandidate = null;
        for (AprilTagDetection detection : detections) {
            if (!(detection instanceof AprilTagClusterDetection)) continue;

            AprilTagClusterDetection cluster = (AprilTagClusterDetection) detection;
            clusterCount++;

            if (cluster.metadata == null || cluster.ftcPose == null) continue;
            if (cluster.frameAcquisitionNanoTime <= lastProcessedFrameNs) continue;

            String name = cluster.metadata.name == null
                    ? "" : cluster.metadata.name.toUpperCase();

            if (!name.startsWith(alliance)) continue;
            if (cluster.percentClusterFound < AdvancedTuning.MIN_CLUSTER_PERCENT) continue;

            double roll = cluster.ftcPose.roll;
            // FIRST's FTC cluster guidance: |roll| < 90 degrees indicates
            // a right-side-up, scorable CELL.
            if (!Double.isFinite(roll)
                    || Math.abs(roll) >= AdvancedTuning.SCORABLE_ROLL_LIMIT_DEG) {
                continue;
            }
            if (!Double.isFinite(cluster.ftcPose.range)) continue;

            if (lockedClusterName != null
                    && lockedClusterName.equalsIgnoreCase(cluster.metadata.name)) {
                lockedCandidate = cluster;
            }

            if (best == null
                    || cluster.percentClusterFound > best.percentClusterFound
                    || (cluster.percentClusterFound == best.percentClusterFound
                    && cluster.ftcPose.range < best.ftcPose.range)) {
                best = cluster;
            }
        }

        // Hysteresis: retain the selected CELL while it remains visible. If it
        // briefly disappears, wait before switching to the other CELL.
        AprilTagClusterDetection selected;
        if (lockedCandidate != null) {
            selected = lockedCandidate;
        } else if (lockedClusterName == null
                || System.nanoTime() - lockedLastSeenNs > LOCK_GRACE_NS) {
            selected = best;
        } else {
            selected = null;
        }

        if (selected == null) {
            status = best == null ? "HOLDING CELL LOCK" : "CELL LOCK GRACE";
            return;
        }

        long captureNs = selected.frameAcquisitionNanoTime;
        lastProcessedFrameNs = captureNs;

        String selectedName = selected.metadata.name;
        if (lockedClusterName == null
                || !lockedClusterName.equals(selectedName)) {
            lockedClusterName = selectedName;
            estimate = null;
        }
        lockedLastSeenNs = System.nanoTime();

        AdvancedPoseHistory.Sample capturePose = history.sampleAt(captureNs);
        if (capturePose == null) {
            status = "NO CAPTURE-TIME POSE HISTORY";
            return;
        }

        double xRight = selected.ftcPose.x;
        double yForward = selected.ftcPose.y;
        double zUp = selected.ftcPose.z;

        if (!Double.isFinite(xRight) || !Double.isFinite(yForward)
                || !Double.isFinite(zUp)) {
            status = "INVALID CLUSTER POSE";
            return;
        }

        lastRawX = xRight;
        lastRawY = yForward;
        lastRawZ = zUp;
        lastRawRoll = selected.ftcPose.roll;

        // FTC camera axes: X right, Y forward, Z up.
        // Robot axes used here: X forward, Y left, Z up.
        double forward = yForward;
        double left = -xRight;
        double up = zUp;

        // Rotate the camera measurement for the physical camera pitch.
        double pitch = Math.toRadians(AdvancedTuning.CAMERA_PITCH_DEG);
        double pitchedForward = forward * Math.cos(pitch) - up * Math.sin(pitch);
        double pitchedUp = forward * Math.sin(pitch) + up * Math.cos(pitch);
        forward = pitchedForward;
        up = pitchedUp;

        double turretRad = AdvancedTuning.CAMERA_ON_TURRET
                ? Math.toRadians(capturePose.turretAngleDeg) : 0.0;
        double cameraYaw = turretRad
                + Math.toRadians(AdvancedTuning.CAMERA_YAW_OFFSET_DEG);

        // Camera lens position in the robot frame. The lens offset is rotated
        // around the turret axis when the camera rides on the turret.
        double cameraForward;
        double cameraLeft;
        if (AdvancedTuning.CAMERA_ON_TURRET) {
            double offsetForward = AdvancedTuning.CAMERA_FORWARD_FROM_PIVOT_IN;
            double offsetLeft = AdvancedTuning.CAMERA_LEFT_FROM_PIVOT_IN;
            cameraForward = AdvancedTuning.TURRET_PIVOT_FORWARD_IN
                    + offsetForward * Math.cos(turretRad)
                    - offsetLeft * Math.sin(turretRad);
            cameraLeft = AdvancedTuning.TURRET_PIVOT_LEFT_IN
                    + offsetForward * Math.sin(turretRad)
                    + offsetLeft * Math.cos(turretRad);
        } else {
            cameraForward = AdvancedTuning.CHASSIS_CAMERA_FORWARD_IN;
            cameraLeft = AdvancedTuning.CHASSIS_CAMERA_LEFT_IN;
        }

        // Rotate the camera-relative target vector into the robot frame.
        double robotForward = cameraForward
                + forward * Math.cos(cameraYaw) - left * Math.sin(cameraYaw);
        double robotLeft = cameraLeft
                + forward * Math.sin(cameraYaw) + left * Math.cos(cameraYaw);
        double robotUp = AdvancedTuning.CAMERA_HEIGHT_IN + up;

        // Robot frame -> Pedro field frame, using the pose at frame acquisition.
        double heading = capturePose.headingRad;
        double cosH = Math.cos(heading);
        double sinH = Math.sin(heading);

        double fieldX = capturePose.x + robotForward * cosH - robotLeft * sinH;
        double fieldY = capturePose.y + robotForward * sinH + robotLeft * cosH;
        double fieldZ = robotUp;

        String name = selected.metadata.name;
        Target measurement = new Target(
                name,
                fieldX,
                fieldY,
                fieldZ,
                selected.ftcPose.range,
                selected.ftcPose.bearing,
                selected.ftcPose.roll,
                selected.percentClusterFound,
                captureNs
        );

        if (estimate == null || !estimate.clusterName.equals(name)) {
            estimate = measurement;
        } else {
            // More visible member tags means a more trusted measurement.
            double visibility = Math.max(0.0,
                    Math.min(1.0, selected.percentClusterFound / 100.0));
            double alpha = AdvancedTuning.TARGET_FILTER_ALPHA_MIN
                    + visibility * (AdvancedTuning.TARGET_FILTER_ALPHA_MAX
                    - AdvancedTuning.TARGET_FILTER_ALPHA_MIN);

            estimate = new Target(
                    name,
                    lerp(estimate.fieldX, measurement.fieldX, alpha),
                    lerp(estimate.fieldY, measurement.fieldY, alpha),
                    lerp(estimate.fieldZ, measurement.fieldZ, alpha),
                    measurement.cameraRangeIn,
                    measurement.cameraBearingDeg,
                    measurement.rollDeg,
                    measurement.percentFound,
                    captureNs
            );
        }

        lastAcceptedFrameNs = captureNs;
        status = "TRACKING " + name;
    }

    /**
     * Called once after VisionPortal reaches STREAMING. Some USB cameras may
     * not expose manual controls; unsupported controls are safely ignored.
     */
    public void configureManualExposure() {
        if (!AdvancedTuning.SET_MANUAL_EXPOSURE) return;
        if (portal.getCameraState() != VisionPortal.CameraState.STREAMING) return;

        try {
            ExposureControl exposure =
                    portal.getCameraControl(ExposureControl.class);
            if (exposure != null) {
                if (exposure.getMode() != ExposureControl.Mode.Manual) {
                    exposure.setMode(ExposureControl.Mode.Manual);
                }
                exposure.setExposure(
                        (long) AdvancedTuning.CAMERA_EXPOSURE_MS,
                        TimeUnit.MILLISECONDS
                );
            }
        } catch (RuntimeException ignored) {
            // The camera driver may not expose manual exposure.
        }

        try {
            GainControl gain = portal.getCameraControl(GainControl.class);
            if (gain != null) gain.setGain(AdvancedTuning.CAMERA_GAIN);
        } catch (RuntimeException ignored) {
            // The camera driver may not expose gain control.
        }
    }

    public boolean hasFreshTarget() {
        return estimate != null
                && ageSec() <= AdvancedTuning.MAX_VISION_AGE_SEC;
    }

    public double ageSec() {
        if (lastAcceptedFrameNs == 0) return Double.POSITIVE_INFINITY;
        return Math.max(0.0, (System.nanoTime() - lastAcceptedFrameNs) * 1e-9);
    }

    public Target getTarget() {
        return hasFreshTarget() ? estimate : null;
    }

    public String getStatus() { return status; }
    public int getDetectionCount() { return detectionCount; }
    public int getClusterCount() { return clusterCount; }
    public double getLastRawX() { return lastRawX; }
    public double getLastRawY() { return lastRawY; }
    public double getLastRawZ() { return lastRawZ; }
    public double getLastRawRoll() { return lastRawRoll; }
    public VisionPortal getPortal() { return portal; }

    public void close() {
        if (portal != null) portal.close();
    }

    private static double lerp(double a, double b, double t) {
        return a + (b - a) * t;
    }
}
