package org.firstinspires.ftc.teamcode.pedro;

import com.pedropathing.math.Pose;

import android.util.Size;

import com.pedropathing.api.PoseFactory;
import com.pedropathing.api.Paths;
import com.pedropathing.follower.Follower;
import com.pedropathing.math.Pose;
import com.pedropathing.paths.Path;
import com.pedropathing.ivy.Scheduler;
import static com.pedropathing.ivy.Scheduler.schedule;
import static com.pedropathing.ivy.pedro.PedroCommands.follow;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.Disabled;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.Servo;

import org.firstinspires.ftc.robotcore.external.hardware.camera.WebcamName;
import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
import org.firstinspires.ftc.vision.VisionPortal;
import org.firstinspires.ftc.vision.apriltag.AprilTagClusterDetection;
import org.firstinspires.ftc.vision.apriltag.AprilTagDetection;
import org.firstinspires.ftc.vision.apriltag.AprilTagGameDatabase;
import org.firstinspires.ftc.vision.apriltag.AprilTagProcessor;

import java.util.List;

/**
 * Blue-side BIOBUZZ autonomous.
 *
 * IMPORTANT:
 * - The C270 is mounted on the turret, so its AprilTag bearing is used as
 *   the turret's closed-loop aiming error.
 * - This file uses the existing TestPedro path coordinates unchanged.
 * - Verify turret aim direction, flower positions, and shooter tuning on blocks
 *   before attempting a complete autonomous run.
 */

@Disabled
@Autonomous(name = "TestPedroV2 - Blue Full Auto", group = "Pedro Pathing")
public class TestPedroV2 extends LinearOpMode {

    // -------------------------------------------------------------------------
    // CAMERA / VISION
    // -------------------------------------------------------------------------

    private static final String CAMERA_NAME = "Webcam 1";
    private static final int CAMERA_WIDTH = 640;
    private static final int CAMERA_HEIGHT = 480;

    private VisionPortal visionPortal;
    private AprilTagProcessor aprilTag;

    // Official BIOBUZZ cluster names begin with the alliance letter.
    // The robot targets the BLUE SCORING cell, not the BLUE AUDIENCE cell.
    private static final String BLUE_PREFIX = "B";
    private static final String SCORING_NAME = "SCORING";

    // -------------------------------------------------------------------------
    // HARDWARE
    // -------------------------------------------------------------------------

    private Follower follower;
    private DcMotor intake;
    private DcMotor booster;
    private DcMotorEx flywheel;
    private DcMotorEx turret;
    private Servo flower;

    // -------------------------------------------------------------------------
    // ROBOT SETTINGS
    // -------------------------------------------------------------------------

    private static final double AUTO_FORWARD_SPEED = 40.0;
    private static final double AUTO_STRAFE_SPEED = 36.0;

    private static final double FLOWER_UP = 0.60;
    private static final double FLOWER_DOWN = 0.20;

    private static final double INTAKE_POWER = 1.0;
    private static final double BOOSTER_POWER = 1.0;
    private static final double BOOSTER_RUN_SECONDS = 4.0;
    private static final double INTAKE_SETTLE_SECONDS = 2.5;

    // Flywheel values copied from the existing V1TeleOpAutoAim configuration.
    private static final double FLYWHEEL_TICKS_PER_REV = 28.0;
    private static final double FLYWHEEL_TARGET_RPM = 2800.0;
    private static final double FLYWHEEL_TARGET_TPS =
            FLYWHEEL_TARGET_RPM * FLYWHEEL_TICKS_PER_REV / 60.0;
    // Match the current V1TeleOp custom controller (RUN_WITHOUT_ENCODER).
    private static final double FLYWHEEL_P = 0.00020;
    private static final double FLYWHEEL_I = 0.0;
    private static final double FLYWHEEL_D = 0.0;
    private static final double FLYWHEEL_F = 0.00040;
    private static final double MAX_FLYWHEEL_POWER = 0.85;
    private static final double VELOCITY_FILTER_TAU_SEC = 0.045;
    private static final double FLYWHEEL_SPINUP_SECONDS = 1.0;

    private boolean flywheelEnabled = false;
    private long previousFlywheelLoopNs = 0;
    private double flywheelLoopDt = 0.02;
    private double flywheelFilteredTPS = 0.0;
    private double previousFlywheelFilteredTPS = 0.0;
    private boolean flywheelFilterInitialized = false;
    private double flywheelIntegralError = 0.0;

    // Camera is attached to the turret. Bearing feedback turns the turret until
    // the target is centered in the camera image.
    private static final double TURRET_AIM_KP = 0.015;
    private static final double TURRET_AIM_MIN_POWER = 0.055;
    private static final double TURRET_AIM_MAX_POWER = 0.22;
    private static final double TURRET_AIM_DEADBAND_DEG = 1.0;
    private static final double TURRET_AIM_SIGN = 1.0; // Flip to -1 only if bench test proves reversed.
    private static final double AIM_TIMEOUT_SECONDS = 3.5;
    private static final int AIM_STABLE_FRAMES = 4;

    // -------------------------------------------------------------------------
    // ORIGINAL BLUE PATH POSES (UNCHANGED)
    // -------------------------------------------------------------------------

    private final PoseFactory poseFactory = PoseFactory.degrees();

    private final Pose start = poseFactory.of(83.2087, 133.3977, 270);
    private final Pose point1 = poseFactory.of(119.4736, 94.1044, 0);
    private final Pose point2 = poseFactory.of(128.6165, 94.2424, 0.8648);
    private final Pose point3Start = poseFactory.of(128.6165, 94.2424, 0);
    private final Pose point3 = poseFactory.of(119.8529, 94.1409, 0);
    private final Pose point4Start = poseFactory.of(119.8529, 94.1409, 0);
    private final Pose point4 = poseFactory.of(80.7766, 7.2757, 90);
    private final Pose point4Control1 = poseFactory.of(128.0303, 29.7536, 0);
    private final Pose point4Control2 = poseFactory.of(74.063, 20.8847, 0);
    private final Pose point5Start = poseFactory.of(80.7766, 7.2757, 90);
    private final Pose point5 = poseFactory.of(94.978, 19.662, 270);
    private final Pose point5Control1 = poseFactory.of(80.3812, 33.9216, 0);
    private final Pose point6 = poseFactory.of(94.6283, 11.1994, -92.3663);
    private final Pose point7Start = poseFactory.of(94.6283, 11.1994, 270);
    private final Pose point7 = poseFactory.of(94.965, 21.5902, 270);
    private final Pose point8Start = poseFactory.of(94.965, 21.5902, 270);
    private final Pose point8 = poseFactory.of(80.5344, 7.001, 90);
    private final Pose point8Control1 = poseFactory.of(80.7082, 30.5695, 0);
    private final Pose point9Start = poseFactory.of(80.5344, 7.001, 90);
    private final Pose point9 = poseFactory.of(130.7638, 34.6219, 0);

    // -------------------------------------------------------------------------
    // PATH BUILDERS
    // -------------------------------------------------------------------------

    private Path path1() {
        return Paths.line(start, point1).linear(start, point1);
    }

    private Path path2() {
        return Paths.line(point1, point2).tangent();
    }

    private Path path3() {
        return Paths.line(point3Start, point3).linear(point3Start, point3);
    }

    private Path path4() {
        return Paths.curve(point4Start, point4Control1, point4Control2, point4)
                .linear(point4Start, point4);
    }

    private Path path5() {
        return Paths.curve(point5Start, point5Control1, point5)
                .linear(point5Start, point5);
    }

    private Path path6() {
        return Paths.line(point5, point6).tangent();
    }

    private Path path7() {
        return Paths.line(point7Start, point7).linear(point7Start, point7);
    }

    private Path path8() {
        return Paths.curve(point8Start, point8Control1, point8)
                .linear(point8Start, point8);
    }

    private Path path9() {
        return Paths.line(point9Start, point9).linear(point9Start, point9);
    }

    private Path reversePath1ToStart() {
        // Path 3 ends very close to Path 1's endpoint; this joins the two poses.
        return Paths.line(point3, start).linear(point3, start);
    }

    // -------------------------------------------------------------------------
    // INITIALIZATION
    // -------------------------------------------------------------------------

    private void initializeHardware() {
        intake = hardwareMap.get(DcMotor.class, "intake");
        booster = hardwareMap.get(DcMotor.class, "booster");
        flywheel = hardwareMap.get(DcMotorEx.class, "flywheel");
        turret = hardwareMap.get(DcMotorEx.class, "turret");
        flower = hardwareMap.get(Servo.class, "flower");

        intake.setDirection(DcMotor.Direction.REVERSE);
        booster.setDirection(DcMotor.Direction.FORWARD);
        flywheel.setDirection(DcMotor.Direction.FORWARD);
        turret.setDirection(DcMotor.Direction.FORWARD);

        intake.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        booster.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        flywheel.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        turret.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);

        intake.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        booster.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        turret.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);

        flower.setPosition(FLOWER_UP);
        intake.setPower(0);
        booster.setPower(0);
        flywheel.setPower(0);
        turret.setPower(0);
    }

    private void initializeVision() {
        aprilTag = new AprilTagProcessor.Builder()
                .setTagLibrary(AprilTagGameDatabase.getCurrentGameTagLibrary())
                .setOutputUnits(DistanceUnit.INCH, AngleUnit.DEGREES)
                .setDrawTagOutline(true)
                .setDrawAxes(true)
                .build();

        WebcamName webcam = hardwareMap.get(WebcamName.class, CAMERA_NAME);

        visionPortal = new VisionPortal.Builder()
                .setCamera(webcam)
                .setCameraResolution(new Size(CAMERA_WIDTH, CAMERA_HEIGHT))
                .addProcessor(aprilTag)
                .build();
    }

    private boolean waitForCamera() {
        while (opModeInInit()
                && visionPortal.getCameraState() != VisionPortal.CameraState.STREAMING) {
            telemetry.addData("Camera", visionPortal.getCameraState());
            telemetry.addLine("Waiting for C270 / VisionPortal...");
            telemetry.update();
            sleep(50);
        }
        return visionPortal.getCameraState() == VisionPortal.CameraState.STREAMING;
    }


    private double clamp(double value, double min, double max) {
        return Math.max(min, Math.min(max, value));
    }

    /**
     * Same filtered, software PIDF controller used by the current V1TeleOp.
     * Call frequently while the flywheel is enabled; it is intentionally not
     * using the Hub's built-in RUN_USING_ENCODER velocity controller.
     */
    private void updateFlywheelController() {
        if (!flywheelEnabled || flywheel == null) {
            return;
        }

        long now = System.nanoTime();
        if (previousFlywheelLoopNs != 0) {
            flywheelLoopDt = clamp(
                    (now - previousFlywheelLoopNs) / 1e9,
                    0.002,
                    0.100
            );
        }
        previousFlywheelLoopNs = now;

        double rawTPS = flywheel.getVelocity();

        if (!flywheelFilterInitialized) {
            flywheelFilteredTPS = rawTPS;
            previousFlywheelFilteredTPS = rawTPS;
            flywheelFilterInitialized = true;
        } else {
            double alpha = flywheelLoopDt
                    / (VELOCITY_FILTER_TAU_SEC + flywheelLoopDt);
            flywheelFilteredTPS += alpha * (rawTPS - flywheelFilteredTPS);
        }

        double errorTPS = FLYWHEEL_TARGET_TPS - flywheelFilteredTPS;
        double pOutput = FLYWHEEL_P * errorTPS;
        double fOutput = FLYWHEEL_F * FLYWHEEL_TARGET_TPS;

        double candidateIntegral = flywheelIntegralError + errorTPS * flywheelLoopDt;
        double candidateIOutput = clamp(FLYWHEEL_I * candidateIntegral, -0.20, 0.20);
        double dOutput = -FLYWHEEL_D
                * (flywheelFilteredTPS - previousFlywheelFilteredTPS)
                / flywheelLoopDt;
        double candidateTotal = fOutput + pOutput + candidateIOutput + dOutput;

        if ((candidateTotal >= 0 && candidateTotal <= MAX_FLYWHEEL_POWER)
                || (candidateTotal > MAX_FLYWHEEL_POWER && errorTPS < 0)
                || (candidateTotal < 0 && errorTPS > 0)) {
            flywheelIntegralError = candidateIntegral;
        }

        double iOutput = clamp(FLYWHEEL_I * flywheelIntegralError, -0.20, 0.20);
        double requestedPower = fOutput + pOutput + iOutput + dOutput;
        flywheel.setPower(clamp(requestedPower, 0.0, MAX_FLYWHEEL_POWER));
        previousFlywheelFilteredTPS = flywheelFilteredTPS;
    }

    // -------------------------------------------------------------------------
    // VISION HELPERS
    // -------------------------------------------------------------------------

    private AprilTagClusterDetection getBlueScoringCluster() {
        List<AprilTagDetection> detections = aprilTag.getDetections();
        AprilTagClusterDetection best = null;
        double bestAbsBearing = Double.POSITIVE_INFINITY;

        for (AprilTagDetection detection : detections) {
            if (!(detection instanceof AprilTagClusterDetection)) {
                continue;
            }

            AprilTagClusterDetection cluster = (AprilTagClusterDetection) detection;
            String name = cluster.metadata.name == null
                    ? ""
                    : cluster.metadata.name.toUpperCase();

            if (!name.startsWith(BLUE_PREFIX) || !name.contains(SCORING_NAME)) {
                continue;
            }

            if (detection.ftcPose == null) {
                continue;
            }

            double absBearing = Math.abs(detection.ftcPose.bearing);
            if (absBearing < bestAbsBearing) {
                bestAbsBearing = absBearing;
                best = cluster;
            }
        }
        return best;
    }

    /**
     * Uses the turret-mounted camera's bearing to center the BLUE SCORING cluster.
     * A timeout prevents indefinite turret motion if the camera loses the target.
     */
    private boolean aimAtBlueScoringCluster(String label) {
        long startNs = System.nanoTime();
        int stableFrames = 0;
        boolean sawTarget = false;

        while (opModeIsActive()
                && (System.nanoTime() - startNs) / 1e9 < AIM_TIMEOUT_SECONDS) {

            AprilTagClusterDetection cluster = getBlueScoringCluster();

            if (cluster == null || cluster.ftcPose == null) {
                turret.setPower(0);
                stableFrames = 0;
                telemetry.addData("Aiming", label);
                telemetry.addLine("Searching for BLUE SCORING cluster...");
                telemetry.update();
                updateFlywheelController();
                idle();
                continue;
            }

            sawTarget = true;
            double bearing = cluster.ftcPose.bearing;
            double power;

            if (Math.abs(bearing) <= TURRET_AIM_DEADBAND_DEG) {
                power = 0;
                stableFrames++;
            } else {
                power = bearing * TURRET_AIM_KP * TURRET_AIM_SIGN;
                power = Math.max(-TURRET_AIM_MAX_POWER,
                        Math.min(TURRET_AIM_MAX_POWER, power));

                if (Math.abs(power) < TURRET_AIM_MIN_POWER) {
                    power = Math.signum(power) * TURRET_AIM_MIN_POWER;
                }
                stableFrames = 0;
            }

            turret.setPower(power);
            updateFlywheelController();

            telemetry.addData("Aiming", label);
            telemetry.addData("Cluster", cluster.metadata.name);
            telemetry.addData("Bearing", "%.2f deg", bearing);
            telemetry.addData("Turret power", "%.3f", power);
            telemetry.addData("Stable frames", "%d / %d",
                    stableFrames, AIM_STABLE_FRAMES);
            telemetry.update();

            if (stableFrames >= AIM_STABLE_FRAMES) {
                turret.setPower(0);
                return true;
            }

            idle();
        }

        turret.setPower(0);
        telemetry.addData("Aim result", sawTarget
                ? "Timed out before centered"
                : "No BLUE SCORING cluster detected");
        telemetry.update();
        return false;
    }

    /**
     * After the first volley, the official BIOBUZZ rule of thumb is:
     * |roll| < 90 degrees = upright/scorable; |roll| >= 90 = inverted.
     * If no blue scoring cluster is visible after the observation window, this
     * follows the requested branch and treats that as the tipped-hive case.
     */
    private boolean isHiveStillScorableAfterShot() {
        long startNs = System.nanoTime();
        int visibleFrames = 0;
        int uprightFrames = 0;
        int invertedFrames = 0;

        while (opModeIsActive()
                && (System.nanoTime() - startNs) / 1e9 < 1.5) {
            AprilTagClusterDetection cluster = getBlueScoringCluster();

            if (cluster != null && cluster.ftcPose != null) {
                visibleFrames++;
                double roll = cluster.ftcPose.roll;

                if (Math.abs(roll) < 90.0) {
                    uprightFrames++;
                } else {
                    invertedFrames++;
                }
            }

            telemetry.addData("Post-shot tag frames", visibleFrames);
            telemetry.addData("Upright frames", uprightFrames);
            telemetry.addData("Inverted frames", invertedFrames);
            telemetry.update();
            idle();
        }

        if (visibleFrames == 0) {
            telemetry.addLine("No BLUE SCORING cluster visible: using requested tipped-hive branch.");
            telemetry.update();
            return false;
        }

        // Majority vote avoids branching on one noisy roll estimate.
        return uprightFrames >= invertedFrames;
    }

    // -------------------------------------------------------------------------
    // MECHANISM ACTIONS
    // -------------------------------------------------------------------------

    private void setIntake(boolean enabled) {
        intake.setPower(enabled ? INTAKE_POWER : 0);
    }

    private void setFlowerDown(boolean down) {
        flower.setPosition(down ? FLOWER_DOWN : FLOWER_UP);
    }

    private void waitWhileActive(double seconds, String reason) {
        long endNs = System.nanoTime() + (long) (seconds * 1e9);
        while (opModeIsActive() && System.nanoTime() < endNs) {
            telemetry.addData("Wait", reason);
            telemetry.addData("Remaining", "%.1f s",
                    Math.max(0, (endNs - System.nanoTime()) / 1e9));
            telemetry.update();
            updateFlywheelController();
            idle();
        }
    }

    private boolean shoot(String label) {
        telemetry.addLine("Preparing shot: " + label);
        telemetry.update();

        // Spin up while the turret is finding the target.
        flywheelEnabled = true;
        previousFlywheelLoopNs = 0;
        flywheelFilterInitialized = false;
        flywheelIntegralError = 0;

        boolean aimed = aimAtBlueScoringCluster(label);
        if (!aimed) {
            flywheelEnabled = false;
            flywheel.setPower(0);
            telemetry.addLine("Shot cancelled: target was not confidently centered.");
            telemetry.update();
            return false;
        }

        waitWhileActive(FLYWHEEL_SPINUP_SECONDS, "Flywheel spin-up");
        if (!opModeIsActive()) {
            flywheelEnabled = false;
            flywheel.setPower(0);
            return false;
        }

        // Feed continuously while shooting: intake and booster must run together.
        intake.setPower(INTAKE_POWER);
        booster.setPower(BOOSTER_POWER);
        waitWhileActive(BOOSTER_RUN_SECONDS, "Intake + booster feeding balls");
        booster.setPower(0);
        intake.setPower(0);
        flywheelEnabled = false;
        flywheel.setPower(0);
        return opModeIsActive();
    }

    // -------------------------------------------------------------------------
    // PEDRO PATH FOLLOWING
    // -------------------------------------------------------------------------

    private boolean followPath(Path path, String name, double timeoutSeconds) {
        if (!opModeIsActive()) {
            return false;
        }

        // Use the exact Pedro/Ivy command mechanism from TestPedro.java.
        // TestPedro schedules follow(follower, path), then services both the
        // follower and Scheduler on every OpMode loop.
        schedule(follow(follower, path));
        long startNs = System.nanoTime();
        boolean schedulerServiced = false;

        while (opModeIsActive()
                && (System.nanoTime() - startNs) / 1e9 < timeoutSeconds) {

            follower.update();
            Scheduler.execute();
            schedulerServiced = true;

            telemetry.addData("Path", name);
            telemetry.addData("X", "%.1f", follower.pose().x());
            telemetry.addData("Y", "%.1f", follower.pose().y());
            telemetry.addData("Heading", "%.1f deg",
                    Math.toDegrees(follower.pose().heading()));
            telemetry.addData("Distance remaining", "%.1f in",
                    follower.distanceToEndpoint());
            telemetry.update();

            // The scheduled Pedro follow command completes when the follower
            // finishes its path. Service Scheduler before checking completion.
            if (schedulerServiced && !follower.isBusy()) {
                Scheduler.execute();
                break;
            }

            idle();
        }

        if (!opModeIsActive()) {
            return false;
        }

        if (follower.isBusy()) {
            follower.stop();
            follower.update();
            Scheduler.execute();
            telemetry.addData("Path error", name + " timed out");
            telemetry.update();
            return false;
        }

        return true;
    }

    private void stopAllMechanisms() {
        if (intake != null) intake.setPower(0);
        if (booster != null) booster.setPower(0);
        if (flywheel != null) flywheel.setPower(0);
        if (turret != null) turret.setPower(0);
    }

    // -------------------------------------------------------------------------
    // AUTONOMOUS SEQUENCE
    // -------------------------------------------------------------------------

    @Override
    public void runOpMode() {
        try {
            Scheduler.reset();
            initializeHardware();

            // Slow the Foresight velocity limits before constructing the follower.
            // This affects this OpMode's follower configuration at initialization.
            Constants.foresightConfig.maxAchievableForwardVelocity.set(AUTO_FORWARD_SPEED);
            Constants.foresightConfig.maxAchievableStrafeVelocity.set(AUTO_STRAFE_SPEED);

            follower = Constants.create(hardwareMap);
            follower.setPose(start);
            follower.update();

            initializeVision();

            telemetry.addLine("TEST PEDRO V2 - BLUE");
            telemetry.addLine("Turret-mounted C270 / VisionPortal");
            telemetry.addLine("Confirm robot is physically at the blue start pose.");
            telemetry.addData("Camera", CAMERA_NAME);
            telemetry.addData("Drive velocity limits", "%.0f / %.0f",
                    AUTO_FORWARD_SPEED, AUTO_STRAFE_SPEED);
            telemetry.update();

            if (!waitForCamera()) {
                telemetry.addLine("Camera failed to reach STREAMING. Autonomous will not start.");
                telemetry.update();
                return;
            }

            waitForStart();
            if (!opModeIsActive()) {
                return;
            }

            // 1. Aim at the blue scoring cluster and shoot from the starting position.
            if (!shoot("Initial blue scoring volley")) {
                telemetry.addLine("Initial shot did not complete; stopping for safety.");
                telemetry.update();
                return;
            }

            // 2. Check whether the first hive cell is still upright/scorable.
            boolean hiveStillScorable = isHiveStillScorableAfterShot();

            // 3. Collect the first group of balls: Path 1, then Paths 2 and 3.
            setIntake(true);
            if (!followPath(path1(), "Path 1 - first collection approach", 10.0)) return;

            setFlowerDown(true);
            if (!followPath(path2(), "Path 2 - collection", 6.0)) return;
            if (!followPath(path3(), "Path 3 - collection return", 6.0)) return;

            waitWhileActive(INTAKE_SETTLE_SECONDS, "Allow first batch to finish intaking");
            setIntake(false);
            setFlowerDown(false);

            // 4. If the first hive remained scorable, return to the starting side
            //    and shoot again. Re-trace Paths 1-3 afterward to rejoin Path 4.
            if (hiveStillScorable) {
                if (!followPath(reversePath1ToStart(), "Return to starting shooting position", 12.0)) return;

                if (!shoot("Second starting-side volley")) return;

                // Rejoin the original Path 4 start pose without running the intake.
                if (!followPath(path1(), "Rejoin - Path 1", 10.0)) return;
                if (!followPath(path2(), "Rejoin - Path 2", 6.0)) return;
                if (!followPath(path3(), "Rejoin - Path 3", 6.0)) return;
            }

            // 5. Path 4 takes the robot to the next shooting position.
            if (!followPath(path4(), "Path 4 - move to second shooting position", 14.0)) return;
            if (!shoot("Path 4 shooting position")) return;

            // 6. Collect the next batch along Paths 5, 6, and 7.
            setIntake(true);
            if (!followPath(path5(), "Path 5 - approach second collection", 8.0)) return;

            setFlowerDown(true);
            if (!followPath(path6(), "Path 6 - collection", 6.0)) return;
            if (!followPath(path7(), "Path 7 - collection return", 6.0)) return;

            waitWhileActive(INTAKE_SETTLE_SECONDS, "Allow second batch to finish intaking");
            setIntake(false);
            setFlowerDown(false);

            // 7. Path 8 moves to the final shooting location, then shoot.
            if (!followPath(path8(), "Path 8 - final shooting position", 10.0)) return;
            if (!shoot("Final shooting position")) return;

            // 8. Path 9 moves into the loading zone.
            if (!followPath(path9(), "Path 9 - loading zone", 12.0)) return;

            follower.stop();
            follower.update();

            telemetry.addLine("AUTONOMOUS ROUTINE COMPLETE");
            telemetry.update();

        } finally {
            stopAllMechanisms();

            if (follower != null) {
                follower.stop();
                follower.update();
            }

            if (visionPortal != null) {
                visionPortal.close();
            }
        }
    }
}
