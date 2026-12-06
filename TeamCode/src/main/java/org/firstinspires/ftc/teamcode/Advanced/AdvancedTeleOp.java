package org.firstinspires.ftc.teamcode.Advanced;

import com.pedropathing.drivetrain.DrivePowers;
import com.pedropathing.follower.Follower;
import com.pedropathing.follower.ManualDrive;
import com.pedropathing.math.Pose;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.eventloop.opmode.Disabled;
import com.qualcomm.robotcore.hardware.CRServo;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DigitalChannel;
import com.qualcomm.robotcore.hardware.PIDFCoefficients;
import com.qualcomm.robotcore.hardware.VoltageSensor;

import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.teamcode.pedro.Constants;

/**
 * Single-controller competition TeleOp using the C270 and FTC SDK BioBuzz
 * AprilTag clusters. The drivetrain and Pinpoint configuration come directly
 * from the team's canonical pedro.Constants factory.
 *
 * This OpMode does not look up or use a Limelight.
 */

@Disabled
@TeleOp(name = "Advanced: C270 Auto Aim", group = "Competition")
public class AdvancedTeleOp extends LinearOpMode {
    private Follower follower;

    private DcMotor intake;
    private DcMotorEx booster;
    private DcMotorEx flywheel;
    private DcMotorEx turret;
    private CRServo flower;

    private DigitalChannel magnetLeft;
    private DigitalChannel magnetRight;

    private AdvancedHiveTracker hiveTracker;
    private final AdvancedPoseHistory poseHistory = new AdvancedPoseHistory();
    private final AdvancedTurretController turretController =
            new AdvancedTurretController();

    private boolean turretHomed;
    private boolean previousCentered;
    private int turretZeroTicks;

    private boolean intakeEnabled;
    private boolean flywheelEnabled = true;
    private boolean autoAimEnabled;
    private boolean slowDrive;
    private String alliance = "BLUE";

    private boolean previousLeftTrigger;
    private boolean previousA;
    private boolean previousB;
    private boolean previousX;
    private boolean previousY;
    private boolean manualTurretActive;
    private boolean previousRightBumper;

    private long flywheelReadySinceNs;
    private boolean flywheelReady;
    private long lastLoopNs;

    private double currentTurretAngleDeg;
    private double currentTurretVelocityDegPerSec;
    private double targetBearingDeg = Double.NaN;
    private String aimStatus = "WAITING FOR HOME";

    @Override
    public void runOpMode() {
        mapHardware();
        configureMechanisms();

        // This factory is the source of truth for mecanum motor names,
        // directions, Pinpoint name, pod offsets, pod type, and encoder signs.
        follower = Constants.createFollower(hardwareMap);

        hiveTracker = new AdvancedHiveTracker(hardwareMap);
        waitForCameraAndConfigure();

        telemetry.addLine("ADVANCED C270 TELEOP");
        telemetry.addLine("Home turret: hold D-pad LEFT or RIGHT during INIT.");
        telemetry.addLine("Both magnet sensors HIGH = turret center.");
        telemetry.addLine("A: Auto Aim | B: Flywheel | X: Alliance | Y: Zero heading");
        telemetry.addLine("LT: Intake toggle | LB: Reverse | RT: Feed");
        telemetry.addLine("D-pad UP/DOWN: Flower | D-pad LEFT/RIGHT: Manual turret");
        telemetry.update();

        // INIT homing is manual and slow. No automatic turret movement is
        // allowed until both center sensors agree.
        while (!isStarted() && !isStopRequested()) {
            updateTurretHoming();
            reportInitTelemetry();
            idle();
        }

        if (isStopRequested()) {
            stopAll();
            return;
        }

        autoAimEnabled = turretHomed;
        if (turretHomed) {
            currentTurretAngleDeg = 0.0;
            turretController.reset(0.0);
        } else {
            autoAimEnabled = false;
            currentTurretAngleDeg = readTurretAngleDeg();
            turretController.reset(currentTurretAngleDeg);
        }

        lastLoopNs = System.nanoTime();

        while (opModeIsActive()) {
            long now = System.nanoTime();
            double dt = clamp((now - lastLoopNs) * 1e-9, 0.003, 0.05);
            lastLoopNs = now;

            // Read the follower's pose using the same Pedro localizer that
            // is used by the team's autonomous and path TeleOp code.
            updateDrive();
            Pose robotPose = follower.pose();

            currentTurretAngleDeg = readTurretAngleDeg();
            currentTurretVelocityDegPerSec = readTurretVelocityDegPerSec();

            updateTurretHoming();
            if (!turretHomed) {
                autoAimEnabled = false;
            }

            // Record pose and turret angle so delayed webcam frames can use
            // the state that existed when the image was acquired.
            poseHistory.add(
                    now,
                    robotPose.x(),
                    robotPose.y(),
                    robotPose.heading(),
                    currentTurretAngleDeg
            );

            hiveTracker.update(poseHistory);
            updateButtonEdges();

            AdvancedHiveTracker.Target target = hiveTracker.getTarget();
            boolean targetAvailable = target != null;

            if (autoAimEnabled && turretHomed && targetAvailable) {
                double dx = target.fieldX - robotPose.x();
                double dy = target.fieldY - robotPose.y();
                double fieldBearingRad = Math.atan2(dy, dx);
                double relativeBearingDeg =
                        Math.toDegrees(fieldBearingRad - robotPose.heading());

                targetBearingDeg = relativeBearingDeg;
                turretController.setTargetDeg(
                        relativeBearingDeg,
                        currentTurretAngleDeg
                );
                aimStatus = "TRACKING " + target.clusterName;
            } else if (autoAimEnabled && !targetAvailable) {
                // Capture the current angle once on dropout. Repeatedly moving
                // the goal to the measured angle would make the controller chase
                // its own measurement instead of holding a fixed position.
                if (!"NO FRESH TARGET".equals(aimStatus)) {
                    turretController.setTargetDeg(
                            currentTurretAngleDeg,
                            currentTurretAngleDeg
                    );
                }
                aimStatus = "NO FRESH TARGET";
            }

            updateTurret(dt);
            updateFlywheel(now);
            updateIntake();
            updateBooster();
            updateFlower();
            reportTelemetry(robotPose, target, dt);

            idle();
        }

        stopAll();
    }

    private void mapHardware() {
        intake = hardwareMap.get(DcMotor.class, AdvancedTuning.INTAKE);
        booster = hardwareMap.get(DcMotorEx.class, AdvancedTuning.BOOSTER);
        flywheel = hardwareMap.get(DcMotorEx.class, AdvancedTuning.FLYWHEEL);
        turret = hardwareMap.get(DcMotorEx.class, AdvancedTuning.TURRET);
        flower = hardwareMap.get(CRServo.class, AdvancedTuning.FLOWER);

        magnetLeft = hardwareMap.get(DigitalChannel.class, AdvancedTuning.MAGNET_LEFT);
        magnetRight = hardwareMap.get(DigitalChannel.class, AdvancedTuning.MAGNET_RIGHT);
    }

    private void configureMechanisms() {
        intake.setDirection(DcMotor.Direction.REVERSE);
        intake.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        intake.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);

        booster.setDirection(DcMotor.Direction.FORWARD);
        booster.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        booster.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);

        flywheel.setDirection(DcMotor.Direction.FORWARD);
        flywheel.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        flywheel.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);
        flywheel.setPIDFCoefficients(
                DcMotor.RunMode.RUN_USING_ENCODER,
                new PIDFCoefficients(
                        AdvancedTuning.FLYWHEEL_P,
                        AdvancedTuning.FLYWHEEL_I,
                        AdvancedTuning.FLYWHEEL_D,
                        AdvancedTuning.FLYWHEEL_F
                )
        );

        turret.setDirection(DcMotor.Direction.FORWARD);
        turret.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        turret.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        turret.setPower(0.0);

        flower.setPower(0.0);

        magnetLeft.setMode(DigitalChannel.Mode.INPUT);
        magnetRight.setMode(DigitalChannel.Mode.INPUT);
    }

    private void waitForCameraAndConfigure() {
        long deadline = System.currentTimeMillis() + 5000;
        while (!isStopRequested()
                && hiveTracker.getPortal().getCameraState()
                != org.firstinspires.ftc.vision.VisionPortal.CameraState.STREAMING
                && System.currentTimeMillis() < deadline) {
            telemetry.addData("Camera", hiveTracker.getPortal().getCameraState());
            telemetry.update();
            sleep(20);
        }

        if (hiveTracker.getPortal().getCameraState()
                == org.firstinspires.ftc.vision.VisionPortal.CameraState.STREAMING) {
            hiveTracker.configureManualExposure();
        }
    }

    private void updateDrive() {
        double scale = slowDrive
                ? AdvancedTuning.DRIVE_SLOW_SCALE
                : AdvancedTuning.DRIVE_NORMAL_SCALE;

        double forward = -gamepad1.left_stick_y * scale;
        double lateral = gamepad1.left_stick_x * scale;
        double turn = gamepad1.right_stick_x * scale;

        DrivePowers powers = ManualDrive.fieldCentric(
                forward,
                lateral,
                turn,
                follower.pose().heading()
        );
        follower.manual(powers);
        follower.update();
    }

    private void updateButtonEdges() {
        boolean leftTrigger = gamepad1.left_trigger > 0.5;
        if (leftTrigger && !previousLeftTrigger) {
            intakeEnabled = !intakeEnabled;
        }
        previousLeftTrigger = leftTrigger;

        boolean a = gamepad1.a;
        if (a && !previousA) {
            if (turretHomed) {
                autoAimEnabled = !autoAimEnabled;
                if (!autoAimEnabled) {
                    turretController.setTargetDeg(
                            currentTurretAngleDeg,
                            currentTurretAngleDeg
                    );
                    aimStatus = "MANUAL HOLD";
                }
            } else {
                aimStatus = "HOME TURRET FIRST";
            }
        }
        previousA = a;

        boolean b = gamepad1.b;
        if (b && !previousB) {
            flywheelEnabled = !flywheelEnabled;
            if (!flywheelEnabled) {
                flywheelReady = false;
                flywheelReadySinceNs = 0;
            }
        }
        previousB = b;

        boolean x = gamepad1.x;
        if (x && !previousX) {
            alliance = "BLUE".equals(alliance) ? "RED" : "BLUE";
            hiveTracker.setAlliance(alliance);
        }
        previousX = x;

        boolean rb = gamepad1.right_bumper;
        if (rb && !previousRightBumper) {
            slowDrive = !slowDrive;
        }
        previousRightBumper = rb;

        boolean y = gamepad1.y;
        if (y && !previousY) {
            // Re-zero the local field heading while the robot is stationary
            // and aligned with the direction the drivers want to call forward.
            Pose currentPose = follower.pose();
            follower.setPose(new Pose(currentPose.x(), currentPose.y(), 0.0));
            poseHistory.clear();
            hiveTracker.resetTarget();
            turretController.reset(currentTurretAngleDeg);
            autoAimEnabled = false;
            targetBearingDeg = Double.NaN;
            aimStatus = "HEADING ZEROED - RE-ENABLE AIM";
        }
        previousY = y;
    }

    private void updateTurret(double dt) {
        boolean manualLeft = gamepad1.dpad_left;
        boolean manualRight = gamepad1.dpad_right;
        boolean manual = manualLeft ^ manualRight;

        if (manual) {
            autoAimEnabled = false;
            double direction = manualRight ? 1.0 : -1.0;
            double power = direction * AdvancedTuning.MANUAL_TURRET_POWER;

            if (currentTurretAngleDeg >= AdvancedTuning.TURRET_SOFT_LIMIT_DEG
                    && power > 0.0) power = 0.0;
            if (currentTurretAngleDeg <= -AdvancedTuning.TURRET_SOFT_LIMIT_DEG
                    && power < 0.0) power = 0.0;

            turret.setPower(power);
            manualTurretActive = true;
            aimStatus = "MANUAL TURRET";
            return;
        }

        if (manualTurretActive) {
            turretController.reset(currentTurretAngleDeg);
            manualTurretActive = false;
        }

        if (!turretHomed) {
            turret.setPower(0.0);
            aimStatus = "HOME REQUIRED";
            return;
        }

        double voltage = getBatteryVoltage();
        double power = turretController.update(
                dt,
                currentTurretAngleDeg,
                currentTurretVelocityDegPerSec,
                voltage
        );
        turret.setPower(power);
    }

    private void updateFlywheel(long nowNs) {
        if (!flywheelEnabled) {
            flywheel.setPower(0.0);
            flywheelReady = false;
            flywheelReadySinceNs = 0;
            return;
        }

        double targetTps = AdvancedTuning.FLYWHEEL_TARGET_RPM
                * AdvancedTuning.FLYWHEEL_TICKS_PER_REV / 60.0;
        flywheel.setVelocity(targetTps);

        double rpm = getFlywheelRPM();
        boolean withinTolerance = Math.abs(
                AdvancedTuning.FLYWHEEL_TARGET_RPM - rpm)
                <= AdvancedTuning.FLYWHEEL_READY_TOLERANCE_RPM;

        if (withinTolerance) {
            if (flywheelReadySinceNs == 0) flywheelReadySinceNs = nowNs;
            flywheelReady = (nowNs - flywheelReadySinceNs) * 1e-9
                    >= AdvancedTuning.FLYWHEEL_READY_TIME_SEC;
        } else {
            flywheelReadySinceNs = 0;
            flywheelReady = false;
        }
    }

    private void updateIntake() {
        if (gamepad1.left_bumper) {
            intake.setPower(-1.0);
        } else if (intakeEnabled) {
            intake.setPower(1.0);
        } else {
            intake.setPower(0.0);
        }
    }

    private void updateBooster() {
        boolean requested = gamepad1.right_trigger > 0.5;
        boolean aimReady = !autoAimEnabled
                || (turretHomed
                && hiveTracker.hasFreshTarget()
                && turretController.isOnTarget(
                        currentTurretAngleDeg,
                        currentTurretVelocityDegPerSec));

        if (requested && flywheelReady && aimReady) {
            double ticksPerRev = booster.getMotorType().getTicksPerRev();
            double targetTps = AdvancedTuning.BOOSTER_TARGET_RPM
                    * ticksPerRev / 60.0;
            booster.setVelocity(targetTps);
        } else {
            booster.setPower(0.0);
        }
    }

    private void updateFlower() {
        if (gamepad1.dpad_up && !gamepad1.dpad_down) {
            flower.setPower(1.0);
        } else if (gamepad1.dpad_down && !gamepad1.dpad_up) {
            flower.setPower(-1.0);
        } else {
            flower.setPower(0.0);
        }
    }

    /**
     * Center homing requires both hall sensors simultaneously HIGH and the
     * turret nearly stationary. A new encoder zero is recorded in software;
     * the encoder is never reset at an arbitrary angle.
     */
    private void updateTurretHoming() {
        boolean left = isHallActive(magnetLeft.getState());
        boolean right = isHallActive(magnetRight.getState());
        boolean centered = left && right;

        double velocity = Math.abs(readTurretVelocityDegPerSec());
        if (centered && velocity <= AdvancedTuning.HOME_MAX_SPEED_DEG_PER_SEC) {
            if (!turretHomed || !previousCentered) {
                turretZeroTicks = turret.getCurrentPosition();
                turretHomed = true;
                currentTurretAngleDeg = 0.0;
                turretController.reset(0.0);
            }
            turret.setPower(0.0);
        } else if (centered) {
            // Stop immediately once both switches agree. Wait for the turret
            // to settle before latching the software encoder zero.
            turret.setPower(0.0);
        } else if (!turretHomed) {
            boolean jogLeft = gamepad1.dpad_left;
            boolean jogRight = gamepad1.dpad_right;
            if (jogLeft ^ jogRight) {
                double power = (jogRight ? 1.0 : -1.0)
                        * AdvancedTuning.HOME_JOG_POWER;
                turret.setPower(power);
            } else {
                turret.setPower(0.0);
            }
        }
        previousCentered = centered;
    }

    private void reportInitTelemetry() {
        telemetry.addLine("ADVANCED TELEOP - TURRET HOMING");
        telemetry.addData("Magnet left", magnetLeft.getState());
        telemetry.addData("Magnet right", magnetRight.getState());
        telemetry.addData("Both centered", isTurretCentered());
        telemetry.addData("Turret homed", turretHomed);
        telemetry.addData("Turret encoder", turret.getCurrentPosition());
        telemetry.addData("Turret angle", "%.2f deg", readTurretAngleDeg());
        telemetry.addLine("Move slowly with D-pad LEFT / RIGHT.");
        telemetry.addLine("Release when BOTH sensors are HIGH.");
        telemetry.update();
    }

    private void reportTelemetry(Pose pose, AdvancedHiveTracker.Target target, double dt) {
        telemetry.addLine("===== DRIVE / PINPOINT via Pedro =====");
        telemetry.addData("Pedro X", "%.2f in", pose.x());
        telemetry.addData("Pedro Y", "%.2f in", pose.y());
        telemetry.addData("Heading", "%.1f deg",
                Math.toDegrees(pose.heading()));
        telemetry.addData("Loop", "%.1f Hz", 1.0 / dt);
        telemetry.addData("Drive scale", slowDrive ? "SLOW" : "NORMAL");

        telemetry.addLine("===== C270 / APRILTAG CLUSTER =====");
        telemetry.addData("Camera", hiveTracker.getPortal().getCameraState());
        telemetry.addData("Alliance", alliance);
        telemetry.addData("Vision status", hiveTracker.getStatus());
        telemetry.addData("Detections", hiveTracker.getDetectionCount());
        telemetry.addData("Clusters", hiveTracker.getClusterCount());
        telemetry.addData("Vision age", "%.0f ms",
                hiveTracker.ageSec() * 1000.0);
        telemetry.addData("Raw camera XYZ", "%.1f / %.1f / %.1f in",
                hiveTracker.getLastRawX(),
                hiveTracker.getLastRawY(),
                hiveTracker.getLastRawZ());
        telemetry.addData("Cluster roll", "%.1f deg",
                hiveTracker.getLastRawRoll());

        if (target != null) {
            telemetry.addData("Selected CELL", target.clusterName);
            telemetry.addData("Cluster visibility", "%d%%", target.percentFound);
            telemetry.addData("Camera range", "%.1f in", target.cameraRangeIn);
            telemetry.addData("Camera bearing", "%.1f deg", target.cameraBearingDeg);
            telemetry.addData("Target field XY", "%.1f / %.1f in",
                    target.fieldX, target.fieldY);
            telemetry.addData("Target height", "%.1f in", target.fieldZ);
        } else {
            telemetry.addLine("No fresh, scorable CELL target.");
        }

        telemetry.addLine("===== TURRET =====");
        telemetry.addData("Turret homed", turretHomed);
        telemetry.addData("Hall left/right", "%s / %s",
                magnetLeft.getState(), magnetRight.getState());
        telemetry.addData("Turret angle", "%.2f deg", currentTurretAngleDeg);
        telemetry.addData("Turret velocity", "%.1f deg/s",
                currentTurretVelocityDegPerSec);
        telemetry.addData("Aim", aimStatus);
        telemetry.addData("Auto aim", autoAimEnabled);
        telemetry.addData("Relative target", "%.2f deg", targetBearingDeg);
        telemetry.addData("Turret goal", "%.2f deg",
                turretController.getTargetDeg());
        telemetry.addData("Turret error", "%.2f deg",
                turretController.getErrorDeg(currentTurretAngleDeg));
        telemetry.addData("Turret power", "%.3f",
                turretController.getLastPower());

        telemetry.addLine("===== SHOOTER / FEED =====");
        telemetry.addData("Flywheel enabled", flywheelEnabled);
        telemetry.addData("Flywheel target", "%.0f RPM",
                AdvancedTuning.FLYWHEEL_TARGET_RPM);
        telemetry.addData("Flywheel actual", "%.0f RPM", getFlywheelRPM());
        telemetry.addData("Flywheel error", "%.0f RPM",
                AdvancedTuning.FLYWHEEL_TARGET_RPM - getFlywheelRPM());
        telemetry.addData("Flywheel ready", flywheelReady);
        telemetry.addData("Booster", gamepad1.right_trigger > 0.5 ? "REQUESTED" : "OFF");
        telemetry.addData("Intake", intakeEnabled ? "ON" : "OFF");
        telemetry.addData("Flower", gamepad1.dpad_up ? "FORWARD"
                : gamepad1.dpad_down ? "REVERSE" : "STOPPED");
        telemetry.addData("Battery", "%.2f V", getBatteryVoltage());

        telemetry.addLine("A: aim | B: flywheel | X: alliance | RB: slow drive");
        telemetry.addLine("LT: intake | LB: reverse | RT: feed | D-pad: flower/manual turret");
        telemetry.update();
    }

    private boolean isTurretCentered() {
        return isHallActive(magnetLeft.getState())
                && isHallActive(magnetRight.getState());
    }

    private boolean isHallActive(boolean state) {
        return AdvancedTuning.HALL_ACTIVE_HIGH ? state : !state;
    }

    private double readTurretAngleDeg() {
        if (!turretHomed) return 0.0;
        return (turret.getCurrentPosition() - turretZeroTicks)
                / AdvancedTuning.TURRET_TICKS_PER_OUTPUT_REV
                * 360.0 * AdvancedTuning.TURRET_ENCODER_SIGN;
    }

    private double readTurretVelocityDegPerSec() {
        return turret.getVelocity()
                / AdvancedTuning.TURRET_TICKS_PER_OUTPUT_REV
                * 360.0 * AdvancedTuning.TURRET_ENCODER_SIGN;
    }

    private double getFlywheelRPM() {
        return flywheel.getVelocity() * 60.0
                / AdvancedTuning.FLYWHEEL_TICKS_PER_REV;
    }

    private double getBatteryVoltage() {
        double lowest = Double.POSITIVE_INFINITY;
        for (VoltageSensor sensor : hardwareMap.voltageSensor) {
            double voltage = sensor.getVoltage();
            if (voltage > 0.0 && voltage < lowest) lowest = voltage;
        }
        return Double.isFinite(lowest) ? lowest : 12.0;
    }

    private void stopAll() {
        if (intake != null) intake.setPower(0.0);
        if (booster != null) booster.setPower(0.0);
        if (flywheel != null) flywheel.setPower(0.0);
        if (turret != null) turret.setPower(0.0);
        if (flower != null) flower.setPower(0.0);
        if (hiveTracker != null) hiveTracker.close();
        if (follower != null) follower.stop();
    }

    private static double clamp(double value, double min, double max) {
        return Math.max(min, Math.min(max, value));
    }
}
