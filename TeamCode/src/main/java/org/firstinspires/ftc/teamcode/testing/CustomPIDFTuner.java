package org.firstinspires.ftc.teamcode.testing;

import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.eventloop.opmode.Disabled;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.VoltageSensor;

/**
 * Java-side flywheel velocity controller and diagnostic tuner for MasterMinds.
 *
 * This OpMode intentionally does NOT call setVelocity() or configure the Hub's
 * RUN_USING_ENCODER PIDF controller. It reads encoder velocity and writes
 * motor power itself while the flywheel is in RUN_WITHOUT_ENCODER.
 *
 * IMPORTANT:
 * - TICKS_PER_REV must match the configured flywheel encoder (currently 28).
 * - Kp/Ki/Kd/Kf below are custom-controller gains, NOT REV Hub PIDF gains.
 * - Starting gains are conservative estimates and must be tuned on the robot.
 * - The advisor is a heuristic diagnostic aid, not an automatic tuner.
 */
@Disabled
@TeleOp(name = "Custom Flywheel PIDF Tuner", group = "Testing")
public class CustomPIDFTuner extends OpMode {

    // ============================================================
    // MASTERMINDS HARDWARE CONFIGURATION
    // Matches the current V1TeleOp hardware names and directions.
    // ============================================================

    private static final String FLYWHEEL_NAME = "flywheel";
    private static final String INTAKE_NAME = "intake";
    private static final String BOOSTER_NAME = "booster";

    private static final double TICKS_PER_REV = 28.0;
    private static final double DEFAULT_TARGET_RPM = 2800.0;
    private static final double TARGET_STEP_RPM = 50.0;
    private static final double BOOSTER_POWER = 1.0;
    private static final double BOOSTER_IDLE_POWER = -0.1;

    // The custom controller's output is intentionally capped below full power.
    private static final double MAX_FLYWHEEL_POWER = 0.85;

    // Custom gains: output = Kp*error + Ki*integral - Kd*d(measured speed)/dt
    //                         + Kf*target speed.
    //
    // These are NOT the built-in REV values (150, 0, 0, 12.7).
    // Kf=0.00040 gives about 0.52 feedforward at 2800 RPM.
    // Kp=0.00020 gives a modest startup correction at the same target.
    private static final double DEFAULT_KP = 0.00020;
    private static final double DEFAULT_KI = 0.0;
    private static final double DEFAULT_KD = 0.0;
    private static final double DEFAULT_KF = 0.00040;

    private static final double MAX_KP = 0.02;
    private static final double MAX_KI = 0.0002;
    private static final double MAX_KD = 0.001;
    private static final double MAX_KF = 0.002;

    // Speed filtering: first-order low-pass filter, time constant in seconds.
    private static final double VELOCITY_FILTER_TAU_SEC = 0.045;

    // Telemetry statistics: 60 samples at 40 ms is about 2.4 seconds.
    private static final int WINDOW_SIZE = 60;
    private static final long SAMPLE_INTERVAL_NS = 40_000_000L;
    private static final double SETTLE_TOLERANCE_FRACTION = 0.02;
    private static final long SETTLE_HOLD_NS = 250_000_000L;

    private DcMotorEx flywheel;
    private DcMotor intake;
    private DcMotor booster;

    private double targetRPM = DEFAULT_TARGET_RPM;
    private boolean flywheelEnabled = false;

    private double kP = DEFAULT_KP;
    private double kI = DEFAULT_KI;
    private double kD = DEFAULT_KD;
    private double kF = DEFAULT_KF;

    private enum Gain { P, I, D, F }
    private Gain selectedGain = Gain.F;
    private int stepIndex = 3;

    private final double[][] gainSteps = {
            {0.00010, 0.00005, 0.00001, 0.000005},       // P
            {0.000010, 0.000001, 0.0000001, 0.00000001}, // I
            {0.000010, 0.000001, 0.0000001, 0.00000001}, // D
            {0.00010, 0.00005, 0.00001, 0.000005}        // F
    };

    private boolean intakeOn = false;
    private boolean previousIntakeTrigger = false;
    private boolean previousBoosterOn = false;
    private boolean previousBackButton = false;
    private boolean previousStartButton = false;

    private long previousLoopNs = 0;
    private long lastSampleNs = 0;
    private double loopDt = 0.02;

    private double rawTPS = 0;
    private double filteredTPS = 0;
    private double previousFilteredTPS = 0;
    private boolean filterInitialized = false;

    private double errorTPS = 0;
    private double errorRPM = 0;
    private double pOutput = 0;
    private double iOutput = 0;
    private double dOutput = 0;
    private double fOutput = 0;
    private double requestedPower = 0;
    private double appliedPower = 0;
    private double integralError = 0;
    private double batteryVoltage = 0;

    private final double[] rpmWindow = new double[WINDOW_SIZE];
    private int windowIndex = 0;
    private int windowCount = 0;
    private double windowAverageRPM = 0;
    private double windowMinRPM = 0;
    private double windowMaxRPM = 0;
    private double windowStdDevRPM = 0;
    private int errorZeroCrossings = 0;

    // Target-change / spin-up response measurements.
    private long responseStartNs = 0;
    private long inToleranceSinceNs = 0;
    private boolean responseActive = false;
    private boolean responseSettled = false;
    private double responsePeakRPM = 0;
    private double lastOvershootRPM = 0;
    private double lastSettlingSec = -1;

    // Booster load test measurements.
    private double rpmBeforeBooster = 0;
    private double minimumRPMDuringBooster = 0;
    private double lastBoosterDropRPM = 0;
    private long boosterReleaseNs = 0;
    private long boosterRecoveryInToleranceSinceNs = 0;
    private double lastBoosterRecoverySec = -1;
    private boolean boosterRecoveryPending = false;

    private String advisorHeadline = "WAITING";
    private String advisorDetail = "Enable the flywheel, let it stabilize, then review the diagnosis.";
    private String recommendedGain = "F";
    private double recommendedDelta = 0;

    private double clamp(double value, double min, double max) {
        return Math.max(min, Math.min(max, value));
    }

    private double targetTPS() {
        return targetRPM * TICKS_PER_REV / 60.0;
    }

    private double filteredRPM() {
        return filteredTPS * 60.0 / TICKS_PER_REV;
    }

    private double currentGainValue(Gain gain) {
        switch (gain) {
            case P: return kP;
            case I: return kI;
            case D: return kD;
            default: return kF;
        }
    }

    private void setGainValue(Gain gain, double value) {
        switch (gain) {
            case P: kP = clamp(value, 0, MAX_KP); break;
            case I: kI = clamp(value, 0, MAX_KI); break;
            case D: kD = clamp(value, 0, MAX_KD); break;
            case F: kF = clamp(value, 0, MAX_KF); break;
        }
    }

    private int gainIndex(Gain gain) {
        switch (gain) {
            case P: return 0;
            case I: return 1;
            case D: return 2;
            default: return 3;
        }
    }

    private double selectedStep() {
        return gainSteps[gainIndex(selectedGain)][stepIndex];
    }

    private void resetControllerState() {
        integralError = 0;
        previousFilteredTPS = filteredTPS;
        previousLoopNs = System.nanoTime();
    }

    private void beginResponseMeasurement() {
        responseStartNs = System.nanoTime();
        inToleranceSinceNs = 0;
        responseActive = flywheelEnabled && targetRPM > 0;
        responseSettled = false;
        responsePeakRPM = filteredRPM();
        lastSettlingSec = -1;
        lastOvershootRPM = 0;

        // Discard samples from the previous target/gain so the advisor never
        // mixes old operating conditions into the next diagnosis.
        windowIndex = 0;
        windowCount = 0;
        windowAverageRPM = 0;
        windowMinRPM = 0;
        windowMaxRPM = 0;
        windowStdDevRPM = 0;
        errorZeroCrossings = 0;
        lastSampleNs = 0;
    }

    private void updateResponseMeasurement(long now) {
        if (!responseActive || !flywheelEnabled || targetRPM <= 0) return;

        double rpm = filteredRPM();
        responsePeakRPM = Math.max(responsePeakRPM, rpm);
        lastOvershootRPM = Math.max(0, responsePeakRPM - targetRPM);

        double tolerance = Math.max(40.0, targetRPM * SETTLE_TOLERANCE_FRACTION);
        if (Math.abs(targetRPM - rpm) <= tolerance) {
            if (inToleranceSinceNs == 0) inToleranceSinceNs = now;
            if (!responseSettled && now - inToleranceSinceNs >= SETTLE_HOLD_NS) {
                responseSettled = true;
                lastSettlingSec = (now - responseStartNs) / 1e9;
                responseActive = false;
            }
        } else {
            inToleranceSinceNs = 0;
        }
    }

    private void sampleWindow(long now) {
        if (now - lastSampleNs < SAMPLE_INTERVAL_NS) return;
        lastSampleNs = now;

        double rpm = filteredRPM();
        rpmWindow[windowIndex] = rpm;
        windowIndex = (windowIndex + 1) % WINDOW_SIZE;
        if (windowCount < WINDOW_SIZE) windowCount++;

        double sum = 0;
        windowMinRPM = Double.POSITIVE_INFINITY;
        windowMaxRPM = Double.NEGATIVE_INFINITY;
        for (int i = 0; i < windowCount; i++) {
            double value = rpmWindow[i];
            sum += value;
            windowMinRPM = Math.min(windowMinRPM, value);
            windowMaxRPM = Math.max(windowMaxRPM, value);
        }
        windowAverageRPM = windowCount == 0 ? 0 : sum / windowCount;

        double squaredError = 0;
        errorZeroCrossings = 0;
        double deadband = Math.max(15.0, targetRPM * 0.005);
        double previousError = 0;
        boolean hasPreviousError = false;

        // The ring buffer wraps. Walk it from the oldest sample to the newest
        // so crossing counts reflect time order rather than array index order.
        int oldestIndex = windowCount == WINDOW_SIZE ? windowIndex : 0;
        for (int j = 0; j < windowCount; j++) {
            int index = (oldestIndex + j) % WINDOW_SIZE;
            double value = rpmWindow[index];
            double deviation = value - windowAverageRPM;
            squaredError += deviation * deviation;

            double sampleError = targetRPM - value;
            if (Math.abs(sampleError) > deadband) {
                if (hasPreviousError
                        && Math.signum(sampleError) != Math.signum(previousError)) {
                    errorZeroCrossings++;
                }
                previousError = sampleError;
                hasPreviousError = true;
            }
        }
        windowStdDevRPM = windowCount == 0
                ? 0 : Math.sqrt(squaredError / windowCount);
    }

    private void updateBoosterTest(boolean boosterOn, long now) {
        double rpm = filteredRPM();

        if (boosterOn && !previousBoosterOn) {
            rpmBeforeBooster = rpm;
            minimumRPMDuringBooster = rpm;
            boosterRecoveryPending = false;
            lastBoosterRecoverySec = -1;
        }

        if (boosterOn) {
            minimumRPMDuringBooster = Math.min(minimumRPMDuringBooster, rpm);
        }

        if (!boosterOn && previousBoosterOn) {
            lastBoosterDropRPM = Math.max(0, rpmBeforeBooster - minimumRPMDuringBooster);
            boosterReleaseNs = now;
            boosterRecoveryInToleranceSinceNs = 0;
            boosterRecoveryPending = true;
        }

        if (!boosterOn && boosterRecoveryPending && targetRPM > 0 && flywheelEnabled) {
            double recoveryTolerance = Math.max(50.0, targetRPM * 0.03);
            if (Math.abs(targetRPM - rpm) <= recoveryTolerance) {
                if (boosterRecoveryInToleranceSinceNs == 0) {
                    boosterRecoveryInToleranceSinceNs = now;
                }
                if (now - boosterRecoveryInToleranceSinceNs >= SETTLE_HOLD_NS) {
                    lastBoosterRecoverySec = (now - boosterReleaseNs) / 1e9;
                    boosterRecoveryPending = false;
                }
            } else {
                boosterRecoveryInToleranceSinceNs = 0;
            }
        }

        previousBoosterOn = boosterOn;
    }

    private void updateAdvisor() {
        recommendedGain = "F";
        recommendedDelta = 0;

        if (!flywheelEnabled) {
            advisorHeadline = "MOTOR DISABLED";
            advisorDetail = "Press X to enable. Keep the robot secured and clear of moving parts.";
            return;
        }
        if (targetRPM <= 0) {
            advisorHeadline = "NO SPEED TARGET";
            advisorDetail = "Increase the target with Y before tuning.";
            return;
        }
        if (windowCount < WINDOW_SIZE) {
            advisorHeadline = "COLLECTING DATA";
            advisorDetail = "Hold the target steady until the full 2.4-second measurement window is collected.";
            return;
        }

        double meanError = targetRPM - windowAverageRPM;
        double absoluteMeanError = Math.abs(meanError);
        double variationLimit = Math.max(25.0, targetRPM * 0.012);
        double errorPercent = 100.0 * absoluteMeanError / Math.max(1.0, targetRPM);

        if (appliedPower >= MAX_FLYWHEEL_POWER - 0.015 && meanError > targetRPM * 0.04) {
            advisorHeadline = "POWER LIMIT / CHECK LOAD";
            advisorDetail = "Output is near its safety cap while speed is low. Do NOT add P. Check battery, friction, obstruction, target RPM, and whether the flywheel can reach this speed.";
            return;
        }

        if (errorZeroCrossings >= 5 && windowStdDevRPM > variationLimit) {
            advisorHeadline = "SPEED HUNTING DETECTED";
            recommendedGain = "P";
            recommendedDelta = -Math.max(kP * 0.10, gainSteps[0][3]);
            advisorDetail = String.format(
                    "RPM repeatedly crosses the target and varies by %.1f RPM. Select P and reduce it about 10%% (suggested %.6f). If this persists, inspect measurement noise before adding D.",
                    windowStdDevRPM, Math.abs(recommendedDelta));
            return;
        }

        if (absoluteMeanError > targetRPM * 0.02
                && windowStdDevRPM < variationLimit
                && windowAverageRPM > targetRPM * 0.55) {
            recommendedGain = "F";
            recommendedDelta = Math.max(gainSteps[3][3], Math.abs(kF) * 0.05);
            if (meanError < 0) recommendedDelta = -recommendedDelta;
            advisorHeadline = meanError > 0 ? "STEADY SPEED IS LOW" : "STEADY SPEED IS HIGH";
            advisorDetail = String.format(
                    "The speed is relatively steady but averages %.1f RPM %s target. Select F and %s it by about %.6f (roughly 5%%). Change only one gain, then collect a fresh window.",
                    absoluteMeanError,
                    meanError > 0 ? "below" : "above",
                    meanError > 0 ? "increase" : "decrease",
                    Math.abs(recommendedDelta));
            return;
        }

        if (lastBoosterRecoverySec > 1.0 && errorZeroCrossings < 4) {
            advisorHeadline = "SLOW LOAD RECOVERY";
            recommendedGain = "P";
            recommendedDelta = Math.max(gainSteps[0][3], kP * 0.05);
            advisorDetail = String.format(
                    "The last booster test took %.2f s to recover. If the speed trace is not oscillating, select P and increase about 5%% (suggested +%.6f). Repeat the same booster test.",
                    lastBoosterRecoverySec, recommendedDelta);
            return;
        }

        if (windowStdDevRPM > variationLimit) {
            advisorHeadline = "RPM VARIATION";
            recommendedGain = "P";
            recommendedDelta = -Math.max(gainSteps[0][3], kP * 0.05);
            advisorDetail = String.format(
                    "The rolling standard deviation is %.1f RPM. First reduce P by about 5%% (suggested %.6f) and retest. Do not add D until encoder noise and mechanical vibration are ruled out.",
                    windowStdDevRPM, Math.abs(recommendedDelta));
            return;
        }

        if (errorPercent <= 2.0 && windowStdDevRPM <= variationLimit) {
            advisorHeadline = "GOOD: HOLD THESE GAINS";
            advisorDetail = "Average speed error and variation are within the current tuning thresholds. Run several repeatable booster tests before saving these values.";
            return;
        }

        advisorHeadline = "KEEP TESTING";
        advisorDetail = "No single gain change is strongly justified yet. Keep target, battery state, and booster timing consistent; collect another measurement window.";
    }

    private void adjustSelectedGain(double direction) {
        setGainValue(selectedGain, currentGainValue(selectedGain) + direction * selectedStep());
        integralError = 0;
        beginResponseMeasurement();
    }

    private void resetStatistics() {
        windowIndex = 0;
        windowCount = 0;
        windowAverageRPM = 0;
        windowMinRPM = 0;
        windowMaxRPM = 0;
        windowStdDevRPM = 0;
        errorZeroCrossings = 0;
        lastBoosterDropRPM = 0;
        lastBoosterRecoverySec = -1;
        beginResponseMeasurement();
    }

    @Override
    public void init() {
        flywheel = hardwareMap.get(DcMotorEx.class, FLYWHEEL_NAME);
        intake = hardwareMap.get(DcMotor.class, INTAKE_NAME);
        booster = hardwareMap.get(DcMotor.class, BOOSTER_NAME);

        flywheel.setDirection(DcMotor.Direction.FORWARD);
        flywheel.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        flywheel.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);
        flywheel.setPower(0);

        intake.setDirection(DcMotor.Direction.REVERSE);
        intake.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        intake.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        intake.setPower(0);

        booster.setDirection(DcMotor.Direction.FORWARD);
        booster.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        booster.setPower(BOOSTER_IDLE_POWER);

        for (VoltageSensor sensor : hardwareMap.voltageSensor) {
            batteryVoltage = sensor.getVoltage();
            break;
        }

        telemetry.addLine("MASTERMINDS CUSTOM FLYWHEEL PIDF");
        telemetry.addLine("Java-side controller | RUN_WITHOUT_ENCODER");
        telemetry.addData("Encoder scale", "%.1f ticks/rev (verify)", TICKS_PER_REV);
        telemetry.addData("Initial target", "%.0f RPM", targetRPM);
        telemetry.addData("Initial gains", "P %.6f | I %.8f | D %.8f | F %.6f",
                kP, kI, kD, kF);
        telemetry.addLine("Flywheel starts DISABLED. Press X after checking the robot.");
        telemetry.update();
    }

    @Override
    public void loop() {
        long now = System.nanoTime();
        if (previousLoopNs != 0) {
            loopDt = clamp((now - previousLoopNs) / 1e9, 0.002, 0.100);
        }
        previousLoopNs = now;

        // User controls.
        if (gamepad1.xWasPressed()) {
            flywheelEnabled = !flywheelEnabled;
            integralError = 0;
            if (flywheelEnabled) beginResponseMeasurement();
            else {
                flywheel.setPower(0);
                responseActive = false;
            }
        }

        if (gamepad1.yWasPressed()) {
            targetRPM = Math.min(3500, targetRPM + TARGET_STEP_RPM);
            integralError = 0;
            beginResponseMeasurement();
        }
        if (gamepad1.aWasPressed()) {
            targetRPM = Math.max(0, targetRPM - TARGET_STEP_RPM);
            integralError = 0;
            beginResponseMeasurement();
        }

        if (gamepad1.dpadLeftWasPressed()) {
            selectedGain = Gain.values()[(selectedGain.ordinal() + 3) % 4];
        }
        if (gamepad1.dpadRightWasPressed()) {
            selectedGain = Gain.values()[(selectedGain.ordinal() + 1) % 4];
        }
        if (gamepad1.dpadUpWasPressed()) adjustSelectedGain(1);
        if (gamepad1.dpadDownWasPressed()) adjustSelectedGain(-1);

        if (gamepad1.bWasPressed()) {
            stepIndex = (stepIndex + 1) % 4;
        }
        boolean backPressed = gamepad1.back && !previousBackButton;
        boolean startPressed = gamepad1.start && !previousStartButton;
        previousBackButton = gamepad1.back;
        previousStartButton = gamepad1.start;

        if (backPressed) {
            kP = DEFAULT_KP;
            kI = DEFAULT_KI;
            kD = DEFAULT_KD;
            kF = DEFAULT_KF;
            integralError = 0;
            beginResponseMeasurement();
        }
        if (startPressed) resetStatistics();

        // Read encoder velocity. getVelocity() remains available in
        // RUN_WITHOUT_ENCODER; the Hub's closed-loop velocity controller is not used.
        rawTPS = flywheel.getVelocity();
        if (!filterInitialized) {
            filteredTPS = rawTPS;
            previousFilteredTPS = rawTPS;
            filterInitialized = true;
        } else {
            double alpha = loopDt / (VELOCITY_FILTER_TAU_SEC + loopDt);
            filteredTPS += alpha * (rawTPS - filteredTPS);
        }

        double desiredTPS = targetTPS();
        errorTPS = desiredTPS - filteredTPS;
        errorRPM = targetRPM - filteredRPM();

        // Custom PIDF calculation. Derivative is applied to measured speed,
        // not target error, to avoid derivative kick on target changes.
        if (flywheelEnabled && targetRPM > 0) {
            pOutput = kP * errorTPS;
            fOutput = kF * desiredTPS;

            double candidateIntegral = integralError + errorTPS * loopDt;
            double candidateIOutput = clamp(kI * candidateIntegral, -0.20, 0.20);
            double candidateDOutput = -kD * (filteredTPS - previousFilteredTPS) / loopDt;
            double candidateTotal = fOutput + pOutput + candidateIOutput + candidateDOutput;

            // Conditional integration prevents winding up while output is saturated.
            if ((candidateTotal >= 0 && candidateTotal <= MAX_FLYWHEEL_POWER)
                    || (candidateTotal > MAX_FLYWHEEL_POWER && errorTPS < 0)
                    || (candidateTotal < 0 && errorTPS > 0)) {
                integralError = candidateIntegral;
            }

            iOutput = clamp(kI * integralError, -0.20, 0.20);
            dOutput = candidateDOutput;
            requestedPower = fOutput + pOutput + iOutput + dOutput;
            appliedPower = clamp(requestedPower, 0, MAX_FLYWHEEL_POWER);
            flywheel.setPower(appliedPower);
        } else {
            pOutput = 0;
            iOutput = 0;
            dOutput = 0;
            fOutput = 0;
            requestedPower = 0;
            appliedPower = 0;
            integralError = 0;
            flywheel.setPower(0);
        }

        previousFilteredTPS = filteredTPS;

        // Intake behavior matches the team's existing PIDFTuner.
        boolean intakeTrigger = gamepad1.left_trigger > 0.5;
        if (intakeTrigger && !previousIntakeTrigger) intakeOn = !intakeOn;
        previousIntakeTrigger = intakeTrigger;

        if (gamepad1.left_bumper) intake.setPower(-1.0);
        else if (intakeOn) intake.setPower(1.0);
        else intake.setPower(0);

        // Booster behavior matches V1TeleOp: full forward while held,
        // slight reverse idle when released. This makes the load test representative.
        boolean boosterOn = gamepad1.right_trigger > 0.5;
        booster.setPower(boosterOn ? BOOSTER_POWER : BOOSTER_IDLE_POWER);

        sampleWindow(now);
        updateResponseMeasurement(now);
        updateBoosterTest(boosterOn, now);
        updateAdvisor();

        batteryVoltage = 0;
        for (VoltageSensor sensor : hardwareMap.voltageSensor) {
            batteryVoltage = sensor.getVoltage();
            break;
        }

        double rawRPM = rawTPS * 60.0 / TICKS_PER_REV;
        double currentRPM = filteredRPM();
        double selectedValue = currentGainValue(selectedGain);
        double suggestedValue = currentGainValue(
                "P".equals(recommendedGain) ? Gain.P :
                "I".equals(recommendedGain) ? Gain.I :
                "D".equals(recommendedGain) ? Gain.D : Gain.F
        );

        telemetry.addLine("========== CUSTOM FLYWHEEL CONTROLLER ==========");
        telemetry.addData("State", flywheelEnabled ? "RUNNING" : "DISABLED (press X)");
        telemetry.addData("Target", "%.0f RPM | %.1f TPS", targetRPM, desiredTPS);
        telemetry.addData("Measured RPM", "raw %.1f | filtered %.1f", rawRPM, currentRPM);
        telemetry.addData("Error", "%+.1f RPM | %+.1f TPS", errorRPM, errorTPS);
        telemetry.addData("Motor output", "%.3f / %.2f max", appliedPower, MAX_FLYWHEEL_POWER);
        telemetry.addData("Output headroom", "%.1f%%", 100.0 * (MAX_FLYWHEEL_POWER - appliedPower) / MAX_FLYWHEEL_POWER);
        telemetry.addData("Loop dt", "%.1f ms", loopDt * 1000.0);
        telemetry.addData("Battery", "%.2f V", batteryVoltage);

        telemetry.addLine("========== PIDF CONTRIBUTIONS ==========");
        telemetry.addData("P", "gain %.7f | output %+.4f", kP, pOutput);
        telemetry.addData("I", "gain %.9f | output %+.4f", kI, iOutput);
        telemetry.addData("D", "gain %.9f | output %+.4f", kD, dOutput);
        telemetry.addData("F", "gain %.7f | output %+.4f", kF, fOutput);
        telemetry.addData("Unclamped total", "%+.4f", requestedPower);
        telemetry.addData("Integral state", "%.3f TPS*s", integralError);

        telemetry.addLine("========== ROLLING SPEED QUALITY (2.4 s) ==========");
        telemetry.addData("Samples", "%d / %d", windowCount, WINDOW_SIZE);
        telemetry.addData("Average RPM", "%.1f", windowAverageRPM);
        telemetry.addData("Minimum RPM", "%.1f", windowCount > 0 ? windowMinRPM : 0);
        telemetry.addData("Maximum RPM", "%.1f", windowCount > 0 ? windowMaxRPM : 0);
        telemetry.addData("Peak-to-peak", "%.1f RPM", windowCount > 0 ? windowMaxRPM - windowMinRPM : 0);
        telemetry.addData("Std deviation", "%.1f RPM", windowStdDevRPM);
        telemetry.addData("Target crossings", "%d", errorZeroCrossings);

        telemetry.addLine("========== STEP RESPONSE ==========");
        telemetry.addData("Settled", responseSettled ? "YES" : (responseActive ? "MEASURING" : "NO RECENT TEST"));
        telemetry.addData("Settling time", lastSettlingSec < 0 ? "not yet measured" : String.format("%.2f s", lastSettlingSec));
        telemetry.addData("Peak overshoot", "%.1f RPM", lastOvershootRPM);
        telemetry.addData("Settle tolerance", "%.1f RPM", Math.max(40.0, targetRPM * SETTLE_TOLERANCE_FRACTION));

        telemetry.addLine("========== BOOSTER LOAD TEST ==========");
        telemetry.addData("Booster", boosterOn ? "ON" : "IDLE");
        telemetry.addData("RPM before / minimum", "%.1f / %.1f", rpmBeforeBooster, minimumRPMDuringBooster);
        telemetry.addData("Last drop", "%.1f RPM", lastBoosterDropRPM);
        telemetry.addData("Recovery time", lastBoosterRecoverySec < 0
                ? (boosterRecoveryPending ? "recovering..." : "not measured")
                : String.format("%.2f s", lastBoosterRecoverySec));

        telemetry.addLine("========== TUNING ADVISOR ==========");
        telemetry.addData("DIAGNOSIS", advisorHeadline);
        telemetry.addData("NEXT ACTION", advisorDetail);
        telemetry.addData("Suggested gain", "%s %+.7f", recommendedGain, recommendedDelta);
        telemetry.addData("Suggested new value", "%.7f", suggestedValue + recommendedDelta);
        telemetry.addData("Advisor confidence", windowCount < WINDOW_SIZE ? "LOW - collecting samples"
                : (errorZeroCrossings >= 5 || windowStdDevRPM > Math.max(25.0, targetRPM * 0.012)
                ? "MEDIUM - verify with repeat test" : "MEDIUM - repeat at least 3 times"));

        telemetry.addLine("========== SELECTED TUNING CONTROL ==========");
        telemetry.addData("Selected gain", selectedGain.name());
        telemetry.addData("Current value", "%.9f", selectedValue);
        telemetry.addData("Adjustment step", "%.9f", selectedStep());
        telemetry.addLine("X: enable/disable flywheel | Y/A: target +/− 50 RPM");
        telemetry.addLine("D-pad L/R: select P/I/D/F | D-pad U/D: adjust selected gain");
        telemetry.addLine("B: cycle step | BACK: reset gains | START: clear statistics");
        telemetry.addLine("LT: toggle intake | LB: reverse intake | RT: booster load test");
        telemetry.addLine("Verify 28 ticks/rev. Do not tune with people near moving parts.");

        telemetry.update();
    }

    @Override
    public void stop() {
        if (flywheel != null) flywheel.setPower(0);
        if (intake != null) intake.setPower(0);
        if (booster != null) booster.setPower(0);
    }
}
