package org.firstinspires.ftc.teamcode.testing;

import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.eventloop.opmode.Disabled;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.PIDFCoefficients;
import com.qualcomm.robotcore.hardware.VoltageSensor;

import org.firstinspires.ftc.robotcore.external.navigation.CurrentUnit;

import java.util.Iterator;

@Disabled
@TeleOp(name = "Flywheel PIDF Tuner v2", group = "Competition")
public class PIDFTuner extends OpMode {

    private DcMotorEx flywheelMotor;
    private DcMotor intake;
    private DcMotorEx booster;

    // Encoder ticks per revolution used for the flywheel RPM conversion.
    // Verify this against your motor and encoder configuration.
    private static final double FLYWHEEL_TICKS_PER_REV = 28.0;

    private double sdkFlywheelTicksPerRev;

    // Flywheel target
    private double targetRPM = 2800.0;
    private static final double TARGET_STEP_RPM = 10.0;

    // PIDF values
    private double P = 170.0;
    private double I = 0.0;
    private double D = 0.0;
    private double F = 12.7;

    // Adjustment steps
    private final double[] stepSizes = {
            10.0,
            1.0,
            0.1,
            0.01,
            0.001
    };

    private int stepIndex = 2;

    // Booster
    private static final double BOOSTER_TARGET_RPM = 1500.0;
    private double boosterTicksPerRev;

    // Intake
    private boolean intakeOn = false;
    private boolean previousLeftTrigger = false;

    // Booster edge detection
    private boolean previousBoosterOn = false;

    // RPM sampling: 20 samples at 100 ms = 2 seconds
    private static final int SAMPLE_COUNT = 20;
    private static final long SAMPLE_INTERVAL_MS = 100;

    private final double[] rpmSamples = new double[SAMPLE_COUNT];

    private int sampleIndex = 0;
    private int samplesCollected = 0;
    private long lastSampleTime = 0;

    private double averageRPM = 0;
    private double minimumRPM = 0;
    private double maximumRPM = 0;
    private double rpmSpread = 0;

    // Booster load measurement
    private double rpmBeforeBooster = 0;
    private double minimumRPMDuringBooster = 0;
    private double lastBoosterDrop = 0;

    private boolean boosterMeasurementActive = false;

    // Battery voltage
    private double batteryVoltage = 0;

    private void applyPIDF() {
        PIDFCoefficients coefficients =
                new PIDFCoefficients(P, I, D, F);

        flywheelMotor.setPIDFCoefficients(
                DcMotor.RunMode.RUN_USING_ENCODER,
                coefficients
        );
    }

    private void updateRPMStatistics(double currentRPM) {

        long now = System.currentTimeMillis();

        if (now - lastSampleTime < SAMPLE_INTERVAL_MS) {
            return;
        }

        lastSampleTime = now;

        rpmSamples[sampleIndex] = currentRPM;

        sampleIndex = (sampleIndex + 1) % SAMPLE_COUNT;

        if (samplesCollected < SAMPLE_COUNT) {
            samplesCollected++;
        }

        double sum = 0;
        minimumRPM = Double.MAX_VALUE;
        maximumRPM = -Double.MAX_VALUE;

        for (int i = 0; i < samplesCollected; i++) {

            double value = rpmSamples[i];

            sum += value;

            minimumRPM = Math.min(minimumRPM, value);
            maximumRPM = Math.max(maximumRPM, value);
        }

        if (samplesCollected > 0) {
            averageRPM = sum / samplesCollected;
            rpmSpread = maximumRPM - minimumRPM;
        }
    }

    private void updateBoosterMeasurement(
            boolean boosterOn,
            double currentRPM
    ) {

        if (boosterOn && !previousBoosterOn) {

            // Capture speed immediately before booster activation.
            rpmBeforeBooster = currentRPM;
            minimumRPMDuringBooster = currentRPM;

            boosterMeasurementActive = true;
        }

        if (boosterOn && boosterMeasurementActive) {

            minimumRPMDuringBooster =
                    Math.min(minimumRPMDuringBooster, currentRPM);
        }

        if (!boosterOn && previousBoosterOn) {

            lastBoosterDrop =
                    rpmBeforeBooster - minimumRPMDuringBooster;

            boosterMeasurementActive = false;
        }

        previousBoosterOn = boosterOn;
    }

    @Override
    public void init() {

        flywheelMotor =
                hardwareMap.get(DcMotorEx.class, "flywheel");

        intake =
                hardwareMap.get(DcMotor.class, "intake");

        booster =
                hardwareMap.get(DcMotorEx.class, "booster");

        // Flywheel
        flywheelMotor.setDirection(DcMotor.Direction.FORWARD);

        flywheelMotor.setMode(
                DcMotor.RunMode.RUN_USING_ENCODER
        );

        sdkFlywheelTicksPerRev =
                flywheelMotor.getMotorType().getTicksPerRev();

        // Intake
        intake.setDirection(DcMotor.Direction.REVERSE);

        intake.setMode(
                DcMotor.RunMode.RUN_WITHOUT_ENCODER
        );

        intake.setZeroPowerBehavior(
                DcMotor.ZeroPowerBehavior.BRAKE
        );

        // Booster
        booster.setDirection(DcMotor.Direction.FORWARD);

        booster.setMode(
                DcMotor.RunMode.RUN_USING_ENCODER
        );

        booster.setZeroPowerBehavior(
                DcMotor.ZeroPowerBehavior.BRAKE
        );

        boosterTicksPerRev =
                booster.getMotorType().getTicksPerRev();

        // Apply PIDF once during initialization.
        applyPIDF();

        telemetry.addLine("FLYWHEEL PIDF TUNER READY");

        telemetry.addData("Initial Target", "%.0f RPM", targetRPM);
        telemetry.addData("Initial P", "%.4f", P);
        telemetry.addData("Initial F", "%.4f", F);

        telemetry.addData(
                "Manual Ticks/Rev",
                "%.2f",
                FLYWHEEL_TICKS_PER_REV
        );

        telemetry.addData(
                "SDK Motor Ticks/Rev",
                "%.2f",
                sdkFlywheelTicksPerRev
        );

        telemetry.addLine(
                "Check encoder resolution before tuning."
        );

        telemetry.update();
    }

    @Override
    public void loop() {

        double step = stepSizes[stepIndex];

        // -----------------------------------------
        // TARGET RPM
        // -----------------------------------------

        if (gamepad1.yWasPressed()) {
            targetRPM += TARGET_STEP_RPM;
        }

        if (gamepad1.aWasPressed()) {
            targetRPM = Math.max(
                    0,
                    targetRPM - TARGET_STEP_RPM
            );
        }

        // -----------------------------------------
        // ADJUSTMENT STEP
        // -----------------------------------------

        if (gamepad1.bWasPressed()) {

            stepIndex++;

            if (stepIndex >= stepSizes.length) {
                stepIndex = 0;
            }
        }

        step = stepSizes[stepIndex];

        // -----------------------------------------
        // PIDF ADJUSTMENTS
        // -----------------------------------------

        boolean pidfChanged = false;

        if (gamepad1.dpadUpWasPressed()) {
            P += step;
            pidfChanged = true;
        }

        if (gamepad1.dpadDownWasPressed()) {
            P = Math.max(0, P - step);
            pidfChanged = true;
        }

        if (gamepad1.dpadRightWasPressed()) {
            F += step;
            pidfChanged = true;
        }

        if (gamepad1.dpadLeftWasPressed()) {
            F = Math.max(0, F - step);
            pidfChanged = true;
        }

        // Only communicate new PIDF values when they change.
        if (pidfChanged) {
            applyPIDF();
        }

        // -----------------------------------------
        // FLYWHEEL VELOCITY
        // -----------------------------------------

        double targetVelocityTPS =
                targetRPM * FLYWHEEL_TICKS_PER_REV / 60.0;

        flywheelMotor.setVelocity(targetVelocityTPS);

        double currentVelocityTPS =
                flywheelMotor.getVelocity();

        double currentRPM =
                currentVelocityTPS * 60.0 /
                        FLYWHEEL_TICKS_PER_REV;

        double rpmError = targetRPM - currentRPM;

        double velocityError =
                targetVelocityTPS - currentVelocityTPS;

        // -----------------------------------------
        // RPM STATISTICS
        // -----------------------------------------

        updateRPMStatistics(currentRPM);

        // -----------------------------------------
        // INTAKE
        // -----------------------------------------

        boolean leftTriggerPressed =
                gamepad1.left_trigger > 0.5;

        if (leftTriggerPressed && !previousLeftTrigger) {
            intakeOn = !intakeOn;
        }

        previousLeftTrigger = leftTriggerPressed;

        if (gamepad1.left_bumper) {
            intake.setPower(-1.0);
        } else if (intakeOn) {
            intake.setPower(1.0);
        } else {
            intake.setPower(0);
        }

        // -----------------------------------------
        // BOOSTER
        // -----------------------------------------

        double boosterTargetTPS =
                BOOSTER_TARGET_RPM * boosterTicksPerRev / 60.0;

        boolean boosterOn =
                gamepad1.right_trigger > 0.5;

        if (boosterOn) {
            booster.setVelocity(boosterTargetTPS);
        } else {
            booster.setPower(0);
        }

        double boosterCurrentTPS =
                booster.getVelocity();

        double boosterCurrentRPM =
                boosterCurrentTPS * 60.0 / boosterTicksPerRev;

        updateBoosterMeasurement(boosterOn, currentRPM);

        // -----------------------------------------
        // BATTERY VOLTAGE
        // -----------------------------------------

        batteryVoltage = 0;

        for (VoltageSensor sensor : hardwareMap.voltageSensor) {
            batteryVoltage = sensor.getVoltage();
            break;
        }

        // -----------------------------------------
        // READ BACK APPLIED PIDF
        // -----------------------------------------

        PIDFCoefficients appliedPIDF =
                flywheelMotor.getPIDFCoefficients(
                        DcMotor.RunMode.RUN_USING_ENCODER
                );

        // -----------------------------------------
        // FLYWHEEL TELEMETRY
        // -----------------------------------------

        telemetry.addLine("========== FLYWHEEL ==========");

        telemetry.addData("Target RPM", "%.1f", targetRPM);
        telemetry.addData("Current RPM", "%.1f", currentRPM);
        telemetry.addData("RPM Error", "%.1f", rpmError);

        telemetry.addData("Target TPS", "%.2f", targetVelocityTPS);
        telemetry.addData("Current TPS", "%.2f", currentVelocityTPS);
        telemetry.addData("TPS Error", "%.2f", velocityError);

        telemetry.addLine("========== RPM STABILITY ==========");

        telemetry.addData(
                "2s Average RPM",
                "%.1f",
                averageRPM
        );

        telemetry.addData(
                "2s Minimum RPM",
                "%.1f",
                minimumRPM
        );

        telemetry.addData(
                "2s Maximum RPM",
                "%.1f",
                maximumRPM
        );

        telemetry.addData(
                "2s RPM Spread",
                "%.1f",
                rpmSpread
        );

        telemetry.addData(
                "Samples",
                "%d / %d",
                samplesCollected,
                SAMPLE_COUNT
        );

        telemetry.addLine("========== PIDF ==========");

        telemetry.addData("P (configured)", "%.4f", P);
        telemetry.addData("I (configured)", "%.4f", I);
        telemetry.addData("D (configured)", "%.4f", D);
        telemetry.addData("F (configured)", "%.4f", F);

        telemetry.addData("P (applied)", "%.4f", appliedPIDF.p);
        telemetry.addData("I (applied)", "%.4f", appliedPIDF.i);
        telemetry.addData("D (applied)", "%.4f", appliedPIDF.d);
        telemetry.addData("F (applied)", "%.4f", appliedPIDF.f);

        telemetry.addData("Adjustment Step", "%.4f", step);

        telemetry.addLine("========== BOOSTER LOAD TEST ==========");

        telemetry.addData(
                "Booster",
                boosterOn ? "ON" : "OFF"
        );

        telemetry.addData(
                "Booster Target RPM",
                "%.1f",
                BOOSTER_TARGET_RPM
        );

        telemetry.addData(
                "Booster Current RPM",
                "%.1f",
                boosterCurrentRPM
        );

        telemetry.addData(
                "RPM Before Booster",
                "%.1f",
                rpmBeforeBooster
        );

        telemetry.addData(
                "Minimum During Booster",
                "%.1f",
                minimumRPMDuringBooster
        );

        telemetry.addData(
                "Last RPM Drop",
                "%.1f RPM",
                lastBoosterDrop
        );

        telemetry.addLine("========== HARDWARE ==========");

        telemetry.addData(
                "Battery Voltage",
                "%.2f V",
                batteryVoltage
        );

        telemetry.addData(
                "Flywheel Ticks/Rev",
                "%.2f",
                FLYWHEEL_TICKS_PER_REV
        );

        telemetry.addData(
                "SDK Motor Ticks/Rev",
                "%.2f",
                sdkFlywheelTicksPerRev
        );

        telemetry.addData(
                "Booster Ticks/Rev",
                "%.2f",
                boosterTicksPerRev
        );

        telemetry.addLine("========== CONTROLS ==========");

        telemetry.addLine("Y/A: Increase/Decrease Target RPM");
        telemetry.addLine("B: Cycle Adjustment Step");
        telemetry.addLine("D-pad Up/Down: Adjust P");
        telemetry.addLine("D-pad Left/Right: Adjust F");
        telemetry.addLine("Left Trigger: Toggle Intake");
        telemetry.addLine("Left Bumper: Reverse Intake");
        telemetry.addLine("Right Trigger: Run Booster");

        telemetry.update();
    }

    @Override
    public void stop() {

        flywheelMotor.setPower(0);
        intake.setPower(0);
        booster.setPower(0);
    }
}