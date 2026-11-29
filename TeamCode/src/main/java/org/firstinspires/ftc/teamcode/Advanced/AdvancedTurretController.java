package org.firstinspires.ftc.teamcode.Advanced;

/**
 * Motion-profiled turret controller with position, velocity, and
 * acceleration feedforward.
 *
 * The controller is an original implementation using the team's current
 * turret encoder scale and the general profiled-control approach used in the
 * existing advanced TeleOp and ICE DECODE code.
 */
public final class AdvancedTurretController {
    private double profilePositionDeg;
    private double profileVelocityDegPerSec;
    private double profileAccelerationDegPerSec2;
    private double targetDeg;
    private double lastPower;

    public void reset(double measuredAngleDeg) {
        profilePositionDeg = measuredAngleDeg;
        profileVelocityDegPerSec = 0.0;
        profileAccelerationDegPerSec2 = 0.0;
        targetDeg = measuredAngleDeg;
        lastPower = 0.0;
    }

    public void setTargetDeg(double requestedTargetDeg, double measuredAngleDeg) {
        double nearest = nearestEquivalent(requestedTargetDeg, measuredAngleDeg);
        targetDeg = clamp(nearest,
                -AdvancedTuning.TURRET_SOFT_LIMIT_DEG,
                AdvancedTuning.TURRET_SOFT_LIMIT_DEG);
    }

    public double update(double dt, double measuredAngleDeg,
                         double measuredVelocityDegPerSec, double batteryVoltage) {
        dt = clamp(dt, 0.003, 0.05);

        double positionError = targetDeg - profilePositionDeg;
        double stoppingVelocity = Math.signum(positionError) * Math.min(
                AdvancedTuning.TURRET_MAX_VELOCITY_DEG_PER_SEC,
                Math.sqrt(2.0 * AdvancedTuning.TURRET_MAX_ACCEL_DEG_PER_SEC2
                        * Math.abs(positionError))
        );

        double maxVelocityChange =
                AdvancedTuning.TURRET_MAX_ACCEL_DEG_PER_SEC2 * dt;
        double previousVelocity = profileVelocityDegPerSec;
        profileVelocityDegPerSec += clamp(
                stoppingVelocity - profileVelocityDegPerSec,
                -maxVelocityChange,
                maxVelocityChange
        );

        profileAccelerationDegPerSec2 =
                (profileVelocityDegPerSec - previousVelocity) / dt;
        profilePositionDeg += profileVelocityDegPerSec * dt;

        // Do not let the internal profile run beyond the configured cable limits.
        profilePositionDeg = clamp(profilePositionDeg,
                -AdvancedTuning.TURRET_SOFT_LIMIT_DEG,
                AdvancedTuning.TURRET_SOFT_LIMIT_DEG);

        double positionFeedback = profilePositionDeg - measuredAngleDeg;
        double velocityFeedback = profileVelocityDegPerSec - measuredVelocityDegPerSec;

        double output =
                AdvancedTuning.TURRET_KP * positionFeedback
                + AdvancedTuning.TURRET_KD * velocityFeedback
                + AdvancedTuning.TURRET_KV * profileVelocityDegPerSec
                + AdvancedTuning.TURRET_KA * profileAccelerationDegPerSec2;

        if (batteryVoltage > 1.0) {
            output *= 12.0 / batteryVoltage;
        }

        output = clamp(output,
                -AdvancedTuning.TURRET_MAX_POWER,
                AdvancedTuning.TURRET_MAX_POWER);

        double maxPowerChange =
                AdvancedTuning.TURRET_POWER_SLEW_PER_SEC * dt;
        output = lastPower + clamp(output - lastPower,
                -maxPowerChange, maxPowerChange);

        lastPower = output;
        return output;
    }

    public boolean isOnTarget(double measuredAngleDeg,
                              double measuredVelocityDegPerSec) {
        return Math.abs(targetDeg - measuredAngleDeg)
                        <= AdvancedTuning.TURRET_POSITION_TOLERANCE_DEG
                && Math.abs(measuredVelocityDegPerSec)
                        <= AdvancedTuning.TURRET_VELOCITY_TOLERANCE_DEG_PER_SEC;
    }

    public double getTargetDeg() { return targetDeg; }
    public double getProfilePositionDeg() { return profilePositionDeg; }
    public double getProfileVelocityDegPerSec() { return profileVelocityDegPerSec; }
    public double getProfileAccelerationDegPerSec2() {
        return profileAccelerationDegPerSec2;
    }
    public double getLastPower() { return lastPower; }
    public double getErrorDeg(double measuredAngleDeg) {
        return targetDeg - measuredAngleDeg;
    }

    private static double nearestEquivalent(double target, double current) {
        double delta = (target - current) % 360.0;
        if (delta >= 180.0) delta -= 360.0;
        if (delta < -180.0) delta += 360.0;
        return current + delta;
    }

    private static double clamp(double value, double min, double max) {
        return Math.max(min, Math.min(max, value));
    }
}
