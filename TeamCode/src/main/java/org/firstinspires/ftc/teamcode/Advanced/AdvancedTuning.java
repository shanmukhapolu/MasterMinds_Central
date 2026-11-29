package org.firstinspires.ftc.teamcode.Advanced;

/**
 * Tuning values for the Advanced C270 TeleOp.
 *
 * The drivetrain and Pinpoint are deliberately not configured here. They are
 * created by pedro.Constants.createFollower(), which is the team's canonical
 * hardware configuration.
 *
 * Measure the camera and turret geometry before expecting field-coordinate
 * target tracking to be accurate. Zero offsets are placeholders, not measured
 * robot dimensions.
 */
public final class AdvancedTuning {
    private AdvancedTuning() { }

    // Hardware configuration names.
    public static final String WEBCAM = "Webcam 1";
    public static final String INTAKE = "intake";
    public static final String BOOSTER = "booster";
    public static final String FLYWHEEL = "flywheel";
    public static final String TURRET = "turret";
    public static final String FLOWER = "flower";
    public static final String MAGNET_LEFT = "magnet_left";
    public static final String MAGNET_RIGHT = "magnet_right";

    // The team confirmed that BOTH hall sensors read 1/HIGH at the turret center.
    public static final boolean HALL_ACTIVE_HIGH = true;

    // Camera.
    public static final int CAMERA_WIDTH = 640;
    public static final int CAMERA_HEIGHT = 480;
    public static final int APRILTAG_DECIMATION = 2;
    public static final double CAMERA_EXPOSURE_MS = 8.0;
    public static final int CAMERA_GAIN = 80;
    public static final boolean SET_MANUAL_EXPOSURE = true;

    // The current LimelightV1TeleOp uses CAMERA_ON_TURRET = true.
    // Keep this true only if the C270 is physically attached to the turret.
    public static final boolean CAMERA_ON_TURRET = true;

    // Camera orientation relative to the turret (or chassis, if CAMERA_ON_TURRET=false).
    // Positive yaw is counter-clockwise. Positive pitch means the lens points upward.
    public static final double CAMERA_YAW_OFFSET_DEG = 0.0;
    public static final double CAMERA_PITCH_DEG = 0.0;

    // Camera lens position relative to the turret pivot, inches, in turret-local coordinates.
    public static final double CAMERA_FORWARD_FROM_PIVOT_IN = 0.0;
    public static final double CAMERA_LEFT_FROM_PIVOT_IN = 0.0;
    public static final double CAMERA_HEIGHT_IN = 0.0;

    // Turret rotation-axis location relative to the Pedro tracking point, inches.
    public static final double TURRET_PIVOT_FORWARD_IN = 0.0;
    public static final double TURRET_PIVOT_LEFT_IN = 0.0;

    // If the camera is chassis-mounted, these are its fixed offsets from the tracking point.
    public static final double CHASSIS_CAMERA_FORWARD_IN = 0.0;
    public static final double CHASSIS_CAMERA_LEFT_IN = 0.0;

    // Mechanism configuration.
    public static final double FLYWHEEL_TICKS_PER_REV = 28.0;
    public static final double FLYWHEEL_TARGET_RPM = 2800.0;
    public static final double FLYWHEEL_P = 150.0;
    public static final double FLYWHEEL_I = 0.0;
    public static final double FLYWHEEL_D = 0.0;
    public static final double FLYWHEEL_F = 12.7;
    public static final double FLYWHEEL_READY_TOLERANCE_RPM = 75.0;
    public static final double FLYWHEEL_READY_TIME_SEC = 0.15;

    // The PIDF tuner uses a 1500 RPM booster target. Its motor ticks/rev are
    // read from the configured motor type at runtime.
    public static final double BOOSTER_TARGET_RPM = 1500.0;

    // Turret motor: 384.5 motor encoder counts/rev and 2.75:1 reduction.
    public static final double TURRET_MOTOR_TICKS_PER_REV = 384.5;
    public static final double TURRET_GEAR_RATIO = 2.75;
    public static final double TURRET_TICKS_PER_OUTPUT_REV =
            TURRET_MOTOR_TICKS_PER_REV * TURRET_GEAR_RATIO;
    public static final double TURRET_ENCODER_SIGN = 1.0;

    // Turret controller starting values, based on the team's latest advanced
    // Limelight controller. These are initial values and still require testing.
    public static final double TURRET_KP = 0.015;
    public static final double TURRET_KD = 0.00045;
    public static final double TURRET_KV = 1.0 / 800.0;
    public static final double TURRET_KA = 0.0;
    public static final double TURRET_MAX_VELOCITY_DEG_PER_SEC = 450.0;
    public static final double TURRET_MAX_ACCEL_DEG_PER_SEC2 = 1800.0;
    public static final double TURRET_MAX_POWER = 0.60;
    public static final double TURRET_POWER_SLEW_PER_SEC = 4.0;
    public static final double TURRET_SOFT_LIMIT_DEG = 165.0;
    public static final double TURRET_POSITION_TOLERANCE_DEG = 1.25;
    public static final double TURRET_VELOCITY_TOLERANCE_DEG_PER_SEC = 6.0;

    // Hall-sensor assisted homing.
    public static final double HOME_JOG_POWER = 0.12;
    public static final double HOME_MAX_SPEED_DEG_PER_SEC = 8.0;
    public static final double MANUAL_TURRET_POWER = 0.18;

    // Target tracking.
    public static final double MAX_VISION_AGE_SEC = 0.30;
    public static final double SCORABLE_ROLL_LIMIT_DEG = 90.0;
    public static final double MIN_CLUSTER_PERCENT = 25.0;
    public static final double TARGET_FILTER_ALPHA_MIN = 0.18;
    public static final double TARGET_FILTER_ALPHA_MAX = 0.48;

    // Drive.
    public static final double DRIVE_NORMAL_SCALE = 1.0;
    public static final double DRIVE_SLOW_SCALE = 0.45;
}
