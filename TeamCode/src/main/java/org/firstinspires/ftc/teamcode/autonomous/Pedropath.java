package org.firstinspires.ftc.teamcode.autonomous;

import com.pedropathing.api.Paths;
import com.pedropathing.api.PoseFactory;
import com.pedropathing.follower.Follower;
import com.pedropathing.math.Pose;
import com.pedropathing.paths.Path;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.PIDFCoefficients;
import com.qualcomm.robotcore.util.ElapsedTime;
import com.qualcomm.robotcore.hardware.Servo;
import static com.pedropathing.api.Paths.line;
import static com.pedropathing.api.Paths.curve;



/*import com.qualcomm.hardware.limelightvision.LLResult;
import com.qualcomm.hardware.limelightvision.LLResultTypes;
import com.qualcomm.hardware.limelightvision.Limelight3A;*/

import org.firstinspires.ftc.teamcode.pedro.Constants;

@Autonomous(name = " Blue Pedropath", group = "Pedro Pathing")
public class Pedropath extends OpMode {

    // =====================================================
    // FOLLOWER AND AUTONOMOUS VARIABLES
    // =====================================================

    private Follower follower;
    private AutoPaths paths;
    private DcMotorEx intake;
    private DcMotorEx flywheel;
    private DcMotorEx booster;
    private DcMotor turret;
    //  private Limelight3A limelight;

    //===================================================================================
    private Servo flower;
    private static final double FLOWER_DOWN = 0.2;
    private static final double FLOWER_UP = 0.5;
    //===================================================================================
    private final ElapsedTime shootTimer = new ElapsedTime();
    private boolean shootTimerStarted = false;
    //===================================================================================
    private static final double FLYWHEEL_TICKS_PER_REV = 28.0;
    private static final double FLYWHEEL_TARGET_RPM = 2850.0;
    private static final double FLYWHEEL_TARGET_TPS =
            FLYWHEEL_TARGET_RPM * FLYWHEEL_TICKS_PER_REV / 60.0;
    //==============================
    private static final double FLYWHEEL_P = 170.0;
    private static final double FLYWHEEL_I = 0.0;
    private static final double FLYWHEEL_D = 0.0;
    private static final double FLYWHEEL_F = 12.7;
    //===================================================================================
    private static final double TURRET_POWER = 1.0;
    private static final double MOTOR_TICKS_PER_REV = 384.5;
    private static final double TURRET_GEAR_RATIO = 2.75;
    private static final double TURRET_TICKS_PER_REV =
            MOTOR_TICKS_PER_REV * TURRET_GEAR_RATIO;
    private static final double TURRET_ANGLE_SIGN = 1.0;
    private boolean turretWasMoving = false;
    //===================================================================================
    /*private static final int APRILTAG_PIPELINE = 0;

    private static final int[] CLUSTER_IDS = {30, 31, 32, 33, 34, 35, 36, 37};

    private static final double LIMELIGHT_KP = 0.02;
    private static final double LIMELIGHT_MIN_POWER = 0.12;
    private static final double LIMELIGHT_MAX_POWER = 0.4;

    private static final double AIM_TOLERANCE_DEG = 1.0;*/
    //===================================================================================
    private double intakeVelocity = -0.8;
    private int ballsShot = 0;
    //===================================================================================
    private PathState pathState = PathState.SHOOT_SEQUENCE_ONE;
    private boolean pathStarted = false;
    //===================================================================================
    private boolean limelightLostAfterFirstShoot = true;
    private boolean limelightLostAfterSecondShoot = false;

    //===================================================================================
    private boolean route2Used = false;

    // =====================================================
    // POSE FACTORY
    // =====================================================

    private final PoseFactory p = PoseFactory.radians();


    private final Pose startPose = p.of(106.6546, 132.4818, 270);
    private final Pose turnPoseFour = p.of(126.3677, 24.3643, 270);
    private final Pose point1Control1 = p.of(129.8125, 116.2249, 0);
    //  private final Pose startPose =
    //    p.of(36.83, 7.84, 1.57);

    private final Pose turnPosStart =
            p.of(25.38, 46.50, 1.57);

    private final Pose pickUpBallsFlower =
            p.of(10.65, 46.50, 3.14); //check these coordinates

    private final Pose moveToShootPoseTwo =
            p.of(26.97,106.33,1.57); //ADD CONTROL POINT HERE

    private final Pose shootPoseTwo =
            p.of(54.00, 136.06, 4.7);

    private final Pose turnPoseTwo =
            p.of(40.50, 106.95, 1.57);

    private final Pose moveToFlowerTwo =
            p.of(40.50, 119.48,1.57);

    private final Pose pickUpBallsFlowerTwo =
            p.of(40.50, 129, 1.57);

    private final Pose startForParking =
            p.of(8.00, 105.91, 1.57);

    // private final Pose turnPoseFour =
    // p.of(8.00, 120.00, 1.57); //only for first match
    //private final Pose turnPoseFour =
    // p.of(7.00, 115.91, 1.57);

    // =====================================================
    // STATE MACHINE
    // =====================================================

    public enum PathState {

        SHOOT_SEQUENCE_ONE,
        SHOOT_SEQUENCE_TWO,
        SHOOT_SEQUENCE_THREE,
        SHOOT_SEQUENCE_FOUR,

        // Route 1
        DRIVE_STARTPOS_TURNPOSSTART,
        DRIVE_TURNPOSSTART_PICKUPBALLSFLOWER,
        DRIVE_PICKUPBALLSFLOWER_TURNPOSSTART,
        DRIVE_TURNPOSSTART_STARTPOS,
        DRIVE_STARTPOS_TURNPOSSTART_AGAIN,
        DRIVE_TURNPOSSTART_MOVETOSHOOTPOSETWO,
        DRIVE_MOVETOSHOOTPOSETWO_TURNPOSETWO,
        DRIVE_TURNPOSETWO_PICKUPBALLSFLOWERTWO,
        DRIVE_PICKUPBALLSFLOWERTWO_TURNPOSETWO,
        DRIVE_TURNPOSETWO_SHOOTPOSETWO,

        DRIVE_TURNPOSETWO_TURNPOSEFOUR,

        DRIVE_SHOOTPOSETWO_TURNPOSEFOUR,
        DRIVE_TURNPOSEFOUR_LOADINGZONEPOSE,
        DRIVE_LOADINGZONEPOSE_PICKUPBALLSLOADING,
        DRIVE_PICKUPBALLSLOADING_TURNPOSEFIVE,
        DRIVE_TURNPOSEFIVE_STARTPOS,

        // Route 2
        DRIVE_STARTPOS_TURNPOSELOADING,
        DRIVE_TURNPOSELOADING_STARTSHOOTPOSE,
        DRIVE_STARTSHOOTPOSE_TURNPOSELOADING,
        DRIVE_TURNPOSELOADING_STARTPOS,
        DRIVE_MOVETOSHOOTPOSETWO_TURNPOSEFOUR,

        DRIVE_STARTFORPARKING_TURNPOSEFOUR,

        // Route 3
        // DRIVE_STARTPOS_TURNPOSSTART_AGAIN,
        //  DRIVE_TURNPOSSTART_STARTPOS,

        FINISHED,
    }

    // =====================================================
    // PATH CONSTRUCTION
    // =====================================================

    private Path makePath(Pose start, Pose end) {
        return line(start, end)
                .linear(start.heading(), end.heading());
    }


    private Path makeCurve(Pose start, Pose control, Pose end) {
        return curve(start, control, end)
                .linear(start.heading(), end.heading());
    }

    // =====================================================
    // AUTONOMOUS PATHS
    // =====================================================

    private class AutoPaths {

        // Route 1
        final Path driveStartPosTurnPosStart;
        final Path driveTurnPosStartPickUpBallsFlower;
        final Path drivePickUpBallsFlowerTurnPosStart;
        final Path driveTurnPosStartStartPos;

        //driveStartPosTurnPosStart
        final Path driveTurnPosStartMoveToShootPoseTwo;
        final Path driveMoveToShootPoseTwoTurnPoseTwo;
        final Path driveTurnPoseTwoPickUpBallsFlowerTwo;
        final Path drivePickUpBallsFlowerTwoTurnPoseTwo;
        final Path driveTurnPoseTwoShootPoseTwo;
        final Path driveShootPoseTwoTurnPoseFour;
        final Path driveTurnPoseTwoTurnPoseFour;
        final Path driveMoveToShootPoseTwoTurnPoseFour;
        final Path driveStartForParkingTurnPoseFour;
        final Path driveStartPoseTurnPoseFour;
        /*final Path driveTurnPosFourLoadingZonePose;
        final Path driveLoadingZonePosePickUpBallsLoading;
        final Path drivePickUpBallsLoadingTurnPosFive;
        final Path driveTurnPoseFiveStartPos;*/

        // Route 2

        // Route 3
        //  final Path driveTurnPosStartStartPos;

        AutoPaths() {

            // =============================================
            // ROUTE 1
            // =============================================

            driveStartPosTurnPosStart =
                    makePath(startPose, turnPosStart);

            driveTurnPosStartPickUpBallsFlower =
                    makePath(turnPosStart, pickUpBallsFlower);

            drivePickUpBallsFlowerTurnPosStart =
                    makePath(pickUpBallsFlower, turnPosStart);

            driveTurnPosStartStartPos =
                    makePath(turnPosStart, startPose);

            driveTurnPosStartMoveToShootPoseTwo =
                    makePath(turnPosStart, moveToShootPoseTwo);

            driveMoveToShootPoseTwoTurnPoseTwo =
                    makePath(moveToShootPoseTwo, turnPoseTwo);

            driveTurnPoseTwoPickUpBallsFlowerTwo =
                    makePath(turnPoseTwo, pickUpBallsFlowerTwo);

            drivePickUpBallsFlowerTwoTurnPoseTwo =
                    makePath(pickUpBallsFlowerTwo, turnPoseTwo);

            driveTurnPoseTwoShootPoseTwo =
                    makePath(turnPoseTwo, shootPoseTwo);

            driveShootPoseTwoTurnPoseFour =
                    makePath(shootPoseTwo, turnPoseFour);

            driveTurnPoseTwoTurnPoseFour =
                    makePath(turnPoseTwo, turnPoseFour);

            driveMoveToShootPoseTwoTurnPoseFour =
                    makePath(moveToFlowerTwo, turnPoseFour);

            driveStartForParkingTurnPoseFour =
                    makePath(startForParking, turnPoseFour);

            driveStartPoseTurnPoseFour =
                    makeCurve(startPose, point1Control1, turnPoseFour);

            /*driveTurnPosFourLoadingZonePose =
                    makePath(turnPoseFour, loadingZonePose);

            driveLoadingZonePosePickUpBallsLoading =
                    makePath(loadingZonePose, pickUpBallsLoading);

            drivePickUpBallsLoadingTurnPosFive =
                    makePath(pickUpBallsLoading, turnPoseFive);

            driveTurnPoseFiveStartPos =
                    makePath(turnPoseFive, startPose);*/

            // =============================================
            // ROUTE 2
            // =============================================
            // =============================================
            // ROUTE 3
            // =============================================
        }
    }

    // =====================================================
    // INITIALIZATION
    // =====================================================

    @Override
    public void init() {

        follower = Constants.createFollower(hardwareMap);

        flower = hardwareMap.get(Servo.class, "flower");
        flower.setPosition(FLOWER_UP);

        intake = hardwareMap.get(DcMotorEx.class, "intake");
        booster = hardwareMap.get(DcMotorEx.class, "booster");
        flywheel = hardwareMap.get(DcMotorEx.class, "flywheel");
        turret = hardwareMap.get(DcMotor.class, "turret");

        flywheel.setMode(DcMotorEx.RunMode.RUN_USING_ENCODER);
        PIDFCoefficients flywheelPIDF = new PIDFCoefficients(
                FLYWHEEL_P,
                FLYWHEEL_I,
                FLYWHEEL_D,
                FLYWHEEL_F);

        flywheel.setPIDFCoefficients(
                DcMotorEx.RunMode.RUN_USING_ENCODER,
                flywheelPIDF);

        turret.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
        turret.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        turret.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);

        /*limelight = hardwareMap.get(Limelight3A.class, "limelight");
        limelight.pipelineSwitch(APRILTAG_PIPELINE);
        limelight.setPollRateHz(100);
        limelight.start();*/

        paths = new AutoPaths();

        follower.setPose(startPose);

        setPathState(PathState.SHOOT_SEQUENCE_ONE);

        telemetry.addLine("Pedro Pathing Ready");
        telemetry.addLine("Autonomous: Main Path");
        telemetry.addData("Start X", "%.2f", startPose.x());
        telemetry.addData("Start Y", "%.2f", startPose.y());
        telemetry.addData("Start Heading", "%.1f degrees", Math.toDegrees(startPose.heading()));
        telemetry.addLine("Press PLAY to run");
        telemetry.update();
    }

    // =====================================================
    // START
    // =====================================================

    @Override
    public void start() {

        Pose p = follower.pose();
        telemetry.addData("START X", p.x());
        telemetry.addData("START Y", p.y());

        flower.setPosition(FLOWER_UP);
        intake.setPower(-1.0);

        setPathState(PathState.SHOOT_SEQUENCE_ONE);
    }

    // =====================================================
    // MAIN LOOP
    // =====================================================

    @Override
    public void loop() {

        flywheel.setVelocity(FLYWHEEL_TARGET_TPS);

        if (follower == null || paths == null) {
            return;}
        follower.update();
        statePathUpdate();
        Pose currentPose = follower.pose();


        telemetry.addData("X", "%.2f", currentPose.x());
        telemetry.addData("Y", "%.2f", currentPose.y());
        telemetry.addData("Heading", "%.1f degrees", Math.toDegrees(currentPose.heading()));
        telemetry.addData("Current State", pathState);
        telemetry.addData("Turret Power", TURRET_POWER);
        telemetry.addData("Flywheel Actual", flywheel.getVelocity());
        telemetry.addData("Flywheel Target", FLYWHEEL_TARGET_TPS);
        telemetry.addData("Flywheel Error", FLYWHEEL_TARGET_TPS - flywheel.getVelocity());
        telemetry.addData("Following", follower.following());
        telemetry.addData("Busy", follower.isBusy());
        telemetry.addData("Path Started", pathStarted);
        telemetry.addData("Route 2 Used", route2Used);
        telemetry.addData("Status", follower.isBusy() ? "FOLLOWING PATH" : "PATH COMPLETE");
        telemetry.update();
    }

    // =====================================================
    // SET PATH STATE
    // =====================================================

    public void setPathState(PathState newState) {

        pathState = newState;
        pathStarted = false;

        if (newState == PathState.SHOOT_SEQUENCE_ONE ||
                newState == PathState.SHOOT_SEQUENCE_TWO ||
                newState == PathState.SHOOT_SEQUENCE_THREE ||
                newState == PathState.SHOOT_SEQUENCE_FOUR) {

        }
    }

    // =====================================================
    // FOLLOW PATH
    // =====================================================

    private boolean followPath(Path path) {

        if (!pathStarted) {

            follower.follow(path);

            pathStarted = true;

            return false;
        }

        return !follower.isBusy();
    }

    // =====================================================
    // RUN INTAKE FOR THREE SECONDS
    // =====================================================

    private boolean runIntakeForThreeSeconds() {

        if (!shootTimerStarted) {
            shootTimer.reset();
            shootTimerStarted = true;
        }

        intake.setPower(-1.0);

        if (shootTimer.seconds() >= 3.0) {
            shootTimerStarted = false;
            return true;
        }

        return false;
    }

    // =====================================================
    // RUN BOOSTER FOR THREE SECONDS
    // =====================================================

    private boolean runBoosterForThreeSeconds() {

        if (!shootTimerStarted) {
            shootTimer.reset();
            shootTimerStarted = true;
        }

        booster.setPower(1.0);
        intake.setPower(-1.0);

        if (shootTimer.seconds() >= 4.0) {
            booster.setPower(0);
            intake.setPower(-1.0);
            shootTimerStarted = false;
            return true;
        }

        return false;
    }

    private boolean runIntakeBackwards() {

        if (!shootTimerStarted) {
            shootTimer.reset();
            shootTimerStarted = true;
        }

        intake.setPower(1.0);

        if (shootTimer.seconds() >= 0.2) {
            intake.setPower(-1.0);
            shootTimerStarted = false;
            return true;
        }

        return false;
    }

    // =====================================================
    // LIMELIGHT STATUS
    // =====================================================

    public void setLimelightLostAfterFirstShoot(boolean lost) {
        limelightLostAfterFirstShoot = lost;
    }

    public void setLimelightLostAfterSecondShoot(boolean lost) {
        limelightLostAfterSecondShoot = lost;
    }

    // =====================================================
    // LIMELIGHT FUNCTIONS
    // =====================================================

    /*private boolean isClusterTag(int id) {
        for (int tag : CLUSTER_IDS) {
            if (tag == id) {
                return true;
            }
        }
        return false;
    }*/

    // =====================================================
    // LIMELIGHT AIMING FUNCTION
    // =====================================================

    /*private boolean aimTurretAtTags() {

        LLResult result = limelight.getLatestResult();

        if (result == null || !result.isValid()) {
            turret.setPower(0);
            return false;
        }

        List<LLResultTypes.FiducialResult> tags =
                result.getFiducialResults();

        if (tags == null || tags.isEmpty()) {
            turret.setPower(0);
            return false;
        }

        LLResultTypes.FiducialResult targetTag = null;

        for (LLResultTypes.FiducialResult tag : tags) {

            if (isClusterTag(tag.getFiducialId())) {
                targetTag = tag;
                break;
            }
        }

        if (targetTag == null) {
            turret.setPower(0);
            return false;
        }

        double tx = targetTag.getTargetXDegrees();

        if (Math.abs(tx) < AIM_TOLERANCE_DEG) {
            turret.setPower(0);
            return true;
        }

        double power = LIMELIGHT_KP * tx;

        if (Math.abs(power) < LIMELIGHT_MIN_POWER) {
            power = Math.signum(power) * LIMELIGHT_MIN_POWER;
        }

        power = Math.max(-LIMELIGHT_MAX_POWER,
                Math.min(LIMELIGHT_MAX_POWER, power));

        turret.setPower(-power);

        telemetry.addData("Tag ID", targetTag.getFiducialId());
        telemetry.addData("tx", tx);
        telemetry.addData("Turret Power", power);

        return false;
    }*/

    // =====================================================
    // AUTONOMOUS STATE MACHINE
    // =====================================================

    public void statePathUpdate() {

        switch (pathState) {

            case SHOOT_SEQUENCE_ONE:

                if (!shootTimerStarted) {
                    shootTimer.reset();
                    shootTimerStarted = true;
                }

                if (shootTimer.seconds() >= 1.0) {
                    booster.setPower(1.0);
                }

                if (shootTimer.seconds() >= 4.0) {

                    shootTimerStarted = false;

                    if (limelightLostAfterFirstShoot) {

                        route2Used = false;

                        setPathState(
                                PathState.DRIVE_STARTPOS_TURNPOSSTART
                        );

                    } else {

                        route2Used = true;

                        setPathState(
                                PathState.DRIVE_STARTPOS_TURNPOSELOADING
                        );
                    }
                }

                break;

            // =============================================
            // ROUTE 1
            // =============================================

            case DRIVE_STARTPOS_TURNPOSSTART:
                flower.setPosition(FLOWER_UP);
                intake.setPower(-1.0);

                if (followPath(paths.driveStartPoseTurnPoseFour)) {

                    setPathState(
                            PathState.FINISHED
                    );
                }

                break;

            case DRIVE_TURNPOSSTART_PICKUPBALLSFLOWER:
                booster.setPower(0);
                intake.setPower(-1.0);
                flower.setPosition(FLOWER_DOWN);

                if (followPath(paths.driveTurnPosStartPickUpBallsFlower)) {

                    if (runIntakeForThreeSeconds()) {

                        setPathState(
                                PathState.DRIVE_PICKUPBALLSFLOWER_TURNPOSSTART

                        );}
                }

                break;

            case DRIVE_PICKUPBALLSFLOWER_TURNPOSSTART:
                flower.setPosition(FLOWER_DOWN);
                intake.setPower(-1.0);
                if (followPath(paths.drivePickUpBallsFlowerTurnPosStart)) {

                    setPathState(
                            PathState.DRIVE_TURNPOSSTART_STARTPOS
                    );
                }

                break;

            case DRIVE_TURNPOSSTART_STARTPOS:
                flower.setPosition(FLOWER_UP);
                intake.setPower(-1.0);

                if (followPath(paths.driveTurnPosStartStartPos)) {

                    setPathState(PathState.SHOOT_SEQUENCE_TWO);
                }

                break;

            case SHOOT_SEQUENCE_TWO:
                flower.setPosition(FLOWER_UP);
                intake.setPower(-1.0);

                if (runBoosterForThreeSeconds()) {

                    if (route2Used && limelightLostAfterSecondShoot) {

                        setPathState(
                                PathState.DRIVE_STARTPOS_TURNPOSSTART_AGAIN
                        );

                    } else if (route2Used) {

                        setPathState(
                                PathState.DRIVE_STARTPOS_TURNPOSSTART
                        );

                    } else {

                        setPathState(
                                PathState.DRIVE_STARTPOS_TURNPOSSTART_AGAIN
                        );
                    }
                }

                break;

            case DRIVE_STARTPOS_TURNPOSSTART_AGAIN:
                flower.setPosition(FLOWER_UP);
                intake.setPower(-1.0);

                if (followPath(paths.driveStartPosTurnPosStart)) {

                    setPathState(PathState.DRIVE_TURNPOSSTART_MOVETOSHOOTPOSETWO);
                }

                break;

            case DRIVE_TURNPOSSTART_MOVETOSHOOTPOSETWO:
                flower.setPosition(FLOWER_UP);

                if(runIntakeBackwards()){
                    if (followPath(paths.driveTurnPosStartMoveToShootPoseTwo)) {

                        setPathState(
                                PathState.DRIVE_MOVETOSHOOTPOSETWO_TURNPOSEFOUR
                        );
                    }
                }

                break;

            case DRIVE_MOVETOSHOOTPOSETWO_TURNPOSETWO:
                flower.setPosition(FLOWER_UP);
                intake.setPower(-1.0);

                if (followPath(paths.driveMoveToShootPoseTwoTurnPoseTwo)) {

                    setPathState(PathState.DRIVE_TURNPOSETWO_PICKUPBALLSFLOWERTWO);
                }

                break;

            case DRIVE_TURNPOSETWO_PICKUPBALLSFLOWERTWO:
                flower.setPosition(FLOWER_DOWN);
                intake.setPower(-1.0);

                if (followPath(paths.driveTurnPoseTwoPickUpBallsFlowerTwo)) {

                    setPathState(PathState.DRIVE_PICKUPBALLSFLOWERTWO_TURNPOSETWO);
                }

                break;

            case DRIVE_PICKUPBALLSFLOWERTWO_TURNPOSETWO:
                flower.setPosition(FLOWER_DOWN);
                intake.setPower(-1.0);

                if(runIntakeForThreeSeconds()) {
                    if (followPath(paths.drivePickUpBallsFlowerTwoTurnPoseTwo)) {
                        setPathState(
                                PathState.DRIVE_TURNPOSETWO_TURNPOSEFOUR
                        );
                    }
                }

                break;
            case DRIVE_MOVETOSHOOTPOSETWO_TURNPOSEFOUR:
                flower.setPosition(FLOWER_UP);
                intake.setPower(-1.0);

                if (followPath(paths.driveMoveToShootPoseTwoTurnPoseFour)) {

                    setPathState(PathState.FINISHED);
                }

                break;

            case DRIVE_TURNPOSETWO_TURNPOSEFOUR:
                flower.setPosition(FLOWER_UP);
                intake.setPower(-1.0);

                if (followPath(paths.driveTurnPoseTwoTurnPoseFour)) {

                    setPathState(PathState.FINISHED);
                }

                break;

          /*  case SHOOT_SEQUENCE_THREE:
                flower.setPosition(FLOWER_UP);
                intake.setPower(-1.0);

                if (runBoosterForThreeSeconds()) {

                    setPathState(
                            PathState.DRIVE_SHOOTPOSETWO_TURNPOSEFOUR
                    );
                }

                break;

            case DRIVE_SHOOTPOSETWO_TURNPOSEFOUR:
                flower.setPosition(FLOWER_UP);
                intake.setPower(-1.0);

                if (followPath(paths.driveShootPoseTwoTurnPoseFour)) {

                    setPathState(
                            PathState.DRIVE_TURNPOSEFOUR_LOADINGZONEPOSE
                    );
                }

                break;*/

        /*    case DRIVE_TURNPOSEFOUR_LOADINGZONEPOSE:

                if (followPath(paths.driveTurnPosFourLoadingZonePose)) {

                    setPathState(
                            PathState.DRIVE_LOADINGZONEPOSE_PICKUPBALLSLOADING
                    );
                }

                break;

            case DRIVE_LOADINGZONEPOSE_PICKUPBALLSLOADING:

                if (followPath(paths.driveLoadingZonePosePickUpBallsLoading)) {

                    setPathState(
                            PathState.DRIVE_PICKUPBALLSLOADING_TURNPOSEFIVE
                    );
                }

                break;

            case DRIVE_PICKUPBALLSLOADING_TURNPOSEFIVE:

                if (followPath(paths.drivePickUpBallsLoadingTurnPosFive)) {

                    setPathState(
                            PathState.DRIVE_TURNPOSEFIVE_STARTPOS
                    );
                }

                break;

            case DRIVE_TURNPOSEFIVE_STARTPOS:

                if (followPath(paths.driveTurnPoseFiveStartPos)) {

                    setPathState(PathState.SHOOT_SEQUENCE_FOUR);
                }

                break;

            case SHOOT_SEQUENCE_FOUR:

                // TEMPORARY TEST:
                // Replace this with your actual shooting logic.
                setShootFinished(true);

                if (shootFinished) {
                    setPathState(PathState.FINISHED);
                }

                break;

            // =============================================
            // ROUTE 2
            // =============================================

            case DRIVE_STARTPOS_TURNPOSELOADING:

                if (followPath(paths.driveStartPosTurnPosLoading)) {

                    setPathState(
                            PathState.DRIVE_TURNPOSELOADING_STARTSHOOTPOSE
                    );
                }

                break;

            case DRIVE_TURNPOSELOADING_STARTSHOOTPOSE:

                if (followPath(paths.driveTurnPosLoadingStartShootPose)) {

                    setPathState(
                            PathState.DRIVE_STARTSHOOTPOSE_TURNPOSELOADING
                    );
                }

                break;

            case DRIVE_STARTSHOOTPOSE_TURNPOSELOADING:

                if (followPath(paths.driveStartShootPoseTurnPosLoading)) {

                    setPathState(
                            PathState.DRIVE_TURNPOSELOADING_STARTPOS
                    );
                }

                break;

            case DRIVE_TURNPOSELOADING_STARTPOS:

                if (followPath(paths.driveTurnPosLoadingStartPos)) {

                    setPathState(PathState.SHOOT_SEQUENCE_TWO);
                }

                break;

            // =============================================
            // ROUTE 3
            // =============================================

            case DRIVE_STARTPOS_TURNPOSSTART_AGAIN:

                if (followPath(paths.driveStartPosTurnPosStart)) {

                    setPathState(
                            PathState.DRIVE_TURNPOSSTART_STARTPOS
                    );
                }

                break;

            case DRIVE_TURNPOSSTART_STARTPOS:

                if (followPath(paths.driveTurnPosStartStartPos)) {

                    setPathState(PathState.SHOOT_SEQUENCE_THREE);
                }

                break;*/

            // =============================================
            // FINISHED
            // =============================================

            case FINISHED:

                follower.stop();

                break;
        }
    }
}