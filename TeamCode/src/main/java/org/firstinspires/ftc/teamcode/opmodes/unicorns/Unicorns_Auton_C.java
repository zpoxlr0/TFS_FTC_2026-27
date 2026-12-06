package org.firstinspires.ftc.teamcode.opmodes.unicorns;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.teamcode.utils.DriveTo;
import org.firstinspires.ftc.teamcode.utils.SavedPose;
import org.firstinspires.ftc.teamcode.utils.Unicorns_ProgrammingBoard;

@Autonomous(name = "Unicorns Auton C", group = "Unicorns Comp OpMode")
public class Unicorns_Auton_C extends OpMode {

    // Robot-center coordinates: {X, Y, heading}.
    private static final double[] START =
            {-63.0, 17.0, 0};

    // Waypoint to the left of the hive; set X and Y on the test field.
    private static final double[] POINT_A =
            {Double.NaN, Double.NaN, 0};

    private static final double[] POINT_B =
            {47.0, 63.0, 0};

    // Starting values to tune.
    private static final double SPIN_UP_SECONDS = 4.0;
    private static final double FEED_SECONDS = 2.0;
    private static final double DRIVE_SPEED = 0.35;

    // Enable only if robot-left points toward the intended wall at B.
    private static final boolean ADD_LEFT_STRAFE = false;
    private static final double STRAFE_POWER = 0.20;
    private static final double STRAFE_SECONDS = 0.20;

    private enum State {
        SHOOT,
        GOTO_A,
        GOTO_B,
        LEFT_STRAFE,
        PARKED,
        FAILED
    }

    private final Unicorns_ProgrammingBoard board = new Unicorns_ProgrammingBoard();

    private final ElapsedTime runtime = new ElapsedTime();
    private final ElapsedTime stateTime = new ElapsedTime();

    private DriveTo driveTo;
    private State state = State.SHOOT;
    private String failure = "";
    private boolean poseInitialized = false;

    @Override
    public void init() {
        board.init(hardwareMap);
        driveTo = new DriveTo(board);
        SavedPose.clear();

        telemetry.addData(
                "Setup",
                pointsAreSet() ? "Coordinates set" : "Fill START, POINT_A, and POINT_B"
        );
        telemetry.update();
    }

    @Override
    public void start() {
        runtime.reset();
        stateTime.reset();

        if (!pointsAreSet() || !board.isTrackingReady()) {
            fail("Coordinates missing or tracking unavailable");
            return;
        }

        board.setFieldPosition(START[0], START[1], START[2]);
        poseInitialized = true;
        state = State.SHOOT;
    }

    @Override
    public void loop() {
        if (state != State.PARKED && state != State.FAILED) {
            board.updateFieldPosition();

            if (!board.isTrackingReady()
                    || !Double.isFinite(board.getX())
                    || !Double.isFinite(board.getY())
                    || !Double.isFinite(board.getHeading())) {

                fail("Tracking unavailable");

            } else if (runtime.seconds() >= 29.0) {
                fail("Autonomous time limit");

            } else {
                runState();
            }
        }

        telemetry.addData("State", state);
        telemetry.addData("Failure", failure);
        telemetry.addData("Run time", runtime.seconds());
        telemetry.update();
    }

    private void runState() {
        switch (state) {
            case SHOOT:
                if (stateTime.seconds()
                        < SPIN_UP_SECONDS + FEED_SECONDS) {

                    // Spin up first, then feed while keeping wheels spinning.
                    board.shoot(
                            true,
                            stateTime.seconds() >= SPIN_UP_SECONDS
                    );

                } else {
                    board.shoot(false, false);

                    // Set this target ONCE.
                    driveTo.setTargetPosition(
                            POINT_A,
                            DRIVE_SPEED,
                            true
                    );

                    state = State.GOTO_A;
                }
                break;

            case GOTO_A:
                driveTo.updateDrive();

                if (driveTo.hasReachedTarget()) {
                    driveTo.setTargetPosition(
                            POINT_B,
                            DRIVE_SPEED,
                            true
                    );
                    state = State.GOTO_B;

                } else if (!driveTo.isBusy()) {
                    fail("DriveTo failed: " + driveTo.getStatus());
                }
                break;

            case GOTO_B:
                driveTo.updateDrive();

                if (driveTo.hasReachedTarget()) {
                    driveTo.cancel();
                    stateTime.reset();
                    state = State.LEFT_STRAFE;

                } else if (!driveTo.isBusy()) {
                    fail("DriveTo failed: " + driveTo.getStatus());
                }
                break;

            case LEFT_STRAFE:
                if (ADD_LEFT_STRAFE
                        && stateTime.seconds() < STRAFE_SECONDS) {

                    board.drive(0, -STRAFE_POWER, 0, 1.0);

                } else {
                    board.stop();
                    state = State.PARKED;
                }
                break;

            default:
                board.stop();
                break;
        }
    }

    private boolean pointsAreSet() {
        for (double value : START) {
            if (!Double.isFinite(value)) return false;
        }

        for (double value : POINT_A) {
            if (!Double.isFinite(value)) return false;
        }

        for (double value : POINT_B) {
            if (!Double.isFinite(value)) return false;
        }

        return true;
    }

    private void fail(String reason) {
        failure = reason;
        driveTo.cancel();
        board.stop();
        state = State.FAILED;
    }

    @Override
    public void stop() {
        if (driveTo != null) {
            driveTo.cancel();
        }

        board.stop();

        if (poseInitialized
                && board.isTrackingReady()
                && Double.isFinite(board.getX())
                && Double.isFinite(board.getY())
                && Double.isFinite(board.getHeading())) {

            SavedPose.save(
                    board.getX(),
                    board.getY(),
                    board.getHeading()
            );
        }
    }
}