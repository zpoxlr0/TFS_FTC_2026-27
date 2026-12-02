package org.firstinspires.ftc.teamcode.opmodes.unicorns;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.teamcode.utils.DriveTo;
import org.firstinspires.ftc.teamcode.utils.SavedPose;
import org.firstinspires.ftc.teamcode.utils.Unicorns_ProgrammingBoard;

// Auton D - solo two-tip route from your PDF.
@Autonomous(name = "Unicorns Auton D", group = "Unicorns Comp OpMode")
public class Unicorns_Auton_D extends OpMode {

    // COORDINATES
    // Replace every NaN with the ROBOT CENTER position in field inches.
    private static final Point START =
            new Point(Double.NaN, Double.NaN);

    private static final Point A =
            new Point(Double.NaN, Double.NaN); // Garden entry

    private static final Point B =
            new Point(Double.NaN, Double.NaN); // Waypoint / parking

    private static final Point C =
            new Point(Double.NaN, Double.NaN); // Shooting position

    private static final Point D =
            new Point(Double.NaN, Double.NaN); // Flower contact

    private static final double START_HEADING = 0;

    // Your clarification: left quarter-turn, then left strafe toward the wall.
    private static final double GARDEN_HEADING = 90;

    // INITIAL TUNING VALUES
    // These timings must be tested on the robot.
    private static final double TRAVEL_SPEED = 0.40;
    private static final double NUDGE_SPEED = 0.22;
    private static final double COLLECT_SPEED = 0.25;

    private static final double CLEARANCE_SECONDS = 0.25;
    private static final double LEFT_STRAFE_SECONDS = 0.30;
    private static final double GARDEN_COLLECT_SECONDS = 1.0;
    private static final double FLOWER_COLLECT_SECONDS = 1.5;
    private static final double FLOWER_REVERSE_SECONDS = 0.25;

    private static final double SPIN_UP_SECONDS = 2.0;
    private static final double FEED_SECONDS = 2.0;

    // Stop before the autonomous period ends.
    private static final double AUTO_STOP_SECONDS = 29.0;

    // Java 8 replacement for a simple coordinate record.
    private static final class Point {
        final double x;
        final double y;

        Point(double x, double y) {
            this.x = x;
            this.y = y;
        }

        boolean isSet() {
            return Double.isFinite(x) && Double.isFinite(y);
        }
    }

    private enum State {
        START,
        SHOOT_1,

        GARDEN_CLEARANCE,
        TURN_TO_GARDEN,
        GARDEN_WALL_STRAFE,
        GOTO_GARDEN,
        INTAKE_1,

        GOTO_B,
        GOTO_C,
        TURN_FOR_SHOT_2,
        SHOOT_2,

        FLOWER_CLEARANCE,
        TURN_TO_FLOWER,
        FLOWER_LEFT_STRAFE,
        GOTO_FLOWER,
        INTAKE_2,

        FLOWER_REVERSE,
        FLOWER_RETURN_STRAFE,
        TURN_TO_RETURN,
        RETURN_TO_C,
        SHOOT_3,

        PARK,
        DONE,
        FAILED
    }

    // Up to here it's fine, it goes points-constants-states and they're all OK

    private final Unicorns_ProgrammingBoard board =
            new Unicorns_ProgrammingBoard();

    private final ElapsedTime runtime = new ElapsedTime();
    private final ElapsedTime stateTime = new ElapsedTime();

    private DriveTo driveTo;
    private State state = State.START;
    private String failure = "";
    private boolean poseInitialized = false;

    // All the methods and variables are here, this is all OK

    @Override
    public void init() {
        state = State.START;
        failure = "";
        poseInitialized = false;

        board.init(hardwareMap);
        driveTo = new DriveTo(board);

        // Remove an old autonomous pose before beginning a new run.
        SavedPose.clear();

        // Use the shooter PIDF values defined in your programming board.
        board.loadShooterPidForTuning();
        board.applyShooterPidTuning();

        showConfiguration();
    }

    @Override
    public void init_loop() {
        showConfiguration();
    }

    // OK this is fine

    private String configurationError() {
        Point[] points = {START, A, B, C, D};
        String[] names = {"START", "A", "B", "C", "D"};

        for (int i = 0; i < points.length; i++) {
            if (!points[i].isSet()) {
                return "Set coordinates for " + names[i];
            }
        }

        if (!Double.isFinite(START_HEADING)) {
            return "Set START_HEADING";
        }

        if (!board.isTrackingReady()) {
            return "Stampede tracking is not ready";
        }

        return "";
    }

    //OK this is fine

    private void showConfiguration() {
        String error = configurationError();

        telemetry.addData(
                "Auton D",
                error.isEmpty() ? "Ready" : error
        );

        telemetry.addLine(
                "Points are robot-center positions in inches."
        );

        telemetry.addLine(
                "Clearance/collection/shooting durations require testing."
        );

        telemetry.update();
    }

    // Ok this is fine

    @Override
    public void start() {
        runtime.reset();

        String error = configurationError();

        if (!error.isEmpty()) {
            fail(error);
            return;
        }

        // Establish the actual starting field pose once.
        board.setFieldPosition(
                START.x,
                START.y,
                START_HEADING
        );

        poseInitialized = true;
        enter(State.START);
    }

    @Override
    public void loop() {
        if (state != State.DONE && state != State.FAILED) {

            // Update localization BEFORE DriveTo reads the position.
            board.updateFieldPosition();

            if (!board.isTrackingReady()
                    || !Double.isFinite(board.getX())
                    || !Double.isFinite(board.getY())
                    || !Double.isFinite(board.getHeading())) {

                fail("Invalid localization");

            } else if (runtime.seconds() >= AUTO_STOP_SECONDS) {

                fail("Autonomous time budget reached");

            } else {
                runState();
            }
        }

        telemetry.addData("State", state);
        telemetry.addData("Run time (s)", runtime.seconds());
        telemetry.addData("State time (s)", stateTime.seconds());
        telemetry.addData("DriveTo", driveTo.getStatus());
        telemetry.addData("Failure", failure);

        if (poseInitialized) {
            telemetry.addData(
                    "Position",
                    "X %.1f | Y %.1f | H %.1f",
                    board.getX(),
                    board.getY(),
                    board.getHeading()
            );
        }

        board.reportShooterTelemetry(telemetry);
        telemetry.update();
    }

    private void runState() {
        switch (state) {
            case START:
                enter(State.SHOOT_1);
                break;

            // PDF STEP 1: spin up, then feed the preloads.
            case SHOOT_1:
                shootThen(State.GARDEN_CLEARANCE);
                break;

            // PDF STEP 2:
            // Clear the wall, pivot 90, strafe left, enter garden A.
            case GARDEN_CLEARANCE:
                timedDrive(
                        NUDGE_SPEED, 0,
                        CLEARANCE_SECONDS, false,
                        State.TURN_TO_GARDEN
                );
                break;

            case TURN_TO_GARDEN:
                finishMove(State.GARDEN_WALL_STRAFE, false);
                break;

            case GARDEN_WALL_STRAFE:
                timedDrive(
                        0, -NUDGE_SPEED,
                        LEFT_STRAFE_SECONDS, false,
                        State.GOTO_GARDEN
                );
                break;

            case GOTO_GARDEN:
                finishMove(State.INTAKE_1, false);
                break;

            // PDF STEP 3: intake ON and plow through the garden.
            case INTAKE_1:
                timedDrive(
                        COLLECT_SPEED, 0,
                        GARDEN_COLLECT_SECONDS, true,
                        State.GOTO_B
                );
                break;

            // PDF STEP 4: B -> C, then pivot to 180 at C.
            case GOTO_B:
                finishMove(State.GOTO_C, false);
                break;

            case GOTO_C:
                finishMove(State.TURN_FOR_SHOT_2, false);
                break;

            case TURN_FOR_SHOT_2:
                finishMove(State.SHOOT_2, false);
                break;

            // PDF STEP 5: second shooting sequence.
            case SHOOT_2:
                shootThen(State.FLOWER_CLEARANCE);
                break;

            // PDF STEP 6:
            // Forward clearance, pivot 0, strafe left, approach D.
            case FLOWER_CLEARANCE:
                timedDrive(
                        NUDGE_SPEED, 0,
                        CLEARANCE_SECONDS, false,
                        State.TURN_TO_FLOWER
                );
                break;

            case TURN_TO_FLOWER:
                finishMove(State.FLOWER_LEFT_STRAFE, false);
                break;

            case FLOWER_LEFT_STRAFE:
                timedDrive(
                        0, -NUDGE_SPEED,
                        LEFT_STRAFE_SECONDS, false,
                        State.GOTO_FLOWER
                );
                break;

            case GOTO_FLOWER:
                // Run the intake/gecko servos during the contact approach.
                finishMove(State.INTAKE_2, true);
                break;

            // PDF STEP 7:
            // Hold at D while the intake collects from the flower.
            case INTAKE_2:
                timedDrive(
                        0, 0,
                        FLOWER_COLLECT_SECONDS, true,
                        State.FLOWER_REVERSE
                );
                break;

            // PDF STEP 8:
            // Reverse, strafe left, pivot 180, return backwards to C.
            case FLOWER_REVERSE:
                timedDrive(
                        -NUDGE_SPEED, 0,
                        FLOWER_REVERSE_SECONDS, false,
                        State.FLOWER_RETURN_STRAFE
                );
                break;

            case FLOWER_RETURN_STRAFE:
                timedDrive(
                        0, -NUDGE_SPEED,
                        LEFT_STRAFE_SECONDS, false,
                        State.TURN_TO_RETURN
                );
                break;

            case TURN_TO_RETURN:
                finishMove(State.RETURN_TO_C, false);
                break;

            case RETURN_TO_C:
                finishMove(State.SHOOT_3, false);
                break;

            case SHOOT_3:
                shootThen(State.PARK);
                break;

            // PDF STEP 9: B is now the parking destination.
            case PARK:
                finishMove(State.DONE, false);
                break;

            default:
                board.stop();
                break;
        }
    }

    /**
     * Set up each movement ONCE when entering its state.
     * Targets are not reset on every loop.
     */
    private void enter(State next) {
        driveTo.cancel();
        board.stop();

        state = next;
        stateTime.reset();

        switch (next) {
            case TURN_TO_GARDEN:
                pivotTo(GARDEN_HEADING);
                break;

            case GOTO_GARDEN:
                moveTo(A, GARDEN_HEADING);
                break;

            case GOTO_B:
                moveTo(B, board.getHeading());
                break;

            case GOTO_C:
                moveTo(C, board.getHeading());
                break;

            case TURN_FOR_SHOT_2:
                pivotTo(180);
                break;

            case TURN_TO_FLOWER:
                pivotTo(0);
                break;

            case GOTO_FLOWER:
                moveTo(D, 0);
                break;

            case TURN_TO_RETURN:
                pivotTo(180);
                break;

            case RETURN_TO_C:
                // C must be behind the robot for the requested reverse approach.
                if (board.getTravelValues(C.x, C.y, 180)[0]
                        > DriveTo.CLOSE_ENOUGH_DISTANCE) {

                    fail("C is ahead, not behind: check return coordinates");
                } else {
                    moveTo(C, 180);
                }
                break;

            case PARK:
                moveTo(B, board.getHeading());
                break;

            default:
                break;
        }
    }

    private void moveTo(Point point, double heading) {
        driveTo.setTargetPosition(
                point.x,
                point.y,
                heading,
                TRAVEL_SPEED,
                true
        );
    }

    private void pivotTo(double heading) {
        driveTo.setTargetPosition(
                board.getX(),
                board.getY(),
                heading,
                TRAVEL_SPEED,
                true
        );
    }

    private void finishMove(State next, boolean intake) {
        board.setIntake(intake);
        driveTo.updateDrive();

        if (driveTo.hasReachedTarget()) {
            enter(next);

        } else if (!driveTo.isBusy()) {
            fail("Movement failed: " + driveTo.getStatus());
        }
    }

    private void timedDrive(
            double forward,
            double strafe,
            double seconds,
            boolean intake,
            State next
    ) {
        if (stateTime.seconds() >= seconds) {
            enter(next);
            return;
        }

        board.setIntake(intake);
        board.drive(forward, strafe, 0, 1.0);
    }

    private void shootThen(State next) {
        double elapsed = stateTime.seconds();

        if (elapsed >= SPIN_UP_SECONDS + FEED_SECONDS) {
            enter(next);
        } else {
            board.shoot(
                    true,
                    elapsed >= SPIN_UP_SECONDS
            );
        }
    }

    private void fail(String reason) {
        failure = reason;
        enter(State.FAILED);
    }

    @Override
    public void stop() {
        if (driveTo != null) {
            driveTo.cancel();
        }

        board.stop();

        // Hand the final known pose to your TeleOp.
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