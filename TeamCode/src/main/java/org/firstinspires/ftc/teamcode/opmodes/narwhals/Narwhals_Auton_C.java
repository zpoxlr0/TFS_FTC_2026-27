package org.firstinspires.ftc.teamcode.opmodes.narwhals;

import com.qualcomm.hardware.rev.RevHubOrientationOnRobot;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.hardware.CRServo;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.IMU;
import com.qualcomm.robotcore.hardware.PIDFCoefficients;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;

@Autonomous(name = "Narwhals Auton C", group = "Narwhals")
public class Narwhals_Auton_C extends OpMode {

    // Robot-center coordinates: {X in inches, Y in inches, heading in degrees}.
    private static final double[] START = {-63.0, 17.0, 0};
    private static final double[] POINT_A = {-50.0, 70.0, 0};
    private static final double[] POINT_B = {47.0, 75.0, 0};

    private static final double SPIN_UP_SECONDS = 2.0;
    private static final double FEED_SECONDS = 2.0;
    private static final double DRIVE_SPEED = 0.35;
    private static final boolean ADD_LEFT_STRAFE = true;
    private static final double STRAFE_POWER = 0.20;
    private static final double STRAFE_SECONDS = 0.250;

    // Narwhals launcher target, in encoder ticks per second.
    private static final double LAUNCHER_TARGET_VELOCITY = 1800;

    // Copied from your uploaded Stampede. Set these for the junior robot.
    private static final double FORWARD_COUNTS_PER_INCH = 28.7421875;
    private static final double RIGHT_COUNTS_PER_INCH = 25.75;
    private static final double CW_COUNTS_PER_DEGREE = 5.716180555555555;

    // Copied hub orientation; set these to the junior robot's actual mounting.
    private static final RevHubOrientationOnRobot.LogoFacingDirection HUB_LOGO_FACING =
            RevHubOrientationOnRobot.LogoFacingDirection.FORWARD;
    private static final RevHubOrientationOnRobot.UsbFacingDirection HUB_USB_FACING =
            RevHubOrientationOnRobot.UsbFacingDirection.RIGHT;

    private static final double CLOSE_ENOUGH_DISTANCE = 0.25;
    private static final double CLOSE_ENOUGH_ANGLE = 1.0;
    private static final double FULL_SPEED_DISTANCE = 12.0;
    private static final double FULL_SPEED_ANGLE = 20.0;
    private static final double DISTANCE_D = 0.01;
    private static final double ANGLE_D = 0.0005;
    private static final double RAMP_SECONDS = 0.5;
    private static final double MIN_MOTOR_SPEED = 0.10;
    private static final double MIN_STRAFE_SPEED = 0.25;
    private static final double STALL_SECONDS = 0.25;

    private enum State {
        SHOOT, GOTO_A, GOTO_B, LEFT_STRAFE, PARKED, FAILED
    }

    private DcMotor frontLeftMotor;
    private DcMotor backLeftMotor;
    private DcMotor frontRightMotor;
    private DcMotor backRightMotor;
    private DcMotor[] driveMotors;
    private DcMotor intakeMotor;
    private DcMotorEx outtakeMotor;
    private CRServo transferServo;
    private CRServo leftIntake;
    private CRServo rightIntake;
    private IMU imu;

    private final ElapsedTime runtime = new ElapsedTime();
    private final ElapsedTime stateTime = new ElapsedTime();
    private final ElapsedTime moveTime = new ElapsedTime();
    private State state = State.SHOOT;
    private String failure = "";

    private double x;
    private double y;
    private double heading;
    private double headingOffset;
    private int lastLF, lastLB, lastRF, lastRB;
    private double[] target;
    private double[] previousErrors;
    private double lastMoveUpdate;
    private double lastProgressTime;
    private double progressX, progressY, progressHeading;

    @Override
    public void init() {
        frontLeftMotor = hardwareMap.get(DcMotor.class, "front_left_motor");
        backLeftMotor = hardwareMap.get(DcMotor.class, "back_left_motor");
        frontRightMotor = hardwareMap.get(DcMotor.class, "front_right_motor");
        backRightMotor = hardwareMap.get(DcMotor.class, "back_right_motor");
        intakeMotor = hardwareMap.get(DcMotor.class, "intake_motor");
        outtakeMotor = hardwareMap.get(DcMotorEx.class, "outtake_motor");
        transferServo = hardwareMap.get(CRServo.class, "transfer_servo");
        leftIntake = hardwareMap.get(CRServo.class, "left_intake");
        rightIntake = hardwareMap.get(CRServo.class, "right_intake");

        // Same motor directions as your Narwhals TeleOp.
        frontLeftMotor.setDirection(DcMotor.Direction.REVERSE);
        backLeftMotor.setDirection(DcMotor.Direction.FORWARD);
        frontRightMotor.setDirection(DcMotor.Direction.REVERSE);
        backRightMotor.setDirection(DcMotor.Direction.REVERSE);

        driveMotors = new DcMotor[]{
                frontLeftMotor, backLeftMotor, frontRightMotor, backRightMotor
        };

        for (DcMotor motor : driveMotors) {
            motor.setPower(0);
            motor.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
            motor.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
            motor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        }

        intakeMotor.setPower(0);
        intakeMotor.setDirection(DcMotor.Direction.REVERSE);
        intakeMotor.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        intakeMotor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);

        outtakeMotor.setPower(0);
        outtakeMotor.setDirection(DcMotor.Direction.REVERSE);
        outtakeMotor.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        outtakeMotor.setPIDFCoefficients(
                DcMotor.RunMode.RUN_USING_ENCODER,
                new PIDFCoefficients(40, 0, 0, 12.5)
        );
        outtakeMotor.setVelocity(0);

        leftIntake.setDirection(CRServo.Direction.FORWARD);
        rightIntake.setDirection(CRServo.Direction.REVERSE);
        transferServo.setDirection(CRServo.Direction.REVERSE);
        stopAll();

        imu = hardwareMap.get(IMU.class, "imu");
        imu.initialize(new IMU.Parameters(
                new RevHubOrientationOnRobot(HUB_LOGO_FACING, HUB_USB_FACING)
        ));

        String error = configurationError();
        telemetry.addData("Setup", error.isEmpty() ? "Ready" : error);
        telemetry.update();
    }

    @Override
    public void start() {
        runtime.reset();

        String error = configurationError();
        if (!error.isEmpty()) {
            fail(error);
            return;
        }

        x = START[0];
        y = START[1];
        heading = normalize(START[2]);

        headingOffset = heading
                - imu.getRobotYawPitchRollAngles().getYaw(AngleUnit.DEGREES);

        lastLF = frontLeftMotor.getCurrentPosition();
        lastLB = backLeftMotor.getCurrentPosition();
        lastRF = frontRightMotor.getCurrentPosition();
        lastRB = backRightMotor.getCurrentPosition();

        state = State.SHOOT;
        stateTime.reset();
    }

    @Override
    public void loop() {
        if (state != State.PARKED && state != State.FAILED) {
            updateFieldPosition();

            if (!Double.isFinite(x)
                    || !Double.isFinite(y)
                    || !Double.isFinite(heading)) {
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
        telemetry.addData(
                "Position",
                "X %.1f | Y %.1f | H %.1f",
                x, y, heading
        );
        telemetry.update();
    }

    private void runState() {
        switch (state) {
            case SHOOT:
                if (stateTime.seconds() < SPIN_UP_SECONDS + FEED_SECONDS) {
                    shoot(true, stateTime.seconds() >= SPIN_UP_SECONDS);
                } else {
                    shoot(false, false);
                    startMove(POINT_A);
                    state = State.GOTO_A;
                }
                break;

            case GOTO_A:
                if (updateMove()) {
                    startMove(POINT_B);
                    state = State.GOTO_B;
                }
                break;

            case GOTO_B:
                if (updateMove()) {
                    stateTime.reset();
                    state = State.LEFT_STRAFE;
                }
                break;

            case LEFT_STRAFE:
                if (ADD_LEFT_STRAFE && stateTime.seconds() < STRAFE_SECONDS) {
                    drive(0, -STRAFE_POWER, 0);
                } else {
                    stopAll();
                    state = State.PARKED;
                }
                break;

            default:
                stopAll();
                break;
        }
    }

    private void shoot(boolean enabled, boolean feed) {
        outtakeMotor.setVelocity(enabled ? LAUNCHER_TARGET_VELOCITY : 0);
        transferServo.setPower(enabled && feed ? 1.0 : 0.0);
    }

    private void drive(double forward, double strafe, double turn) {
        double scale = Math.max(
                1.0,
                Math.abs(forward) + Math.abs(strafe) + Math.abs(turn)
        );

        frontLeftMotor.setPower((forward + strafe + turn) / scale);
        backLeftMotor.setPower((forward + strafe - turn) / scale);
        frontRightMotor.setPower((forward - strafe - turn) / scale);
        backRightMotor.setPower((forward - strafe + turn) / scale);
    }

    private void updateFieldPosition() {
        int lf = frontLeftMotor.getCurrentPosition();
        int lb = backLeftMotor.getCurrentPosition();
        int rf = frontRightMotor.getCurrentPosition();
        int rb = backRightMotor.getCurrentPosition();

        double dLF = (double) lf - lastLF;
        double dLB = (double) lb - lastLB;
        double dRF = (double) rf - lastRF;
        double dRB = (double) rb - lastRB;

        lastLF = lf;
        lastLB = lb;
        lastRF = rf;
        lastRB = rb;

        // Same encoder combinations as your restored Stampede.
        double forward =
                (dLF + dLB + dRF + dRB) / 4.0 / FORWARD_COUNTS_PER_INCH;

        double right =
                (dLF + dLB - dRF - dRB) / 4.0 / RIGHT_COUNTS_PER_INCH;

        double clockwise =
                (dLF - dLB - dRF + dRB) / 4.0 / CW_COUNTS_PER_DEGREE;

        double averageHeading = Math.toRadians(heading - clockwise / 2.0);

        x += forward * Math.cos(averageHeading)
                + right * Math.sin(averageHeading);

        y += forward * Math.sin(averageHeading)
                - right * Math.cos(averageHeading);

        heading = normalize(
                imu.getRobotYawPitchRollAngles().getYaw(AngleUnit.DEGREES)
                        + headingOffset
        );
    }

    private void startMove(double[] point) {
        target = point.clone();
        previousErrors = null;
        lastMoveUpdate = 0;
        lastProgressTime = 0;
        progressX = x;
        progressY = y;
        progressHeading = heading;
        moveTime.reset();
    }

    // Returns true only after reaching the current target and stopping.
    private boolean updateMove() {
        double radians = Math.toRadians(heading);
        double dx = target[0] - x;
        double dy = target[1] - y;

        double forwardError =
                dx * Math.cos(radians) + dy * Math.sin(radians);

        double rightError =
                dx * Math.sin(radians) - dy * Math.cos(radians);

        double turnError = normalize(heading - target[2]);

        if (Math.abs(forwardError) < CLOSE_ENOUGH_DISTANCE
                && Math.abs(rightError) < CLOSE_ENOUGH_DISTANCE
                && Math.abs(turnError) < CLOSE_ENOUGH_ANGLE) {
            drive(0, 0, 0);
            return true;
        }

        double now = moveTime.seconds();

        if (Math.hypot(x - progressX, y - progressY) > 0.02
                || Math.abs(normalize(heading - progressHeading)) > 0.04) {
            progressX = x;
            progressY = y;
            progressHeading = heading;
            lastProgressTime = now;

        } else if (now - lastProgressTime > STALL_SECONDS) {
            fail("DriveTo failed: STALLED");
            return false;
        }

        double forward = forwardError / FULL_SPEED_DISTANCE;
        double right = rightError / FULL_SPEED_DISTANCE;
        double turn = turnError / FULL_SPEED_ANGLE;
        double dt = now - lastMoveUpdate;

        if (previousErrors != null && dt > 0.000001) {
            forward += (forwardError - previousErrors[0]) / dt * DISTANCE_D;
            right += (rightError - previousErrors[1]) / dt * DISTANCE_D;
            turn += normalize(turnError - previousErrors[2]) / dt * ANGLE_D;
        }

        previousErrors = new double[]{
                forwardError, rightError, turnError
        };
        lastMoveUpdate = now;

        double largest = Math.max(
                Math.abs(forward),
                Math.max(Math.abs(right), Math.abs(turn))
        );

        if (largest <= 0.000000001) {
            drive(0, 0, 0);
            return false;
        }

        double minimum =
                Math.abs(right) == largest ? MIN_STRAFE_SPEED : MIN_MOTOR_SPEED;

        double allowed = Math.min(DRIVE_SPEED, now / RAMP_SECONDS);
        double command = Math.min(allowed, Math.max(minimum, largest));
        double factor = command / largest;

        drive(forward * factor, right * factor, turn * factor);
        return false;
    }

    private String configurationError() {
        for (double[] point : new double[][]{START, POINT_A, POINT_B}) {
            for (double value : point) {
                if (!Double.isFinite(value)) {
                    return "Fill START, POINT_A, and POINT_B";
                }
            }
        }

        if (!Double.isFinite(FORWARD_COUNTS_PER_INCH)
                || FORWARD_COUNTS_PER_INCH <= 0
                || !Double.isFinite(RIGHT_COUNTS_PER_INCH)
                || RIGHT_COUNTS_PER_INCH == 0
                || !Double.isFinite(CW_COUNTS_PER_DEGREE)
                || CW_COUNTS_PER_DEGREE <= 0) {
            return "Set encoder calibration values";
        }

        if (imu == null) return "IMU unavailable";
        return "";
    }

    private static double normalize(double angle) {
        return ((angle + 180.0) % 360.0 + 360.0) % 360.0 - 180.0;
    }

    private void fail(String reason) {
        failure = reason;
        stopAll();
        state = State.FAILED;
    }

    private void stopAll() {
        if (driveMotors != null) {
            for (DcMotor motor : driveMotors) motor.setPower(0);
        }

        if (outtakeMotor != null) outtakeMotor.setVelocity(0);
        if (intakeMotor != null) intakeMotor.setPower(0);
        if (transferServo != null) transferServo.setPower(0);
        if (leftIntake != null) leftIntake.setPower(0);
        if (rightIntake != null) rightIntake.setPower(0);
    }

    @Override
    public void stop() {
        stopAll();
    }
}