package org.firstinspires.ftc.teamcode.utils;

import com.qualcomm.hardware.rev.RevHubOrientationOnRobot;
import com.qualcomm.robotcore.hardware.CRServo;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.IMU;

import org.firstinspires.ftc.robotcore.external.Telemetry;
import org.firstinspires.ftc.teamcode.ShooterTuning;

public class Unicorns_ProgrammingBoard {

    private static final double OUTTAKE_INITIAL_SPEED = 3350;
    private static final double COUNTERSPIN_INITIAL_SPEED = 3350;
    private static final double SHOOTER_SPEED_STEP = 100;
    private static final double MAX_HUB_VELOCITY = 32767.0;

    // Replace null after identifying the direction the broad REV-logo face points.
    public static final RevHubOrientationOnRobot.LogoFacingDirection
            HUB_LOGO_FACING =
            RevHubOrientationOnRobot.LogoFacingDirection.FORWARD;

    // You confirmed that the USB ports face forward.
    public static final RevHubOrientationOnRobot.UsbFacingDirection
            HUB_USB_FACING =
            RevHubOrientationOnRobot.UsbFacingDirection.RIGHT;
    private Stampede stampede;

    // Drivetrain
    private DcMotor leftFrontDrive;
    private DcMotor leftBackDrive;
    private DcMotor rightFrontDrive;
    private DcMotor rightBackDrive;

    // Ball system
    private CRServo leftIntakeServo;
    private CRServo rightIntakeServo;

    private final Flywheel flywheel = new Flywheel();
    private DcMotor intakeMotor;
    private DcMotor transferMotor;

    private boolean intakeOn = false;
    private double outtakeMaxVelocity;
    private double counterspinMaxVelocity;
    private double outtakeTargetVelocity;
    private double counterspinTargetVelocity;

    public void init(HardwareMap hardwareMap) {
        leftFrontDrive =
                hardwareMap.get(DcMotor.class, "left_front_drive");
        leftBackDrive =
                hardwareMap.get(DcMotor.class, "left_back_drive");
        rightFrontDrive =
                hardwareMap.get(DcMotor.class, "right_front_drive");
        rightBackDrive =
                hardwareMap.get(DcMotor.class, "right_back_drive");

        leftIntakeServo =
                hardwareMap.get(CRServo.class, "left_intake_servo");
        rightIntakeServo =
                hardwareMap.get(CRServo.class, "right_intake_servo");

        flywheel.init(hardwareMap);
        flywheel.setMotorPower(0, 0);
        intakeMotor =
                hardwareMap.get(DcMotor.class, "intake_motor");
        transferMotor =
                hardwareMap.get(DcMotor.class, "transfer_motor");

        outtakeMaxVelocity = 6000; // hardcoded intentionally as we are now in RPM and not ticks per second.
        counterspinMaxVelocity = 6000;
        outtakeTargetVelocity = OUTTAKE_INITIAL_SPEED;
        counterspinTargetVelocity = COUNTERSPIN_INITIAL_SPEED;
        applyShooterTuning();

        // Preserved from your original ProgrammingBoard.
        leftFrontDrive.setDirection(DcMotor.Direction.REVERSE);
        leftBackDrive.setDirection(DcMotor.Direction.FORWARD);

        rightFrontDrive.setDirection(DcMotor.Direction.FORWARD);
        rightBackDrive.setDirection(DcMotor.Direction.REVERSE);

        transferMotor.setDirection(DcMotor.Direction.REVERSE);

        stop();

        // RUN_WITHOUT_ENCODER still lets us read encoder positions.
        // It preserves direct power control without adding velocity PID tuning.
        for (DcMotor motor : new DcMotor[]{
                leftFrontDrive,
                leftBackDrive,
                rightFrontDrive,
                rightBackDrive
        }) {
            motor.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
            motor.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
            motor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        }

        intakeMotor.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER); // using this mode now due to custom PID.
        transferMotor.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);

        IMU imu = null;

        if (HUB_LOGO_FACING != null) {
            imu = hardwareMap.get(IMU.class, "imu");

            imu.initialize(new IMU.Parameters(
                    new RevHubOrientationOnRobot(
                            HUB_LOGO_FACING,
                            HUB_USB_FACING
                    )
            ));
        }

        // Stampede reads the motors already owned by ProgrammingBoard.
        stampede = new Stampede(
                leftFrontDrive,
                leftBackDrive,
                rightFrontDrive,
                rightBackDrive,
                imu
        );
    }

    public void drive(double forward, double strafe, double turn, double speedScale) {
        turn = turn * (speedScale == 1 ? 1 : 0.67); // experimental thing that will hopefully make turning precision better

        double scale = Math.max(
                1.0,
                Math.abs(forward) + Math.abs(strafe) + Math.abs(turn)
        );

        leftFrontDrive.setPower(
                (forward + strafe + turn) / scale * speedScale
        );
        leftBackDrive.setPower(
                (forward + strafe - turn) / scale * speedScale
        );
        rightFrontDrive.setPower(
                (forward - strafe - turn) / scale * speedScale
        );
        rightBackDrive.setPower(
                (forward - strafe + turn) / scale * speedScale
        );
    }

    public boolean turnToHeading(double targetHeading) {
        double difference = stampede.angleDifference(getHeading(), targetHeading);

        if (!Double.isFinite(difference)) {
            drive(0, 0, 0, 1.0);
            return false;
        }

        // Within 2 degrees counts as matching.
        if (difference <= 2 && difference >= -2) {
            drive(0, 0, 0, 1.0);
            return true;
        }

        double turnPower = Math.copySign(0.20, difference);
        drive(0, 0, turnPower, 1.0);

        return false;
    }

    public void setIntake(boolean intakeOn, boolean reverse) {
        this.intakeOn = intakeOn;

        leftIntakeServo.setPower(intakeOn ? -1.0 : 0.0);
        rightIntakeServo.setPower(intakeOn ? 1.0 : 0.0);

        if (reverse) {
            intakeMotor.setPower(intakeOn ? -1.0 : 0.0);
        } else {
            intakeMotor.setPower(intakeOn ? 1.0 : 0.0);
        }
    }

    public void setIntake(boolean intakeOn) {
        setIntake(intakeOn, false);
    }

    // Call every loop while enabled so Flywheel can update its feedback.
    public void setOuttake(boolean outtakeOn) {
        if (outtakeOn) {
            flywheel.setMotorRPM(counterspinTargetVelocity, outtakeTargetVelocity);
        } else {
            flywheel.setMotorPower(0, 0);
        }
    }

    public boolean adjustOuttakeVelocity(int steps) {
        double previousVelocity = outtakeTargetVelocity;
        outtakeTargetVelocity = Math.max(0, Math.min(previousVelocity + (steps * SHOOTER_SPEED_STEP), outtakeMaxVelocity));
        return outtakeTargetVelocity != previousVelocity;
    }

    public boolean adjustCounterspinVelocity(int steps) {
        double previousVelocity = counterspinTargetVelocity;
        counterspinTargetVelocity = Math.max(0, Math.min(previousVelocity + (steps * SHOOTER_SPEED_STEP), counterspinMaxVelocity));
        return counterspinTargetVelocity != previousVelocity;
    }

    // FTC dashboard adjustments //
    public void setShooterSpeedRPMs(double flywheel, double counterroller) {
        if (Double.isFinite(flywheel) && flywheel >= 0 && flywheel <= 6000
                && Double.isFinite(counterroller)
                && counterroller >= 0 && counterroller <= 6000) {
            outtakeTargetVelocity = flywheel;
            counterspinTargetVelocity = counterroller;
        } else {
            throw new IllegalArgumentException("Shooter speeds must be between 0 and 6000 RPM");
        }
    }

    public void setShooterRPM(double outtakeRPM, double counterspinRPM) {
        setShooterSpeedRPMs(outtakeRPM, counterspinRPM);
    }

    public double getOuttakeTargetVelocity() {
        return outtakeTargetVelocity;
    }

    public double getOuttakeVelocity() {
        return flywheel.getShooterRPM();
    }

    public double getCounterspinTargetVelocity() {
        return counterspinTargetVelocity;
    }

    public double getCounterspinVelocity() {
        return flywheel.getCRRPM();
    }

    public void applyShooterTuning() {
        double[] gains = {ShooterTuning.outtakeKV, ShooterTuning.outtakeKS,
                ShooterTuning.outtakeKP, ShooterTuning.counterspinKV,
                ShooterTuning.counterspinKS, ShooterTuning.counterspinKP};
        for (double gain : gains) {
            if (!Double.isFinite(gain) || gain < 0) {
                throw new IllegalArgumentException("Shooter gains must be finite and nonnegative");
            }
        }
        flywheel.kV_S = gains[0];
        flywheel.kS_S = gains[1];
        flywheel.kP_S = gains[2];
        flywheel.kV_C = gains[3];
        flywheel.kS_C = gains[4];
        flywheel.kP_C = gains[5];
    }

    public void setTransfer(boolean transferOn, boolean reverse) {
        if (reverse) {
            transferMotor.setPower(transferOn ? -1.0 : 0.0);
        } else {
            transferMotor.setPower(transferOn ? 1.0 : 0.0);
        }
    }

    public void setTransfer(boolean transferOn) {
        setTransfer(transferOn, false);
    }

    public double getLeftPower() {
        return leftFrontDrive.getPower();
    }

    public double getRightPower() {
        return rightFrontDrive.getPower();
    }

    public boolean isIntakeOn() {
        return intakeOn;
    }

    public void updateFieldPosition() {
        stampede.updateFieldPosition();
    }

    public void setFieldPosition(double x, double y, double heading) {
        stampede.setFieldPosition(x, y, heading);
    }

    public double getX() {
        return stampede.getX();
    }

    public double getY() {
        return stampede.getY();
    }

    public double getHeading() {
        return stampede.getHeading();
    }

    public boolean isTrackingReady() {
        return stampede.isTrackingReady();
    }

    public void resetCalibrationReadings() {
        stampede.resetCalibrationReadings();
    }

    public void reportTelemetry(Telemetry telemetry) {
        stampede.reportTelemetry(telemetry);
        reportShooterTelemetry(telemetry);

        telemetry.addData(
                "Wheel powers (LF/LB/RF/RB)",
                "%.2f / %.2f / %.2f / %.2f",
                leftFrontDrive.getPower(),
                leftBackDrive.getPower(),
                rightFrontDrive.getPower(),
                rightBackDrive.getPower()
        );
    }


    ///  Used in Autons to enable transfer and outtake at the same time in a more simple way
    public void shoot(boolean enabled, boolean feed) {
        setOuttake(enabled);
        setTransfer(enabled && feed);
    }

    public double[] getTravelValues(
            double x,
            double y,
            double heading
    ) {
        return stampede.getTravelValues(x, y, heading);
    }

    public double angleDifference(double first, double second) {
        return stampede.angleDifference(first, second);
    }

    public void reportShooterTelemetry(Telemetry telemetry) {
        telemetry.addData("Outtake target (RPM)", "%.1f", outtakeTargetVelocity);
        telemetry.addData("Outtake velocity (RPM)", "%.1f", getOuttakeVelocity());
        telemetry.addData("Counterspin target (RPM)", "%.1f", counterspinTargetVelocity);
        telemetry.addData("Counterspin velocity (RPM)", "%.1f", getCounterspinVelocity());
    }

    public void stop() {
        drive(0.0, 0.0, 0.0, 0.0);
        setIntake(false);
        setOuttake(false);
        setTransfer(false);
    }
}