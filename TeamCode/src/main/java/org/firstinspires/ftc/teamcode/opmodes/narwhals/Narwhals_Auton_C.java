package org.firstinspires.ftc.teamcode.opmodes.narwhals;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.hardware.CRServo;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.PIDFCoefficients;
import com.qualcomm.robotcore.util.ElapsedTime;

@Autonomous(name = "Narwhals Auton C0", group = "Narwhals")
public class Narwhals_Auton_C extends LinearOpMode {

    private DcMotor frontLeftMotor;
    private DcMotor backLeftMotor;
    private DcMotor frontRightMotor;
    private DcMotor backRightMotor;
    private DcMotorEx outtakeMotor;
    private CRServo transferServo;

    @Override
    public void runOpMode() {
        frontLeftMotor = hardwareMap.get(DcMotor.class, "front_left_motor");
        backLeftMotor = hardwareMap.get(DcMotor.class, "back_left_motor");
        frontRightMotor = hardwareMap.get(DcMotor.class, "front_right_motor");
        backRightMotor = hardwareMap.get(DcMotor.class, "back_right_motor");
        outtakeMotor = hardwareMap.get(DcMotorEx.class, "outtake_motor");
        transferServo = hardwareMap.get(CRServo.class, "transfer_servo");

        frontLeftMotor.setDirection(DcMotor.Direction.REVERSE);
        backLeftMotor.setDirection(DcMotor.Direction.FORWARD);
        frontRightMotor.setDirection(DcMotor.Direction.REVERSE);
        backRightMotor.setDirection(DcMotor.Direction.REVERSE);

        for (DcMotor motor : new DcMotor[]{
                frontLeftMotor, backLeftMotor, frontRightMotor, backRightMotor
        }) {
            motor.setPower(0);
            motor.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
            motor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        }

        outtakeMotor.setPower(0);
        outtakeMotor.setDirection(DcMotor.Direction.REVERSE);
        outtakeMotor.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        outtakeMotor.setPIDFCoefficients(
                DcMotor.RunMode.RUN_USING_ENCODER,
                new PIDFCoefficients(40, 0, 0, 12.5)
        );
        outtakeMotor.setVelocity(0);

        transferServo.setDirection(CRServo.Direction.REVERSE);
        transferServo.setPower(0);

        waitForStart();
        if (isStopRequested()) return;

        ElapsedTime timer = new ElapsedTime();

        try {
            // Spin up for 2 seconds, then feed for 5 seconds.
            while (opModeIsActive() && timer.seconds() < 7.0) {
                outtakeMotor.setVelocity(1800); // Encoder ticks per second.
                transferServo.setPower(timer.seconds() >= 2.0 ? 1.0 : 0.0);
                idle();
            }

            outtakeMotor.setVelocity(0);
            transferServo.setPower(0);

            if (!opModeIsActive()) return;

            // Reverse for half a second.
            setDrivePower(-1.0);
            sleep(500);

        } finally {
            setDrivePower(0);
            outtakeMotor.setVelocity(0);
            transferServo.setPower(0);
        }
    }

    private void setDrivePower(double power) {
        frontLeftMotor.setPower(power);
        backLeftMotor.setPower(power);
        frontRightMotor.setPower(power);
        backRightMotor.setPower(power);
    }
}