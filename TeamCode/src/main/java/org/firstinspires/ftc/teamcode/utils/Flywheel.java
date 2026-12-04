package org.firstinspires.ftc.teamcode.utils;

import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.HardwareMap;

public class Flywheel {
    private DcMotorEx counterroller, shooter;

    private double encoderCPM = 28;

    private double gearRatio = 1;

    private double kV, kS, kP;

    public void init(HardwareMap hwMap) {
        counterroller = hwMap.get(DcMotorEx.class, "counterspin_motor");
        shooter = hwMap.get(DcMotorEx.class, "outtake_motor");
        counterroller.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        shooter.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        shooter.setDirection(DcMotor.Direction.REVERSE);
    }

    public void setMotorPower(double counterrollerPower, double shooterPower) {
        counterroller.setPower(counterrollerPower);
        shooter.setPower(shooterPower);
    }

    public double getCTicksPerSec() {
        return counterroller.getVelocity();
    }
    public double getSTicksPerSec() {
        return shooter.getVelocity();
    }

    public double getCRRPM() {
        return getCTicksPerSec() / encoderCPM * 60;
    }

    public double getShooterRPM() {
        // goal getTicksPerSec value: 1360
        return getSTicksPerSec() / encoderCPM * 60;
    }
}