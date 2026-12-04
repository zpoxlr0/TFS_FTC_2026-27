package org.firstinspires.ftc.teamcode.utils;

import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.HardwareMap;

public class Flywheel {
    private DcMotorEx m1, m2;

    private double encoderCPM = 28;

    private double gearRatio = 1;

    private double kV, kS, kP;

    public void init(HardwareMap hwMap) {
        m1 = hwMap.get(DcMotorEx.class, "outtake_motor");
        m2 = hwMap.get(DcMotorEx.class, "counterspin_motor");
        m1.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        m2.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        m2.setDirection(DcMotor.Direction.REVERSE);
    }

    public void setMotorPower(double power) {
        m1.setPower(power);
        m2.setPower(power);
    }

    public double getTicksPerSec() {
        return m1.getVelocity();
    }

    public double getRPM() {
        // goal getTicksPerSec value: 1360
        return getTicksPerSec() / encoderCPM * 60;
    }
}