package org.firstinspires.ftc.teamcode.utils;

import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.HardwareMap;

public class Flywheel {
    private DcMotorEx counterroller, shooter;

    private double encoderCPM = 28;

    private double gearRatio = 1;

    public double kV_C = 0.000157;
    public double kV_S = 0.000145;
    public double kS_C = 0.043;
    public double kS_S = 0.110;
    public double kP_C = 0.00001;
    public double kP_S = 0.00001;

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

    public void setMotorRPM(double counterrollerRPM, double shooterRPM) {
        // call this every loop
        double errorC = counterrollerRPM - getCRRPM();
        double ff_c = (kV_C * counterrollerRPM) + kS_C;
        double fb_c = errorC * kP_C;
        double power_c = counterrollerRPM == 0 ? 0 : ff_c + fb_c;

        double errorS = shooterRPM - getShooterRPM();
        double ff_s = (kV_S * shooterRPM) + kS_S;
        double fb_s = errorS * kP_S;
        double power_s = shooterRPM == 0 ? 0 : ff_s + fb_s;

        setMotorPower(power_c, power_s);
    }

    public double getCTicksPerSec() {
        return counterroller.getVelocity();
    }
    public double getSTicksPerSec() {
        return shooter.getVelocity();
    }

    public double getCounterrollerMaxTicksPerSec() {
        return counterroller.getMotorType().getAchieveableMaxTicksPerSecondRounded();
    }

    public double getShooterMaxTicksPerSec() {
        return shooter.getMotorType().getAchieveableMaxTicksPerSecondRounded();
    }

    public double ticksPerSecToRPM(double ticksPerSec) {
        return ticksPerSec / encoderCPM * 60;
    }

    public double getCRRPM() {
        return ticksPerSecToRPM(getCTicksPerSec());
    }

    public double getShooterRPM() {
        // goal getTicksPerSec value: 1360
        return ticksPerSecToRPM(getSTicksPerSec());
    }
}