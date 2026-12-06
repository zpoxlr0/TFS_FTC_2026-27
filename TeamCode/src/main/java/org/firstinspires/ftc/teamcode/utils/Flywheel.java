package org.firstinspires.ftc.teamcode.utils;

import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.VoltageSensor;

public class Flywheel {
    private static final double REFERENCE_VOLTAGE = 11.8;
    private static final double ENCODER_TICKS_PER_REVOLUTION = 28.0;

    private DcMotorEx counterroller;
    private DcMotorEx shooter;
    private VoltageSensor batterySensor;

    public double kV_C = 0.000157;
    public double kV_S = 0.000145;
    public double kS_C = 0.043;
    public double kS_S = 0.110;
    public double kP_C = 0.000011;
    public double kP_S = 0.000009;

    public void init(HardwareMap hwMap) {
        counterroller = hwMap.get(DcMotorEx.class, "counterspin_motor");
        shooter = hwMap.get(DcMotorEx.class, "outtake_motor");

        counterroller.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        shooter.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        shooter.setDirection(DcMotor.Direction.REVERSE);

        batterySensor = null;
        for (VoltageSensor sensor : hwMap.voltageSensor) {
            batterySensor = sensor;
            break;
        }
    }

    public void setMotorPower(double counterrollerPower, double shooterPower) {
        counterroller.setPower(counterrollerPower);
        shooter.setPower(shooterPower);
    }

    // Call this every loop while the shooter is enabled.
    public void setMotorRPM(double counterrollerRPM, double shooterRPM) {
        double counterrollerError = counterrollerRPM - getCRRPM();
        double counterrollerPower = counterrollerRPM == 0.0
                ? 0.0
                : kV_C * counterrollerRPM + kS_C + kP_C * counterrollerError;

        double shooterError = shooterRPM - getShooterRPM();
        double shooterPower = shooterRPM == 0.0
                ? 0.0
                : kV_S * shooterRPM + kS_S + kP_S * shooterError;

//        double voltageScale = getVoltageScale();
//        setMotorPower(
//                clampPower(counterrollerPower * voltageScale),
//                clampPower(shooterPower * voltageScale)
//        );
        setMotorPower(counterrollerPower, shooterPower);
    }

    private double getVoltageScale() {
        if (batterySensor == null) {
            return 1.0;
        }

        double voltage = batterySensor.getVoltage();
        if (!Double.isFinite(voltage) || voltage <= 0.0) {
            return 1.0;
        }

        return REFERENCE_VOLTAGE / voltage;
    }

    private double clampPower(double power) {
        return Math.max(0.0, Math.min(1.0, power));
    }

    public double getCTicksPerSec() {
        return counterroller.getVelocity();
    }

    public double getSTicksPerSec() {
        return shooter.getVelocity();
    }

    public double getCounterrollerMaxTicksPerSec() {
        return counterroller.getMotorType()
                .getAchieveableMaxTicksPerSecondRounded();
    }

    public double getShooterMaxTicksPerSec() {
        return shooter.getMotorType()
                .getAchieveableMaxTicksPerSecondRounded();
    }

    public double ticksPerSecToRPM(double ticksPerSec) {
        return ticksPerSec * 60.0 / ENCODER_TICKS_PER_REVOLUTION;
    }

    public double getCRRPM() {
        return ticksPerSecToRPM(getCTicksPerSec());
    }

    public double getShooterRPM() {
        return ticksPerSecToRPM(getSTicksPerSec());
    }
}
