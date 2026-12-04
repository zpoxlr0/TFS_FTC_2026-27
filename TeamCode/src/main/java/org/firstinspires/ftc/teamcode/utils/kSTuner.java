package org.firstinspires.ftc.teamcode.utils;

import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import org.firstinspires.ftc.teamcode.utils.Flywheel;

@TeleOp
public class kSTuner extends OpMode {
    Flywheel flywheel = new Flywheel();
    public double kS_C = 0.043;
    public double kS_S = 0.110;
    double[] increments = {0.000001, 0.00001, 0.0001, 0.001, 0.01};
    int incrementIdx = 3; // Start at 0.001

    @Override
    public void init() {
        flywheel.init(hardwareMap);

    }

    @Override
    public void loop() {
        if (gamepad1.dpadRightWasPressed() && incrementIdx < 4) {
            incrementIdx++;
        } else if (gamepad1.dpadLeftWasPressed() && incrementIdx > 0) {
            incrementIdx--;
        }

        double currentStep = increments[incrementIdx];
        if (gamepad1.dpadUpWasPressed() && gamepad1.a) {kS_C += currentStep; }
        if (gamepad1.dpadDownWasPressed() && gamepad1.a) {kS_C -= currentStep; }
        if (gamepad1.dpadUpWasPressed() && gamepad1.b) {kS_S += currentStep; }
        if (gamepad1.dpadDownWasPressed() && gamepad1.b) {kS_S -= currentStep; }

        flywheel.setMotorPower(kS_C, kS_S);

        telemetry.addData("Step","%.6f",currentStep);
        telemetry.addData("kS_C", "%.6f", kS_C);
        telemetry.addData("kS_S", "%.6f", kS_S);
        telemetry.addData("C_RPM", flywheel.getCRRPM());
        telemetry.addData("S_RPM", flywheel.getShooterRPM());
        telemetry.addData("C_Ticks per sec", flywheel.getCTicksPerSec());
        telemetry.addData("S_Ticks per sec", flywheel.getSTicksPerSec());
    }
}
