package org.firstinspires.ftc.teamcode.utils;

import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import org.firstinspires.ftc.teamcode.utils.Flywheel;

@TeleOp
public class kSTuner extends OpMode {
    Flywheel flywheel = new Flywheel();
    public double kS = 0.17;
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
        if (gamepad1.dpadUpWasPressed()) {kS += currentStep; }
        if (gamepad1.dpadLeftWasPressed()) {kS -= currentStep; }
        flywheel.setMotorPower(kS);

        telemetry.addData("Step","%.6f",currentStep);
        telemetry.addData("kS", "%.6f", kS);
        telemetry.addData("RPM", flywheel.getRPM());
        telemetry.addData("Ticks per sec", flywheel.getTicksPerSec());
    }
}
