package org.firstinspires.ftc.teamcode.utils;

import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

@TeleOp
public class kPTuner extends OpMode {
    Flywheel flywheel = new Flywheel();
    public double kV = 0.01;
    public double kS = 0.17;
    public double kP = 0.00;
    public double goalRPM = 1500;
    double[] increments = {0.000001, 0.00001, 0.0001, 0.001, 0.01};
    int incrementIdx = 4; // Start at 0.001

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

        if (gamepad1.a) {
            goalRPM = 1500;
        }
        else if (gamepad1.b) { // Might not use
            goalRPM = 800;
        }

        double currentStep = increments[incrementIdx];

        if (gamepad1.dpadUpWasPressed()) {kP += currentStep; }
        if (gamepad1.dpadLeftWasPressed()) {kP -= currentStep; }

        double feedForward = (kV + goalRPM) + kS;
        double error = goalRPM - flywheel.getRPM();
        double feedBack = error * kP;

        flywheel.setMotorPower(feedForward + feedBack);

        telemetry.addData("Step","%.6f",currentStep);
        telemetry.addData("kV", "%.6f", kV);
        telemetry.addData("RPM", flywheel.getRPM());
        telemetry.addData("Ticks per sec", flywheel.getTicksPerSec());
    }
}

