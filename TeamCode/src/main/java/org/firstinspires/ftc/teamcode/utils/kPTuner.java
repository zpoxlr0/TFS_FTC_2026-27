package org.firstinspires.ftc.teamcode.utils;

import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

@TeleOp
public class kPTuner extends OpMode {
    Flywheel flywheel = new Flywheel();
    public double kV_C = 0.000327;
    public double kV_S = 0.000153;
    public double kS_C = 0.043;
    public double kS_S = 0.110;
    public double kP = 0.00;
    public double goalRPM_C = 2914;
    public double goalRPM_S = 2900;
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
            goalRPM_C = 2914;
            goalRPM_S = 2914;
        }
        else if (gamepad1.b) { // Might not use
            goalRPM_C = 800;
            goalRPM_S = 800;
        }

        double currentStep = increments[incrementIdx];

        if (gamepad1.dpadUpWasPressed()) {kP += currentStep; }
        if (gamepad1.dpadDownWasPressed()) {kP -= currentStep; }

        double feedForward_C = (kV_C + goalRPM_C) + kS_C;
        double error_C = goalRPM_C - flywheel.getCRRPM();
        double feedBack_C = error_C * kP;

        double feedForward_S = (kV_S + goalRPM_S) + kS_S;
        double error_S = goalRPM_S - flywheel.getShooterRPM();
        double feedBack_S = error_S * kP;

        flywheel.setMotorPower((feedForward_C + feedBack_C), (feedForward_S + feedBack_S));

        telemetry.addData("Step","%.6f",currentStep);
        telemetry.addData("kV_C", "%.6f", kV_C);
        telemetry.addData("kV_S", "%.6f", kV_S);
        telemetry.addData("C_RPM", flywheel.getCRRPM());
        telemetry.addData("S_RPM", flywheel.getShooterRPM());
        telemetry.addData("C_Ticks per sec", flywheel.getCTicksPerSec());
        telemetry.addData("S_Ticks per sec", flywheel.getSTicksPerSec());
    }
}

