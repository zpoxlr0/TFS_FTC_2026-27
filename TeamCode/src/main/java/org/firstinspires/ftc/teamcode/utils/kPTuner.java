package org.firstinspires.ftc.teamcode.utils;

import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

@TeleOp
public class kPTuner extends OpMode {
    Flywheel flywheel = new Flywheel();
    public double kV_C = 0.000157;
    public double kV_S = 0.000145;
    public double kS_C = 0.043;
    public double kS_S = 0.110;
    public double kP_C = 0.00001;
    public double kP_S = 0.00001;
    public double goalRPM_C = 2914;
    public double goalRPM_S = 2914;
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

        if (gamepad1.dpadUpWasPressed()) {kP_C += currentStep; }
        if (gamepad1.dpadDownWasPressed()) {kP_C -= currentStep; }
        if (gamepad2.dpadUpWasPressed()) {kP_S += currentStep; }
        if (gamepad2.dpadDownWasPressed()) {kP_S -= currentStep; }

        double feedForward_C = (kV_C * goalRPM_C) + kS_C;
        double error_C = goalRPM_C - flywheel.getCRRPM();
        double feedBack_C = error_C * kP_C;

        double feedForward_S = (kV_S * goalRPM_S) + kS_S;
        double error_S = goalRPM_S - flywheel.getShooterRPM();
        double feedBack_S = error_S * kP_S;

        flywheel.setMotorPower((feedForward_C + feedBack_C), (feedForward_S + feedBack_S));

        telemetry.addData("Step","%.6f",currentStep);
        telemetry.addData("kP_C", "%.6f", kP_C);
        telemetry.addData("kP_S", "%.6f", kP_S);
        telemetry.addData("Error_C", error_C);
        telemetry.addData("Error_S", error_S);
        telemetry.addData("C_RPM", flywheel.getCRRPM());
        telemetry.addData("S_RPM", flywheel.getShooterRPM());
    }
}

