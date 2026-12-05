package org.firstinspires.ftc.teamcode;

import com.acmerobotics.dashboard.config.Config;

// Unicorns TeleOp applies Dashboard changes when the corresponding flag is set.
@Config
public class ShooterTuning {
    // kV and kP use RPM; kS is motor power.
    public static double outtakeKV = 0.000145;
    public static double outtakeKS = 0.110;
    public static double outtakeKP = 0.00001;
    public static double counterspinKV = 0.000157;
    public static double counterspinKS = 0.043;
    public static double counterspinKP = 0.00001;

    // RPM of the configured motors' target velocities.
    public static double flywheelSpeed = 2914;
    public static double counterrollerSpeed = 2914;

    // Set true in Dashboard to apply the displayed values once.
    public static boolean apply = false;
    public static boolean applySpeed = false;
}
