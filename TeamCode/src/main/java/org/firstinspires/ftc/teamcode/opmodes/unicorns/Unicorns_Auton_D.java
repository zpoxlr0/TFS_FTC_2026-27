package org.firstinspires.ftc.teamcode.opmodes.unicorns;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.teamcode.utils.Unicorns_ProgrammingBoard;

import java.util.LinkedHashMap;
import java.util.Map;

///  Auton D - solo 2-tip auton; likely to be the main used

@Autonomous(name = "Unicorns Auton D", group = "Unicorns Comp OpMode")
public class Unicorns_Auton_D extends OpMode {
    String state = "START";
    Unicorns_ProgrammingBoard board = new Unicorns_ProgrammingBoard();

    @Override
    public void init() {
        board.init(hardwareMap);
    }


    @Override
    public void loop() {
        // Statemachine
    }
}
