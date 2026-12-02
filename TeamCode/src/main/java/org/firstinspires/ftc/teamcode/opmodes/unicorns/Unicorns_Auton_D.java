package org.firstinspires.ftc.teamcode.opmodes.unicorns;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.teamcode.utils.Unicorns_ProgrammingBoard;
import org.firstinspires.ftc.teamcode.utils.DriveTo;

import java.util.LinkedHashMap;
import java.util.Map;

///  Auton D - solo 2-tip auton; likely to be the main used

@Autonomous(name = "Unicorns Auton D", group = "Unicorns Comp OpMode")
public class Unicorns_Auton_D extends OpMode {
    String state = "START";
    Unicorns_ProgrammingBoard board = new Unicorns_ProgrammingBoard();
    DriveTo driveTo;

    @Override
    public void init() {
        board.init(hardwareMap);
        driveTo = new DriveTo(board);
    }

    @Override
    public void loop() {
        telemetry.addData("State", state);

        switch (state) {
            case "START":
                state = "SHOOT 1";
                break;
            case "SHOOT 1":
                board.shoot(true, true);
                break;
            case "GOTO_GARDEN":
                break;
            case "INTAKE_1":
                break;
            case "GOTO_OPPOSITE_HIVE_1":
                break;
            case "SHOOT 2":
                break;
            case "GOTO_FLOWER":
                break;
            case "INTAKE_2":
                break;
            case "GOTO_OPPOSITE_HIVE_2":
                break;
            case "SHOOT 3":
                break;
            case "PARK":
                break;
        }

    }
}
