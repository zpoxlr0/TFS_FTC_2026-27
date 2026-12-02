
package org.firstinspires.ftc.teamcode.opmodes.unicorns;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import org.firstinspires.ftc.teamcode.utils.Unicorns_ProgrammingBoard;


///  Auton A - Leave and Park auton

@Autonomous(name = "Unicorns Auton A.1", group = "Unicorns Legacy TeleOp")
public class Unicorns_Auton_A extends OpMode {
    private final Unicorns_ProgrammingBoard board = new Unicorns_ProgrammingBoard();

    @Override
    public void init() {
        board.init(hardwareMap);
    }

    @Override
    public void loop() {
        board.drive(0.2,0,0,1);
    }
}
