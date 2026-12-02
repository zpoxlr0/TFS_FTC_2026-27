
package org.firstinspires.ftc.teamcode.opmodes.unicorns;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.hardware.DcMotor;

import org.firstinspires.ftc.ftccommon.external.OnCreate;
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
        board.drive(0.1,0,0,1);
    }

}
