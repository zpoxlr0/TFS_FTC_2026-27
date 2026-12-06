package org.firstinspires.ftc.teamcode.opmodes.unicorns;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.teamcode.utils.Unicorns_ProgrammingBoard;

@Autonomous(name = "Unicorns Auton C0", group = "Unicorns Comp OpMode")
public class Unicorns_Auton_C0 extends LinearOpMode {

    private final Unicorns_ProgrammingBoard board = new Unicorns_ProgrammingBoard();

    @Override
    public void runOpMode() {
        board.init(hardwareMap);
        waitForStart();

        ElapsedTime timer = new ElapsedTime();

        try {
            while (opModeIsActive() && timer.seconds() < 12.0) {
                board.shoot(true, timer.seconds() >= 2.0);
                idle();
            }
        } finally {
            board.stop();
        }
    }
}