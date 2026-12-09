package org.firstinspires.ftc.teamcode.opmodes.unicorns;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import org.firstinspires.ftc.teamcode.utils.Unicorns_ProgrammingBoard;

@TeleOp(name = "Unicorns TeleOp A", group = "Unicorns Comp OpMode")
public class chair extends LinearOpMode {

    private final Unicorns_ProgrammingBoard board = new Unicorns_ProgrammingBoard();

    @Override
    public void runOpMode() {
        board.init(hardwareMap);

        try {
            waitForStart();

            while (opModeIsActive()) {
                double forward = -gamepad1.left_stick_y;
                double strafe = gamepad1.left_stick_x;
                double turn = gamepad1.right_stick_x;

                board.drive(forward, strafe, turn, 1.0);
                idle();
            }
        } finally {
            board.stop();
        }
    }
}