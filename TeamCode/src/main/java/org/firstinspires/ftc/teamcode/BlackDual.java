package org.firstinspires.ftc.teamcode;

import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

@TeleOp(name = "Black Dual", group = "Practice")
public class BlackDual extends BlackPractice {
    @Override
    protected boolean dual() {
        return true;
    }
}
