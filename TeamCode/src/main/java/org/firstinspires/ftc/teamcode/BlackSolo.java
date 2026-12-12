package org.firstinspires.ftc.teamcode;

import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

@TeleOp(name = "Black Solo", group = "Practice")
public class BlackSolo extends BlackPractice {
    @Override
    protected boolean dual() {
        return false;
    }
}
