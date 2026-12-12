package org.firstinspires.ftc.teamcode;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;

@Autonomous(name = "Leave & Park ROJO", group = "Autonomous", preselectTeleOp = "PrincipalA")
public class LeaveAndParkRed extends LeaveAndPark {
    @Override
    protected boolean isRed() {
        return true;
    }
}
