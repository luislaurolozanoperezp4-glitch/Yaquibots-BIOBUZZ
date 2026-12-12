package org.firstinspires.ftc.teamcode;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;

@Autonomous(name = "Leave & Park AZUL", group = "Autonomous", preselectTeleOp = "PrincipalA")
public class LeaveAndParkBlue extends LeaveAndPark {
    @Override
    protected boolean isRed() {
        return false;
    }
}
