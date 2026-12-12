package org.firstinspires.ftc.teamcode;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;

@Autonomous(name = "Hive Tip 28 AZUL", group = "Autonomous", preselectTeleOp = "PrincipalA")
public class HiveTipAutoBlue extends HiveTipAuto {
    @Override
    protected boolean isRed() {
        return false;
    }
}
