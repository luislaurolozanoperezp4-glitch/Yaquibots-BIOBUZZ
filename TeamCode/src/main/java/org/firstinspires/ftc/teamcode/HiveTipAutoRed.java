package org.firstinspires.ftc.teamcode;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;

@Autonomous(name = "Hive Tip 28 ROJO", group = "Autonomous", preselectTeleOp = "PrincipalA")
public class HiveTipAutoRed extends HiveTipAuto {
    @Override
    protected boolean isRed() {
        return true;
    }
}
