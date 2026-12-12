package org.firstinspires.ftc.teamcode;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.Servo;

@TeleOp(name = "Black Servo Calibration", group = "Black")
public class BlackServoCalibration extends LinearOpMode {

    @Override
    public void runOpMode() {

        Servo right = hardwareMap.get(
                Servo.class, "right");

        Servo left = hardwareMap.get(
                Servo.class, "left");

        double rightPos = Double.NaN;
        double leftPos = Double.NaN;

        boolean rightReady = false;
        boolean leftReady = false;

        telemetry.addLine("Ready - No position commanded");
        telemetry.update();

        waitForStart();

        while (opModeIsActive()) {

            double rightStick = gamepad1.right_stick_y;
            double leftStick = gamepad1.left_stick_y;

            if (Math.abs(rightStick) <= 0.10) {
                rightReady = true;
            } else if (rightReady) {
                rightPos = (1.0 - rightStick) / 2.0;
                right.setPosition(rightPos);
            }

            if (Math.abs(leftStick) <= 0.10) {
                leftReady = true;
            } else if (leftReady) {
                leftPos = (1.0 - leftStick) / 2.0;
                left.setPosition(leftPos);
            }

            telemetry.addData("Right - Port 4",
                    Double.isNaN(rightPos)
                            ? "UNSET"
                            : String.format("%.4f", rightPos));

            telemetry.addData("Left - Port 5",
                    Double.isNaN(leftPos)
                            ? "UNSET"
                            : String.format("%.4f", leftPos));

            telemetry.update();
            sleep(20);
        }
    }
}