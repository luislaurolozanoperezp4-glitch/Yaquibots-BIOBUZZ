package org.firstinspires.ftc.teamcode;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;

/**
 * Prueba de dirección de los motores del chasis.
 *
 * ¡LEVANTA EL ROBOT para que las ruedas no toquen el piso!
 *
 * Mantén presionado (Gamepad 1):
 *   X          -> solo frontleft  (delantera izquierda)
 *   Y          -> solo frontright (delantera derecha)
 *   A          -> solo backleft   (trasera izquierda)
 *   B          -> solo backright  (trasera derecha)
 *   DPAD ARRIBA -> las 4 ruedas "hacia adelante"
 *   DPAD DERECHA -> strafe a la derecha (usa la misma mezcla que los TeleOps)
 *                   Debe verse: FL adelante, BL atrás, FR atrás, BR adelante.
 *
 * Cada rueda debe girar como si empujara el robot HACIA ADELANTE.
 *   - Gira hacia atrás          -> cambia su dirección en DriveConfig.java
 *   - Gira una rueda distinta   -> el nombre/puerto está mal en la configuración
 *                                  de la Driver Station (o los cables cruzados)
 */
@TeleOp(name = "Motor Direction Test", group = "Test")
public class MotorDirectionTest extends LinearOpMode {

    private static final double TEST_POWER = 0.30;

    @Override
    public void runOpMode() {
        DcMotor frontLeft  = getMotor("frontleft", "frontLeft");
        DcMotor frontRight = getMotor("frontright", "frontRight");
        DcMotor backLeft   = getMotor("backleft", "backLeft");
        DcMotor backRight  = getMotor("backright", "backRight");

        frontLeft.setDirection(DriveConfig.FRONT_LEFT_DIRECTION);
        frontRight.setDirection(DriveConfig.FRONT_RIGHT_DIRECTION);
        backLeft.setDirection(DriveConfig.BACK_LEFT_DIRECTION);
        backRight.setDirection(DriveConfig.BACK_RIGHT_DIRECTION);

        DcMotor[] all = {frontLeft, frontRight, backLeft, backRight};
        for (DcMotor m : all) {
            m.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
            m.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
            m.setPower(0);
        }

        telemetry.addLine("LEVANTA EL ROBOT antes de START.");
        telemetry.addLine("X=FL  Y=FR  A=BL  B=BR  DPAD ARRIBA=todas");
        telemetry.update();

        waitForStart();

        try {
            while (opModeIsActive()) {
                boolean all4 = gamepad1.dpad_up;

                if (gamepad1.dpad_right) {
                    // Misma mezcla que los TeleOps: strafe puro a la derecha.
                    DriveConfig.driveMecanum(new DcMotor[]{frontLeft, backLeft, frontRight, backRight},
                            0, TEST_POWER, 0, 1.0);
                    telemetry.addLine("STRAFE DERECHA: FL adelante, BL atrás, FR atrás, BR adelante");
                } else {
                    frontLeft.setPower (gamepad1.x || all4 ? TEST_POWER : 0);
                    frontRight.setPower(gamepad1.y || all4 ? TEST_POWER : 0);
                    backLeft.setPower  (gamepad1.a || all4 ? TEST_POWER : 0);
                    backRight.setPower (gamepad1.b || all4 ? TEST_POWER : 0);
                }

                telemetry.addLine("Cada rueda debe empujar HACIA ADELANTE.");
                telemetry.addLine("X=FL  Y=FR  A=BL  B=BR  DPAD ARRIBA=todas");
                telemetry.addData("frontleft",  "%s | dir %s | ticks %d",
                        on(gamepad1.x || all4), DriveConfig.FRONT_LEFT_DIRECTION, frontLeft.getCurrentPosition());
                telemetry.addData("frontright", "%s | dir %s | ticks %d",
                        on(gamepad1.y || all4), DriveConfig.FRONT_RIGHT_DIRECTION, frontRight.getCurrentPosition());
                telemetry.addData("backleft",   "%s | dir %s | ticks %d",
                        on(gamepad1.a || all4), DriveConfig.BACK_LEFT_DIRECTION, backLeft.getCurrentPosition());
                telemetry.addData("backright",  "%s | dir %s | ticks %d",
                        on(gamepad1.b || all4), DriveConfig.BACK_RIGHT_DIRECTION, backRight.getCurrentPosition());
                telemetry.update();
            }
        } finally {
            for (DcMotor m : all) m.setPower(0);
        }
    }

    private static String on(boolean b) {
        return b ? "GIRANDO" : "parado ";
    }

    private DcMotor getMotor(String name, String altName) {
        try {
            return hardwareMap.get(DcMotor.class, name);
        } catch (Exception e) {
            return hardwareMap.get(DcMotor.class, altName);
        }
    }
}
