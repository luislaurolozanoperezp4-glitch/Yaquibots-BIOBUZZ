package org.firstinspires.ftc.teamcode;

import com.qualcomm.hardware.rev.RevHubOrientationOnRobot;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.HardwareMap;

/**
 * ÚNICO lugar donde se configura el chasis: direcciones de los 4 motores, orientación del
 * Control Hub (IMU) y la mezcla mecanum. Lo usan todos los TeleOps, los autónomos y Pedro Pathing.
 *
 * CÓMO CALIBRAR LAS DIRECCIONES (OpMode "Motor Direction Test"):
 *   1. Levanta el robot para que las ruedas no toquen el piso.
 *   2. Prueba cada rueda sola. Cada una debe girar como si empujara el robot HACIA ADELANTE.
 *   3. Si una rueda gira hacia atrás, cambia su valor aquí (FORWARD <-> REVERSE).
 *   4. Si al presionar el botón de una rueda gira OTRA rueda, revisa el nombre/puerto de ese
 *      motor en la configuración de la Driver Station.
 */
public final class DriveConfig {

    private DriveConfig() {}

    public static final DcMotorSimple.Direction FRONT_LEFT_DIRECTION  = DcMotorSimple.Direction.REVERSE;
    public static final DcMotorSimple.Direction BACK_LEFT_DIRECTION   = DcMotorSimple.Direction.REVERSE;
    public static final DcMotorSimple.Direction FRONT_RIGHT_DIRECTION = DcMotorSimple.Direction.FORWARD;
    public static final DcMotorSimple.Direction BACK_RIGHT_DIRECTION  = DcMotorSimple.Direction.FORWARD;

    /**
     * Montaje del Control Hub: vertical en la espalda del robot, logo hacia ATRÁS, USB hacia ARRIBA
     * (el mismo que usa Pedro Pathing en Constants). Si mueves el hub, cámbialo solo aquí.
     */
    public static final RevHubOrientationOnRobot.LogoFacingDirection HUB_LOGO =
            RevHubOrientationOnRobot.LogoFacingDirection.BACKWARD;
    public static final RevHubOrientationOnRobot.UsbFacingDirection HUB_USB =
            RevHubOrientationOnRobot.UsbFacingDirection.UP;

    public static RevHubOrientationOnRobot hubOrientation() {
        return new RevHubOrientationOnRobot(HUB_LOGO, HUB_USB);
    }

    /**
     * Obtiene los 4 motores del chasis ya configurados, en el orden
     * {frontLeft, backLeft, frontRight, backRight}. Acepta "frontleft" o "frontLeft" por motor.
     */
    public static DcMotor[] initMecanum(HardwareMap hw) {
        DcMotor fl = motor(hw, "frontleft", "frontLeft", FRONT_LEFT_DIRECTION);
        DcMotor bl = motor(hw, "backleft", "backLeft", BACK_LEFT_DIRECTION);
        DcMotor fr = motor(hw, "frontright", "frontRight", FRONT_RIGHT_DIRECTION);
        DcMotor br = motor(hw, "backright", "backRight", BACK_RIGHT_DIRECTION);
        return new DcMotor[]{fl, bl, fr, br};
    }

    /**
     * Mezcla mecanum estándar (marco del robot). drive: + adelante, strafe: + derecha,
     * turn: + horario (derecha). scale: multiplicador de velocidad (1.0 normal).
     */
    public static void driveMecanum(DcMotor[] m, double drive, double strafe, double turn, double scale) {
        double denom = Math.max(Math.abs(drive) + Math.abs(strafe) + Math.abs(turn), 1.0);
        double k = scale / denom;
        m[0].setPower((drive + strafe + turn) * k); // frontLeft
        m[1].setPower((drive - strafe + turn) * k); // backLeft
        m[2].setPower((drive - strafe - turn) * k); // frontRight
        m[3].setPower((drive + strafe - turn) * k); // backRight
    }

    public static void stop(DcMotor[] m) {
        for (DcMotor motor : m) motor.setPower(0);
    }

    private static DcMotor motor(HardwareMap hw, String name, String altName, DcMotorSimple.Direction dir) {
        DcMotor m;
        try {
            m = hw.get(DcMotor.class, name);
        } catch (Exception e) {
            m = hw.get(DcMotor.class, altName);
        }
        m.setDirection(dir);
        m.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        m.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        m.setPower(0);
        return m;
    }
}
