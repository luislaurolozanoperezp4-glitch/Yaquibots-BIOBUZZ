package BeeBuzzes;

import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.IMU;

import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.teamcode.DriveConfig;

/**
 * Bee_Buzz_V1: manejo field-centric (solo chasis, Gamepad 1).
 *  - Stick Izq: avance / strafe respecto al campo.  Stick Der X: giro.
 *  - RB + LB juntos: la dirección actual del robot pasa a ser el nuevo "Norte".
 * El Norte inicial es hacia donde mira el robot al dar START.
 * Si hay que girar y avanzar a la vez y no alcanza la potencia, se recorta primero el giro.
 */
@TeleOp(name = "Bee_Buzz_V1")
public class Bee_Buzz_V1 extends OpMode {

    private static final double TURN_MULTIPLIER = 1.25;
    private static final double DEADZONE = 0.05;

    private DcMotor[] drive;   // {frontLeft, backLeft, frontRight, backRight}
    private IMU imu;
    private double headingOffset = 0;

    @Override
    public void init() {
        drive = DriveConfig.initMecanum(hardwareMap);

        imu = hardwareMap.get(IMU.class, "imu");
        // Misma orientación del Control Hub que el resto del código y Pedro Pathing.
        imu.initialize(new IMU.Parameters(DriveConfig.hubOrientation()));

        telemetry.addLine("Pon el robot mirando hacia el frente del campo antes de START.");
        telemetry.update();
    }

    @Override
    public void start() {
        // El Norte se fija al iniciar, no en INIT (el robot se puede mover entre INIT y START).
        imu.resetYaw();
        headingOffset = 0;
    }

    @Override
    public void loop() {
        double drv = deadzone(-gamepad1.left_stick_y);
        double str = deadzone(gamepad1.left_stick_x);   // + = derecha
        double turn = deadzone(gamepad1.right_stick_x) * TURN_MULTIPLIER;

        double rawHeading = imu.getRobotYawPitchRollAngles().getYaw(AngleUnit.RADIANS);
        if (gamepad1.right_bumper && gamepad1.left_bumper) headingOffset = rawHeading;
        double heading = rawHeading - headingOffset;

        // Campo -> robot
        double cos = Math.cos(heading), sin = Math.sin(heading);
        double robotDrive  = drv * cos - str * sin;
        double robotStrafe = drv * sin + str * cos;

        // Prioridad al desplazamiento: si no alcanza, se recorta el giro.
        double maxDrive = Math.abs(robotDrive) + Math.abs(robotStrafe);
        if (maxDrive < 1.0 && maxDrive + Math.abs(turn) > 1.0) {
            turn = Math.copySign(1.0 - maxDrive, turn);
        }

        DriveConfig.driveMecanum(drive, robotDrive, robotStrafe, turn, 1.0);

        telemetry.addData("Heading (Norte)", "%.0f°", Math.toDegrees(heading));
        telemetry.addLine("RB + LB = nuevo Norte");
        telemetry.update();
    }

    @Override
    public void stop() {
        if (drive != null) DriveConfig.stop(drive);
    }

    private static double deadzone(double v) {
        return Math.abs(v) < DEADZONE ? 0.0 : v;
    }
}
