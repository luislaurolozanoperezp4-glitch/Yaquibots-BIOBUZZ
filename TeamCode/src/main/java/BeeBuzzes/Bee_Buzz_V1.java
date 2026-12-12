package BeeBuzzes;

import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.IMU;

import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.teamcode.DriveConfig;

/**
 * Bee_Buzz_V1: manejo field-centric + intake + shooter (todo en Gamepad 1).
 *  - Stick Izq: avance / strafe respecto al campo.  Stick Der X: giro.
 *  - RB + LB juntos: la dirección actual del robot pasa a ser el nuevo "Norte".
 *  - Intake:  Gatillo Der (tragar) / Gatillo Izq (expulsar).
 *  - Shooter: X (encender/apagar), DPAD ARRIBA +50 RPM, DPAD ABAJO -50 RPM.
 * El Norte inicial es hacia donde mira el robot al dar START.
 * Si hay que girar y avanzar a la vez y no alcanza la potencia, se recorta primero el giro.
 */
@TeleOp(name = "Bee_Buzz_V1")
public class Bee_Buzz_V1 extends OpMode {

    private static final double TURN_MULTIPLIER = 1.25;
    private static final double DEADZONE = 0.05;

    // Shooter (mismos valores que PrincipalA)
    private static final double TICKS_PER_REV = 28.0;
    private static final double DEFAULT_TARGET_RPM = 2750.0;
    private static final double MAX_RPM = 6000.0;
    private static final double RPM_STEP = 50.0;
    private static final double RPM_TOLERANCE = 50.0;
    private static final double TRIGGER_DEADZONE = 0.1;

    private DcMotor[] drive;   // {frontLeft, backLeft, frontRight, backRight}
    private IMU imu;
    private double headingOffset = 0;

    private DcMotorEx shooter;   // null si no está en la configuración
    private DcMotor intake;      // null si no está en la configuración
    private boolean shooterOn = false;
    private double targetRpm = DEFAULT_TARGET_RPM;
    private boolean lastX = false, lastUp = false, lastDown = false;

    @Override
    public void init() {
        drive = DriveConfig.initMecanum(hardwareMap);

        imu = hardwareMap.get(IMU.class, "imu");
        // Misma orientación del Control Hub que el resto del código y Pedro Pathing.
        imu.initialize(new IMU.Parameters(DriveConfig.hubOrientation()));

        try {
            shooter = hardwareMap.get(DcMotorEx.class, "shooter");
            shooter.setDirection(DcMotorEx.Direction.FORWARD);
            shooter.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
            shooter.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
            shooter.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);
            shooter.setPower(0);
        } catch (Exception e) {
            shooter = null;
        }
        try {
            intake = hardwareMap.get(DcMotor.class, "intake");
            intake.setDirection(DcMotor.Direction.FORWARD);
            intake.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
            intake.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
            intake.setPower(0);
        } catch (Exception e) {
            intake = null;
        }

        telemetry.addData("Shooter", shooter != null ? "OK" : "NO DETECTADO ('shooter')");
        telemetry.addData("Intake", intake != null ? "OK" : "NO DETECTADO ('intake')");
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

        // ---------- INTAKE ----------
        if (intake != null) {
            double in = gamepad1.right_trigger, out = gamepad1.left_trigger;
            if (in > TRIGGER_DEADZONE) intake.setPower(in);
            else if (out > TRIGGER_DEADZONE) intake.setPower(-out);
            else intake.setPower(0);
        }

        // ---------- SHOOTER ----------
        if (gamepad1.x && !lastX) shooterOn = !shooterOn;
        if (gamepad1.dpad_up && !lastUp) targetRpm = Math.min(MAX_RPM, targetRpm + RPM_STEP);
        if (gamepad1.dpad_down && !lastDown) targetRpm = Math.max(0.0, targetRpm - RPM_STEP);
        lastX = gamepad1.x;
        lastUp = gamepad1.dpad_up;
        lastDown = gamepad1.dpad_down;

        double actualRpm = 0.0;
        if (shooter != null) {
            actualRpm = shooter.getVelocity() * 60.0 / TICKS_PER_REV;
            if (shooterOn) shooter.setVelocity(targetRpm * TICKS_PER_REV / 60.0);
            else shooter.setPower(0);
        }
        boolean ready = shooterOn && Math.abs(actualRpm - targetRpm) < RPM_TOLERANCE;

        telemetry.addData("Shooter (X)", shooter == null ? "NO DETECTADO" : (shooterOn ? "ENCENDIDO" : "APAGADO"));
        telemetry.addData("RPM objetivo / real", "%.0f / %.0f  (DPAD ↑ +50 / ↓ -50)", targetRpm, actualRpm);
        telemetry.addData("Disparo", ready ? "LISTO PARA DISPARAR" : (shooterOn ? "cargando RPM..." : "-"));
        telemetry.addData("Intake", intake == null ? "NO DETECTADO" : "Gatillo Der tragar / Izq expulsar");
        telemetry.addData("Heading (Norte)", "%.0f°", Math.toDegrees(heading));
        telemetry.addLine("RB + LB = nuevo Norte");
        telemetry.update();
    }

    @Override
    public void stop() {
        if (drive != null) DriveConfig.stop(drive);
        if (shooter != null) shooter.setPower(0);
        if (intake != null) intake.setPower(0);
    }

    private static double deadzone(double v) {
        return Math.abs(v) < DEADZONE ? 0.0 : v;
    }
}
