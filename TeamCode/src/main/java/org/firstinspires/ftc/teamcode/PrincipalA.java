package org.firstinspires.ftc.teamcode;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;

/**
 * TeleOp PrincipalA (todo en Gamepad 1). Es el TeleOp que se preselecciona después de los autónomos.
 *
 * CONTROLES:
 *  - Chasis: Stick Izq (avance/strafe), Stick Der X (giro)
 *  - Palo:   DPAD ARRIBA -> arriba (right 0.0000 / left 1.0000)
 *            DPAD ABAJO  -> abajo  (right 0.7306 / left 0.2777)
 *  - Shooter: X (encender/apagar), R1 +50 RPM, L1 -50 RPM
 *  - Intake:  Gatillo Der (tragar) / Gatillo Izq (expulsar)
 *
 * Nada se mueve en INIT (regla G403): los servos se energizan con el primer DPAD.
 */
@TeleOp(name = "PrincipalA", group = "TeleOp")
public class PrincipalA extends LinearOpMode {

    public static final double TICKS_PER_REV = 28.0;
    public static final double DEFAULT_TARGET_RPM = 2750.0;
    public static final double RPM_TOLERANCE = 50.0;
    public static final double MAX_RPM = 6000.0;
    public static final double RPM_STEP = 50.0;
    public static final double STRAFE_GAIN = 1.1;
    public static final double TRIGGER_DEADZONE = 0.1;

    @Override
    public void runOpMode() {
        DcMotor[] drive = DriveConfig.initMecanum(hardwareMap);

        DcMotorEx shooter = null;
        try {
            shooter = hardwareMap.get(DcMotorEx.class, "shooter");
            shooter.setDirection(DcMotorEx.Direction.FORWARD);
            shooter.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
            shooter.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
            shooter.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);
        } catch (Exception e) {
            shooter = null;
        }

        DcMotor intake = null;
        try {
            intake = hardwareMap.get(DcMotor.class, "intake");
            intake.setDirection(DcMotor.Direction.FORWARD);
            intake.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        } catch (Exception e) {
            intake = null;
        }

        PaloServos palo = new PaloServos(hardwareMap);

        telemetry.addLine("=== PrincipalA INICIALIZADO ===");
        telemetry.addData("Shooter", shooter != null ? "OK" : "NO DETECTADO ('shooter')");
        telemetry.addData("Intake", intake != null ? "OK" : "NO DETECTADO ('intake')");
        telemetry.addData("Palo", palo.status());
        telemetry.addLine("El palo no se mueve hasta el primer DPAD.");
        telemetry.update();

        waitForStart();

        double targetRpm = DEFAULT_TARGET_RPM;
        boolean shooterActive = false;
        boolean lastX = false, lastRB = false, lastLB = false;

        try {
            while (opModeIsActive()) {
                // ---------- CHASIS ----------
                DriveConfig.driveMecanum(drive,
                        -gamepad1.left_stick_y,
                        gamepad1.left_stick_x * STRAFE_GAIN,
                        gamepad1.right_stick_x,
                        1.0);

                // ---------- PALO ----------
                if (gamepad1.dpad_up) palo.up();
                else if (gamepad1.dpad_down) palo.down();

                // ---------- RPM (R1 / L1) ----------
                if (gamepad1.right_bumper && !lastRB) targetRpm = Math.min(MAX_RPM, targetRpm + RPM_STEP);
                if (gamepad1.left_bumper && !lastLB)  targetRpm = Math.max(0.0, targetRpm - RPM_STEP);
                lastRB = gamepad1.right_bumper;
                lastLB = gamepad1.left_bumper;

                // ---------- SHOOTER ----------
                if (gamepad1.x && !lastX) shooterActive = !shooterActive;
                lastX = gamepad1.x;

                double actualRpm = 0.0;
                if (shooter != null) {
                    actualRpm = shooter.getVelocity() * 60.0 / TICKS_PER_REV;
                    if (shooterActive) shooter.setVelocity(targetRpm * TICKS_PER_REV / 60.0);
                    else shooter.setPower(0);
                }
                boolean shooterReady = shooterActive && Math.abs(actualRpm - targetRpm) < RPM_TOLERANCE;

                // ---------- INTAKE ----------
                if (intake != null) {
                    double in = gamepad1.right_trigger, out = gamepad1.left_trigger;
                    if (in > TRIGGER_DEADZONE) intake.setPower(in);
                    else if (out > TRIGGER_DEADZONE) intake.setPower(-out);
                    else intake.setPower(0);
                }

                // ---------- TELEMETRÍA ----------
                telemetry.addLine("=== TELEOP PRINCIPALA ===");
                telemetry.addData("Palo", palo.isEnergized()
                        ? (palo.get() >= 0.5 ? "ARRIBA" : "ABAJO")
                        : "sin energizar (DPAD)");
                telemetry.addData("Shooter (X)", shooterActive ? "ENCENDIDO" : "APAGADO");
                telemetry.addData("RPM objetivo / real", "%.0f / %.0f  (R1 +50 / L1 -50)", targetRpm, actualRpm);
                telemetry.addData("Disparo", shooterReady ? "LISTO PARA DISPARAR" : "cargando RPM...");
                telemetry.update();
            }
        } finally {
            DriveConfig.stop(drive);
            if (shooter != null) shooter.setPower(0);
            if (intake != null) intake.setPower(0);
        }
    }
}
