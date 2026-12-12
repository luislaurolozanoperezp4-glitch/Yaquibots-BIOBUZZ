package org.firstinspires.ftc.teamcode;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;

/**
 * PShooter: TeleOp de prueba para encontrar las RPM de tiro mientras se maneja (Gamepad 1).
 *
 * RPM:   DPAD DERECHA +100 | DPAD IZQUIERDA -100 | Y +500 (pasa de 4000 -> vuelve a 1000)
 *        X enciende / apaga el shooter
 * Palo:  DPAD ARRIBA / ABAJO = 25° del recorrido por clic; mantenido sigue moviendo ~45°/s
 *        A = arriba del todo, B = abajo del todo
 *        (el recorrido va entre las posiciones calibradas de PaloServos, nunca fuera de ellas)
 * Chasis: sticks; L1 mantenido = media velocidad
 * Intake: Gatillo Der tragar / Gatillo Izq expulsar
 */
@TeleOp(name = "PShooter", group = "Pruebas")
public class PShooter extends LinearOpMode {

    public static final double TICKS_PER_REV = 28.0;
    public static final double START_RPM = 2650.0;
    public static final double MAX_RPM = 6000.0;
    public static final double RPM_TOLERANCE = 50.0;

    /** Recorrido del palo expresado en "grados" de 0 a 180 (solo para el piloto). */
    private static final double PALO_RANGE_DEG = 180.0;
    private static final double PALO_STEP_DEG = 25.0;
    private static final double PALO_HOLD_RATE_DEG_S = 45.0;
    private static final double PALO_HOLD_DELAY_S = 0.25;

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

        telemetry.addLine("=== PSHOOTER INICIALIZADO ===");
        telemetry.addData("RPM inicial", "%.0f", START_RPM);
        telemetry.addData("Shooter", shooter != null ? "OK" : "NO DETECTADO ('shooter')");
        telemetry.addData("Palo", palo.status());
        telemetry.addLine("El palo no se mueve hasta usar DPAD ARRIBA/ABAJO, A o B.");
        telemetry.update();

        waitForStart();

        double targetRpm = START_RPM;
        boolean shooterActive = false;
        boolean lastX = false, lastY = false, lastRight = false, lastLeft = false;
        boolean lastUp = false, lastDown = false;
        double upPressedAt = 0, downPressedAt = 0;
        double paloDeg = 0.0;
        double lastLoop = getRuntime();

        try {
            while (opModeIsActive()) {
                double now = getRuntime();
                double dt = Math.min(now - lastLoop, 0.05);
                lastLoop = now;

                // ---------- RPM ----------
                if (gamepad1.dpad_right && !lastRight) targetRpm = Math.min(MAX_RPM, targetRpm + 100.0);
                if (gamepad1.dpad_left && !lastLeft)   targetRpm = Math.max(0.0, targetRpm - 100.0);
                if (gamepad1.y && !lastY) {
                    targetRpm += 500.0;
                    if (targetRpm > 4000.0) targetRpm = 1000.0;
                }
                lastRight = gamepad1.dpad_right;
                lastLeft = gamepad1.dpad_left;
                lastY = gamepad1.y;

                // ---------- CHASIS ----------
                DriveConfig.driveMecanum(drive,
                        -gamepad1.left_stick_y,
                        gamepad1.left_stick_x * 1.1,
                        gamepad1.right_stick_x,
                        gamepad1.left_bumper ? 0.5 : 1.0);

                // ---------- PALO ----------
                boolean moved = false;
                if (gamepad1.dpad_up) {
                    if (!lastUp) { paloDeg += PALO_STEP_DEG; upPressedAt = now; }
                    else if (now - upPressedAt >= PALO_HOLD_DELAY_S) paloDeg += PALO_HOLD_RATE_DEG_S * dt;
                    moved = true;
                }
                if (gamepad1.dpad_down) {
                    if (!lastDown) { paloDeg -= PALO_STEP_DEG; downPressedAt = now; }
                    else if (now - downPressedAt >= PALO_HOLD_DELAY_S) paloDeg -= PALO_HOLD_RATE_DEG_S * dt;
                    moved = true;
                }
                if (gamepad1.a)      { paloDeg = PALO_RANGE_DEG; moved = true; }
                else if (gamepad1.b) { paloDeg = 0.0; moved = true; }
                lastUp = gamepad1.dpad_up;
                lastDown = gamepad1.dpad_down;

                paloDeg = Math.max(0.0, Math.min(PALO_RANGE_DEG, paloDeg));
                if (moved || palo.isEnergized()) palo.set(paloDeg / PALO_RANGE_DEG);

                // ---------- SHOOTER ----------
                if (gamepad1.x && !lastX) shooterActive = !shooterActive;
                lastX = gamepad1.x;

                double actualRpm = 0.0;
                if (shooter != null) {
                    actualRpm = shooter.getVelocity() * 60.0 / TICKS_PER_REV;
                    if (shooterActive) shooter.setVelocity(targetRpm * TICKS_PER_REV / 60.0);
                    else shooter.setPower(0);
                }

                // ---------- INTAKE ----------
                if (intake != null) {
                    double in = gamepad1.right_trigger, out = gamepad1.left_trigger;
                    if (in > 0.1) intake.setPower(in);
                    else if (out > 0.1) intake.setPower(-out);
                    else intake.setPower(0);
                }

                // ---------- TELEMETRÍA ----------
                telemetry.addLine("=== PSHOOTER - PRUEBA DE RPM ===");
                telemetry.addData("Shooter (X)", shooterActive ? "ENCENDIDO" : "APAGADO");
                telemetry.addData("RPM objetivo", "%.0f", targetRpm);
                telemetry.addData("RPM reales", "%.0f%s", actualRpm,
                        shooterActive && Math.abs(actualRpm - targetRpm) < RPM_TOLERANCE ? "  (LISTO)" : "");
                telemetry.addData("Palo", palo.isEnergized()
                        ? String.format("%.0f° de %.0f°", paloDeg, PALO_RANGE_DEG) : "sin energizar");
                telemetry.addLine("DPAD DER +100 | DPAD IZQ -100 | Y +500");
                telemetry.addLine("Palo: DPAD ARRIBA/ABAJO 25° | A arriba | B abajo");
                telemetry.update();
            }
        } finally {
            DriveConfig.stop(drive);
            if (shooter != null) shooter.setPower(0);
            if (intake != null) intake.setPower(0);
        }
    }
}
