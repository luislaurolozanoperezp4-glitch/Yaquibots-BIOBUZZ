package org.firstinspires.ftc.teamcode;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.Servo;

import org.firstinspires.ftc.robotcore.external.hardware.camera.WebcamName;
import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
import org.firstinspires.ftc.vision.VisionPortal;
import org.firstinspires.ftc.vision.apriltag.AprilTagDetection;
import org.firstinspires.ftc.vision.apriltag.AprilTagProcessor;

/**
 * TeleOp PruebaCCamara: manejo + auto-apuntado al HIVE propio con AprilTags (BIOBUZZ).
 *
 * EN INIT elige la alianza: DPAD IZQUIERDA = ROJA, DPAD DERECHA = AZUL.
 * Sin alianza elegida, el auto-apuntado queda APAGADO (no apunta al HIVE contrario).
 *
 * AprilTags oficiales (manual 9.9): CELLS rojas 30-33 (lado opuesto al público) y 34-37 (lado
 * del público); azules 38-41 (público) y 42-45 (opuesto). El robot apunta a la CELL de SU alianza
 * que está ARRIBA: de las dos, la que la cámara ve más alta. Así sigue funcionando después de cada TIP.
 *
 * CONTROLES (Gamepad 1):
 *  - Chasis: sticks; L1 mantenido = media velocidad
 *  - Auto-apuntado: mantener R1, Y o A (gira solo; tú sigues manejando avance/strafe)
 *  - Shooter: X encender/apagar. RPM automáticas por distancia si el tag se vio hace < 1 s
 *  - Palo: DPAD ARRIBA/ABAJO 25° por clic (mantener = continuo), B = abajo del todo
 *  - Intake: Gatillo Der tragar / Gatillo Izq expulsar
 *
 * Nada se mueve en INIT (regla G403): los servos de cámara se posicionan al dar START.
 */
@TeleOp(name = "PruebaCCamara", group = "TeleOp")
public class PruebaCCamara extends LinearOpMode {

    // ===== Tabla distancia (cm, cámara -> tag) -> RPM. TODO: reemplazar con tiros reales. =====
    private static final double[] DIST_CM_TABLE = {100.0, 140.0, 180.0, 220.0, 260.0, 300.0};
    private static final double[] RPM_TABLE     = {2200.0, 2450.0, 2700.0, 2950.0, 3200.0, 3500.0};

    public static double rpmForDistance(double dCm) {
        if (dCm <= DIST_CM_TABLE[0]) return RPM_TABLE[0];
        int last = DIST_CM_TABLE.length - 1;
        if (dCm >= DIST_CM_TABLE[last]) return RPM_TABLE[last];
        for (int i = 1; i <= last; i++) {
            if (dCm <= DIST_CM_TABLE[i]) {
                double t = (dCm - DIST_CM_TABLE[i - 1]) / (DIST_CM_TABLE[i] - DIST_CM_TABLE[i - 1]);
                return RPM_TABLE[i - 1] + t * (RPM_TABLE[i] - RPM_TABLE[i - 1]);
            }
        }
        return RPM_TABLE[last];
    }

    // ===== Auto-apuntado (control P) =====
    private static final double kP_AIM = 0.025;
    private static final double MIN_TURN_POWER = 0.08;
    private static final double MAX_TURN_POWER = 0.45;
    private static final double ANGLE_TOLERANCE_DEG = 1.5;
    private static final double CAMERA_YAW_OFFSET_DEG = 0.0;   // TODO: calibrar en pista

    public static final int RED_FIRST_TAG = 30;   // 30-37
    public static final int BLUE_FIRST_TAG = 38;  // 38-45

    // ===== Shooter =====
    public static final double TICKS_PER_REV = 28.0;
    public static final double TARGET_RPM = 2750.0;   // fija cuando no hay tag reciente
    public static final double RPM_TOLERANCE = 50.0;
    private static final double RPM_HOLD_SEC = 1.0;

    // ===== Servos de cámara ("y" inclinación, "x" giro) =====
    private static final double CAMERA_TILT_DEG = 45.0;
    private static final double CAMERA_PAN_DEG = 90.0;

    // ===== Palo =====
    private static final double PALO_RANGE_DEG = 180.0;
    private static final double PALO_STEP_DEG = 25.0;
    private static final double PALO_HOLD_RATE_DEG_S = 45.0;
    private static final double PALO_HOLD_DELAY_S = 0.25;

    private enum Alliance { NONE, RED, BLUE }

    @Override
    public void runOpMode() {
        DcMotor[] drive = DriveConfig.initMecanum(hardwareMap);

        // Solo los nombres "y" / "x": NO se usan "Servo3"/"Servo4", que pueden ser los del palo.
        Servo cameraTilt = findServo("y");
        Servo cameraPan = findServo("x");

        PaloServos palo = new PaloServos(hardwareMap);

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

        AprilTagProcessor tags = null;
        VisionPortal portal = null;
        try {
            tags = new AprilTagProcessor.Builder()
                    .setDrawTagID(true)
                    .setDrawTagOutline(true)
                    .setDrawAxes(true)
                    .setOutputUnits(DistanceUnit.CM, AngleUnit.DEGREES)
                    .build();
            portal = new VisionPortal.Builder()
                    .setCamera(hardwareMap.get(WebcamName.class, "Webcam 1"))
                    .addProcessor(tags)
                    .build();
        } catch (Exception e) {
            tags = null;
            portal = null;
        }

        // ---------- INIT: elegir alianza ----------
        Alliance alliance = Alliance.NONE;
        while (opModeInInit()) {
            if (gamepad1.dpad_left)  alliance = Alliance.RED;
            if (gamepad1.dpad_right) alliance = Alliance.BLUE;

            telemetry.addLine("=== PruebaCCamara ===");
            telemetry.addData("ALIANZA", alliance == Alliance.NONE
                    ? "SIN ELEGIR -> DPAD IZQ = ROJA, DPAD DER = AZUL" : alliance.toString());
            telemetry.addData("Cámara", portal != null ? "lista" : "NO DETECTADA ('Webcam 1')");
            telemetry.addData("Servos cámara", (cameraTilt != null ? "y " : "") + (cameraPan != null ? "x" : ""));
            telemetry.addData("Palo", palo.status());
            telemetry.addData("Shooter", shooter != null ? "OK" : "NO DETECTADO");
            telemetry.update();
        }
        if (isStopRequested()) { if (portal != null) portal.close(); return; }

        // Ya en TELEOP: ahora sí se pueden mover los servos de cámara.
        if (cameraTilt != null) cameraTilt.setPosition(CAMERA_TILT_DEG / 180.0);
        if (cameraPan != null)  cameraPan.setPosition(CAMERA_PAN_DEG / 180.0);

        int firstTag = alliance == Alliance.RED ? RED_FIRST_TAG
                : alliance == Alliance.BLUE ? BLUE_FIRST_TAG : -1;

        boolean shooterActive = false, lastX = false, lastUp = false, lastDown = false;
        double upPressedAt = 0, downPressedAt = 0, paloDeg = 0.0;
        double lastRpm = TARGET_RPM, lastSeen = -1000.0;
        double lastLoop = getRuntime();

        try {
            while (opModeIsActive()) {
                double now = getRuntime();
                double dt = Math.min(now - lastLoop, 0.05);
                lastLoop = now;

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
                if (gamepad1.b) { paloDeg = 0.0; moved = true; }
                lastUp = gamepad1.dpad_up;
                lastDown = gamepad1.dpad_down;
                paloDeg = Math.max(0.0, Math.min(PALO_RANGE_DEG, paloDeg));
                if (moved || palo.isEnergized()) palo.set(paloDeg / PALO_RANGE_DEG);

                // ---------- APRILTAG: CELL propia que está ARRIBA ----------
                AprilTagDetection target = (tags != null && firstTag > 0) ? upCellTag(tags, firstTag) : null;
                double bearing = 0, distanceCm = 0;
                if (target != null) {
                    bearing = target.ftcPose.bearing - CAMERA_YAW_OFFSET_DEG;
                    distanceCm = target.ftcPose.range;
                    lastRpm = rpmForDistance(distanceCm);
                    lastSeen = now;
                }
                boolean rpmFresh = now - lastSeen < RPM_HOLD_SEC;

                boolean autoAim = firstTag > 0 && (gamepad1.right_bumper || gamepad1.y || gamepad1.a);
                double turn = gamepad1.right_stick_x;
                if (autoAim) {
                    turn = 0.0;
                    if (target != null && Math.abs(bearing) > ANGLE_TOLERANCE_DEG) {
                        // bearing positivo = tag a la izquierda; giro positivo = derecha -> signo negativo
                        turn = -(bearing * kP_AIM + Math.signum(bearing) * MIN_TURN_POWER);
                        turn = Math.max(-MAX_TURN_POWER, Math.min(MAX_TURN_POWER, turn));
                    }
                }

                // ---------- CHASIS ----------
                DriveConfig.driveMecanum(drive,
                        -gamepad1.left_stick_y,
                        gamepad1.left_stick_x * 1.1,
                        turn,
                        gamepad1.left_bumper ? 0.5 : 1.0);

                // ---------- SHOOTER ----------
                if (gamepad1.x && !lastX) shooterActive = !shooterActive;
                lastX = gamepad1.x;

                double actualRpm = 0.0, targetRpm = 0.0;
                if (shooter != null) {
                    actualRpm = shooter.getVelocity() * 60.0 / TICKS_PER_REV;
                    if (shooterActive) {
                        targetRpm = rpmFresh ? lastRpm : TARGET_RPM;
                        shooter.setVelocity(targetRpm * TICKS_PER_REV / 60.0);
                    } else {
                        shooter.setPower(0);
                    }
                }
                boolean ready = shooterActive && Math.abs(actualRpm - targetRpm) < RPM_TOLERANCE;

                // ---------- INTAKE ----------
                if (intake != null) {
                    double in = gamepad1.right_trigger, out = gamepad1.left_trigger;
                    if (in > 0.1) intake.setPower(in);
                    else if (out > 0.1) intake.setPower(-out);
                    else intake.setPower(0);
                }

                // ---------- TELEMETRÍA ----------
                telemetry.addLine("=== PRUEBACCAMARA " + alliance + " ===");
                if (firstTag < 0) telemetry.addLine("AUTO-APUNTADO APAGADO: no se eligió alianza en INIT");
                telemetry.addData("Giro", autoAim ? "AUTO-APUNTADO" : "MANUAL");
                if (target != null) {
                    telemetry.addData("CELL arriba", "tag %d, %.0f cm, error %.1f°", target.id, distanceCm, bearing);
                } else if (firstTag > 0) {
                    telemetry.addLine("Buscando la CELL propia de arriba...");
                }
                telemetry.addData("Shooter", shooterActive ? "ENCENDIDO" : "APAGADO");
                telemetry.addData("RPM objetivo / real", "%.0f / %.0f (%s)", targetRpm, actualRpm,
                        rpmFresh ? "por distancia" : "fija");
                telemetry.addData("Disparo", ready ? "LISTO" : "cargando RPM...");
                telemetry.addData("Palo", palo.isEnergized() ? String.format("%.0f°", paloDeg) : "sin energizar");
                telemetry.update();
            }
        } finally {
            DriveConfig.stop(drive);
            if (shooter != null) shooter.setPower(0);
            if (intake != null) intake.setPower(0);
            if (portal != null) portal.close();
        }
    }

    /**
     * De los tags de la alianza (firstTag .. firstTag+7), devuelve uno de la CELL que está ARRIBA:
     * la CELL cuyo tag la cámara ve más alto (mayor z). Devuelve null si no ve ninguno.
     */
    public static AprilTagDetection upCellTag(AprilTagProcessor tags, int firstTag) {
        AprilTagDetection best = null;
        for (AprilTagDetection d : tags.getDetections()) {
            if (d.ftcPose == null || d.id < firstTag || d.id > firstTag + 7) continue;
            if (best == null || d.ftcPose.z > best.ftcPose.z) best = d;
        }
        return best;
    }

    private Servo findServo(String name) {
        try { return hardwareMap.get(Servo.class, name); } catch (Exception e) { return null; }
    }
}
