package org.firstinspires.ftc.teamcode;

import com.pedropathing.follower.Follower;
import com.pedropathing.geometry.BezierLine;
import com.pedropathing.geometry.Pose;
import com.pedropathing.paths.PathChain;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.robotcore.external.hardware.camera.WebcamName;
import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
import org.firstinspires.ftc.teamcode.pedroPathing.Constants;
import org.firstinspires.ftc.vision.VisionPortal;
import org.firstinspires.ftc.vision.apriltag.AprilTagDetection;
import org.firstinspires.ftc.vision.apriltag.AprilTagProcessor;

/**
 * Autónomo HIVE TIP para FTC BIOBUZZ 2026-2027: objetivo 28 puntos.
 *
 *   LEAVE    3 pts  (al final de AUTO no toca la pared)
 *   AUTO PARK 5 pts (al final de AUTO, al menos parcialmente en la LOADING ZONE propia)
 *   HIVE TIP 20 pts (lanzar POLLEN a la CELL que mira hacia arriba hasta que el HIVE se voltea)
 *   ------------
 *   TOTAL   28 pts
 *
 * Datos del manual oficial (TU13):
 *   - Al inicio, la CELL roja que mira hacia ARRIBA es la del lado del PÚBLICO (TILE C3),
 *     con 3 NECTAR rojos dentro. Sus AprilTags son 34-37. (Fig. 10-2, sección 9.9)
 *     En azul es la CELL del lado opuesto al público (TILE D4), AprilTags 42-45.
 *   - Abertura de la CELL hacia arriba: de 53.5 a 65.6 in sobre los TILES, inclinada 30°.
 *   - El manual NO dice cuántas pelotas hacen falta para voltear el HIVE ("cuando entran
 *     suficientes"). Por eso hay una segunda carga opcional: recoger las 4 POLLEN del GARDEN
 *     rojo y lanzarlas también. MIDE en un campo de práctica cuántas se necesitan.
 *   - Solo se permite voltear el HIVE lanzando a la CELL de arriba (G417): nada de empujarlo.
 *
 * Ruta ROJA (coordenadas como LeaveAndPark: origen esquina A1, +x hacia la pared azul):
 *   START   (59.25, 9, 90°)    FRENTE AL HIVE: TILE C1, espalda contra la pared del PÚBLICO,
 *                              alineado con la CELL roja de arriba, mirando hacia el HIVE
 *   LAUNCH  (59.25, 26, 90°)   17 in recto hacia adelante; la CELL queda a 34 in, de frente
 *   [opcional] GARDEN: (10, 26, -90°) -> (10, 11, -90°) con el intake encendido -> LAUNCH
 *   VIA     (30, 40)           punto intermedio para rodear la esquina del marco del HIVE
 *   PARK    (14, 106, 0°)      dentro de la LOADING ZONE A5 y sin tocar la pared
 * AZUL = ROJA rotada 180° (x' = 144 - x, y' = 144 - y, heading + 180°).
 *
 * Planificador (máquina de estados, todo sin bloquear para que follower.update() siempre corra):
 *   DELAY -> TO_LAUNCH -> AIM -> SHOOT -> [TO_GARDEN -> COLLECT -> BACK_TO_LAUNCH -> AIM -> SHOOT]
 *         -> PARK -> DONE
 *   - El shooter acelera mientras el robot maneja.
 *   - AIM: si la cámara ve los AprilTags de la CELL de arriba, corrige el heading con el bearing.
 *   - Reserva de tiempo: a partir del segundo 30 - PARK_RESERVE_S se cancela lo que esté
 *     haciendo y se va a estacionar, para no perder LEAVE + PARK.
 *
 * ¡CALIBRAR ANTES DE COMPETIR! (constantes marcadas con TODO):
 *   mecanismo de alimentación (FEED_*), lado del shooter/intake, RPM, y pelotas para voltear.
 */
public abstract class HiveTipAuto extends LinearOpMode {

    // ======================= RUTA ROJA =======================
    /** Frente al HIVE: espalda contra la pared del público (TILE C1), alineado con la CELL de arriba. */
    public static final Pose RED_START  = new Pose(59.25, LeaveAndPark.ROBOT_HALF_LENGTH, Math.toRadians(90));
    public static final Pose RED_PARK   = LeaveAndPark.RED_PARK;
    public static final Pose RED_LAUNCH_SPOT = new Pose(59.25, 26.0, 0);
    /** Punto intermedio hacia el PARK: evita la esquina del marco del HIVE (x >= 47.3, y >= 52.5). */
    public static final Pose RED_PARK_VIA = new Pose(30.0, 40.0, Math.toRadians(45));
    /** Centro aproximado de la abertura de la CELL roja de arriba (lado del público), en planta. */
    public static final Pose RED_CELL_TARGET = new Pose(59.25, 60.0, 0);
    public static final Pose RED_GARDEN_APPROACH = new Pose(10.0, 26.0, Math.toRadians(-90));
    public static final Pose RED_GARDEN_COLLECT  = new Pose(10.0, 11.0, Math.toRadians(-90));

    private static final int RED_UP_CELL_FIRST_TAG  = 34; // 34-37
    private static final int BLUE_UP_CELL_FIRST_TAG = 42; // 42-45

    // ======================= ROBOT (TODO: CALIBRAR) =======================
    /** Ángulo entre el frente del robot y la dirección en que dispara el shooter (0 = dispara al frente). */
    public static final double SHOOTER_HEADING_OFFSET = Math.toRadians(0);   // TODO
    /** Ángulo entre el frente del robot y el lado del intake (0 = intake al frente). */
    public static final double INTAKE_HEADING_OFFSET  = Math.toRadians(0);   // TODO
    /** Desfase horizontal de la cámara respecto al shooter (grados), igual que en PruebaCCamara. */
    public static final double CAMERA_YAW_OFFSET_DEG = 0.0;                  // TODO

    public static final double TICKS_PER_REV = 28.0;
    public static final double DEFAULT_RPM   = 2750.0;   // de PrincipalA; se usa si no se ve el tag
    public static final double RPM_TOLERANCE = 50.0;

    public static final int    PRELOAD_SHOTS = 4;        // las 4 POLLEN de precarga (G304.G)
    public static final int    GARDEN_SHOTS  = 4;        // las 4 POLLEN del GARDEN propio

    // Alimentación de una pelota al shooter (TODO: ajustar a tu mecanismo)
    public static final double FEED_INTAKE_POWER = 1.0;
    public static final double FEED_TIME_S       = 0.35; // empuja una pelota
    public static final double FEED_RESET_S      = 0.30; // regresa y deja recuperar RPM
    // El palo usa PaloServos: empujar = ARRIBA, reposo = ABAJO (posiciones espejo calibradas).

    public static final double COLLECT_INTAKE_POWER = 1.0;

    // ======================= TIEMPOS DE SEGURIDAD =======================
    private static final double AUTO_LENGTH_S     = 30.0;
    private static final double PARK_RESERVE_S    = 5.0;   // tiempo guardado para estacionar
    private static final double GARDEN_MIN_TIME_S = 12.0;  // tiempo mínimo para intentar la 2a carga
    private static final double DRIVE_TIMEOUT_S   = 4.0;
    private static final double PARK_TIMEOUT_S    = 6.0;   // el PARK recorre ~100 in
    private static final double COLLECT_TIMEOUT_S = 2.5;
    private static final double AIM_LOOK_S        = 0.8;   // tiempo buscando AprilTags
    private static final double AIM_SETTLE_S      = 0.8;
    private static final double SPINUP_MAX_S      = 1.2;   // espera máxima de RPM por disparo
    private static final double MAX_POWER         = 0.7;
    private static final double COLLECT_POWER     = 0.35;

    private enum State {
        DELAY, TO_LAUNCH, AIM, SHOOT, TO_GARDEN, COLLECT, BACK_TO_LAUNCH, PARK, DONE
    }

    protected abstract boolean isRed();

    // Hardware
    private Follower follower;
    private DcMotorEx shooter;
    private DcMotor intake;
    private PaloServos palo;
    private AprilTagProcessor tags;
    private VisionPortal portal;

    @Override
    public void runOpMode() {
        final boolean red = isRed();
        Pose start   = alliance(RED_START, red);
        Pose park    = alliance(RED_PARK, red);
        Pose parkVia = alliance(RED_PARK_VIA, red);
        Pose cell    = alliance(RED_CELL_TARGET, red);
        Pose spot    = alliance(RED_LAUNCH_SPOT, red);
        double aimHeading = Math.atan2(cell.getY() - spot.getY(), cell.getX() - spot.getX())
                - SHOOTER_HEADING_OFFSET;
        Pose launch  = new Pose(spot.getX(), spot.getY(), aimHeading);
        Pose gApproach = withHeadingOffset(alliance(RED_GARDEN_APPROACH, red), -INTAKE_HEADING_OFFSET);
        Pose gCollect  = withHeadingOffset(alliance(RED_GARDEN_COLLECT, red), -INTAKE_HEADING_OFFSET);
        int firstTag = red ? RED_UP_CELL_FIRST_TAG : BLUE_UP_CELL_FIRST_TAG;

        initHardware();

        follower = Constants.createFollower(hardwareMap);
        follower.setStartingPose(start);
        follower.setMaxPower(MAX_POWER);

        PathChain toLaunch  = line(start, launch);
        PathChain toGarden  = line(launch, gApproach);
        PathChain collect   = line(gApproach, gCollect);
        PathChain backFromGarden = line(gCollect, launch);
        PathChain launchToPark   = viaPath(launch, parkVia, park);

        // ---------- INIT ----------
        double startDelay = 0.0;
        boolean gardenRun = true;
        boolean lastUp = false, lastDown = false, lastX = false;
        while (opModeInInit()) {
            if (gamepad1.dpad_up && !lastUp)     startDelay = Math.min(10.0, startDelay + 1.0);
            if (gamepad1.dpad_down && !lastDown) startDelay = Math.max(0.0, startDelay - 1.0);
            if (gamepad1.x && !lastX)            gardenRun = !gardenRun;
            lastUp = gamepad1.dpad_up; lastDown = gamepad1.dpad_down; lastX = gamepad1.x;

            telemetry.addLine("=== HIVE TIP " + (red ? "ROJO" : "AZUL") + " (meta 28 pts) ===");
            telemetry.addData("Retraso", "%.0f s (DPAD ARRIBA/ABAJO)", startDelay);
            telemetry.addData("2a carga del GARDEN", "%s (X)", gardenRun ? "SÍ" : "NO");
            telemetry.addData("Cámara", portal != null ? "lista" : "NO DETECTADA (apuntado sin cámara)");
            telemetry.addData("CELL objetivo", "AprilTags %d-%d", firstTag, firstTag + 3);
            telemetry.addLine(red
                    ? "Inicio FRENTE AL HIVE: TILE C1, espalda contra la pared del PÚBLICO, centro a 59.25 in de la pared ROJA"
                    : "Inicio FRENTE AL HIVE: TILE D6, espalda contra la pared del FONDO, centro a 59.25 in de la pared AZUL");
            telemetry.addLine("4 POLLEN de precarga en el robot.");
            telemetry.update();
        }
        if (isStopRequested()) { shutdown(); return; }

        // ---------- AUTO ----------
        ElapsedTime match = new ElapsedTime();
        ElapsedTime stateTimer = new ElapsedTime();
        ElapsedTime feedTimer = new ElapsedTime();

        State state = State.DELAY;
        boolean secondLoadDone = false;
        int shotsLeft = 0, shotsFired = 0;
        int feedPhase = 0;               // 0 = esperando RPM, 1 = empujando, 2 = regresando
        double targetRpm = DEFAULT_RPM;
        boolean aimCorrected = false;
        String log = "";

        setPalo(false);

        while (opModeIsActive() && state != State.DONE) {
            follower.update();
            double t = match.seconds();
            double timeLeft = AUTO_LENGTH_S - t;

            // Reserva de estacionamiento: pase lo que pase, ir a PARK a tiempo.
            if (timeLeft <= PARK_RESERVE_S && state != State.PARK) {
                log += "Reserva de tiempo -> PARK; ";
                stopFeed();
                setShooterRpm(0);
                follower.setMaxPower(MAX_POWER);
                follower.breakFollowing();
                follower.followPath(viaPath(follower.getPose(), parkVia, park), true);
                stateTimer.reset();
                state = State.PARK;
            }

            switch (state) {
                case DELAY:
                    if (t >= startDelay) {
                        setShooterRpm(targetRpm);          // acelera mientras maneja
                        follower.followPath(toLaunch, true);
                        stateTimer.reset();
                        state = State.TO_LAUNCH;
                    }
                    break;

                case TO_LAUNCH:
                case BACK_TO_LAUNCH:
                    if (!follower.isBusy() || stateTimer.seconds() > DRIVE_TIMEOUT_S) {
                        if (state == State.BACK_TO_LAUNCH) intake.setPower(0);
                        aimCorrected = false;
                        stateTimer.reset();
                        state = State.AIM;
                    }
                    break;

                case AIM: {
                    AprilTagDetection d = (stateTimer.seconds() < AIM_LOOK_S) ? findTag(firstTag) : null;
                    if (d != null && !aimCorrected) {
                        // bearing positivo = tag a la IZQUIERDA = girar CCW (+heading en Pedro)
                        double correction = Math.toRadians(d.ftcPose.bearing - CAMERA_YAW_OFFSET_DEG);
                        Pose p = follower.getPose();
                        follower.holdPoint(new Pose(p.getX(), p.getY(), p.getHeading() + correction));
                        targetRpm = PruebaCCamara.rpmForDistance(d.ftcPose.range);
                        setShooterRpm(targetRpm);
                        aimCorrected = true;
                        stateTimer.reset();
                        log += String.format("Tag %d a %.0f cm; ", d.id, d.ftcPose.range);
                    }
                    boolean settled = aimCorrected
                            ? stateTimer.seconds() > AIM_SETTLE_S || Math.abs(follower.getHeadingError()) < Math.toRadians(1.5)
                            : stateTimer.seconds() >= AIM_LOOK_S;
                    if (settled) {
                        shotsLeft = secondLoadDone ? GARDEN_SHOTS : PRELOAD_SHOTS;
                        feedPhase = 0;
                        feedTimer.reset();
                        state = State.SHOOT;
                    }
                    break;
                }

                case SHOOT:
                    if (feedPhase == 0) {                      // esperar RPM (con límite)
                        if (shooterReady(targetRpm) || feedTimer.seconds() > SPINUP_MAX_S) {
                            intake.setPower(FEED_INTAKE_POWER);
                            setPalo(true);
                            feedTimer.reset();
                            feedPhase = 1;
                        }
                    } else if (feedPhase == 1) {               // empujar una pelota
                        if (feedTimer.seconds() > FEED_TIME_S) {
                            stopFeed();
                            feedTimer.reset();
                            feedPhase = 2;
                            shotsLeft--;
                            shotsFired++;
                        }
                    } else {                                   // regresar y recuperar RPM
                        if (feedTimer.seconds() > FEED_RESET_S) {
                            feedTimer.reset();
                            feedPhase = 0;
                            if (shotsLeft <= 0) {
                                boolean tryGarden = gardenRun && !secondLoadDone
                                        && timeLeft >= GARDEN_MIN_TIME_S;
                                if (tryGarden) {
                                    follower.followPath(toGarden, true);
                                    state = State.TO_GARDEN;
                                } else {
                                    setShooterRpm(0);
                                    follower.followPath(launchToPark, true);
                                    state = State.PARK;
                                }
                                stateTimer.reset();
                            }
                        }
                    }
                    break;

                case TO_GARDEN:
                    if (!follower.isBusy() || stateTimer.seconds() > DRIVE_TIMEOUT_S) {
                        intake.setPower(COLLECT_INTAKE_POWER);
                        follower.setMaxPower(COLLECT_POWER);   // lento para tragar las POLLEN
                        follower.followPath(collect, true);
                        stateTimer.reset();
                        state = State.COLLECT;
                    }
                    break;

                case COLLECT:
                    if (!follower.isBusy() || stateTimer.seconds() > COLLECT_TIMEOUT_S) {
                        follower.setMaxPower(MAX_POWER);
                        secondLoadDone = true;
                        follower.followPath(backFromGarden, true);   // el intake sigue tragando
                        stateTimer.reset();
                        state = State.BACK_TO_LAUNCH;
                    }
                    break;

                case PARK:
                    if (!follower.isBusy() || stateTimer.seconds() > PARK_TIMEOUT_S) {
                        state = State.DONE;
                    }
                    break;

                default:
                    break;
            }

            Pose p = follower.getPose();
            telemetry.addData("Estado", state);
            telemetry.addData("Tiempo", "%.1f s", t);
            telemetry.addData("Disparos", shotsFired);
            telemetry.addData("RPM objetivo / real", "%.0f / %.0f", targetRpm, currentRpm());
            telemetry.addData("Pose", "(%.1f, %.1f, %.0f°)", p.getX(), p.getY(), Math.toDegrees(p.getHeading()));
            telemetry.update();
        }

        // Fin: todo detenido; el robot queda en la LOADING ZONE sin tocar la pared.
        follower.breakFollowing();
        shutdown();
        while (opModeIsActive()) {
            telemetry.addData("Estado", "DONE");
            telemetry.addData("Disparos", shotsFired);
            telemetry.addData("Registro", log);
            telemetry.update();
            idle();
        }
    }

    // ======================= AYUDAS =======================

    private PathChain line(Pose a, Pose b) {
        return follower.pathBuilder()
                .addPath(new BezierLine(a, b))
                .setLinearHeadingInterpolation(a.getHeading(), b.getHeading())
                .build();
    }

    /** Dos tramos rectos a -> via -> b (para rodear el marco del HIVE). */
    private PathChain viaPath(Pose a, Pose via, Pose b) {
        return follower.pathBuilder()
                .addPath(new BezierLine(a, via))
                .setLinearHeadingInterpolation(a.getHeading(), via.getHeading())
                .addPath(new BezierLine(via, b))
                .setLinearHeadingInterpolation(via.getHeading(), b.getHeading())
                .build();
    }

    /** Roja tal cual; azul = rotada 180° alrededor del centro del campo. */
    private static Pose alliance(Pose redPose, boolean red) {
        return red ? redPose : LeaveAndPark.rotate180(redPose);
    }

    private static Pose withHeadingOffset(Pose p, double offset) {
        return new Pose(p.getX(), p.getY(), p.getHeading() + offset);
    }

    private void initHardware() {
        shooter = hardwareMap.get(DcMotorEx.class, "shooter");
        shooter.setDirection(DcMotorEx.Direction.FORWARD);
        shooter.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
        shooter.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        shooter.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);

        intake = hardwareMap.get(DcMotor.class, "intake");
        intake.setDirection(DcMotor.Direction.FORWARD);
        intake.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);

        palo = new PaloServos(hardwareMap);

        try {
            tags = new AprilTagProcessor.Builder()
                    .setOutputUnits(DistanceUnit.CM, AngleUnit.DEGREES) // mismas unidades que la tabla de RPM
                    .build();
            portal = new VisionPortal.Builder()
                    .setCamera(hardwareMap.get(WebcamName.class, "Webcam 1"))
                    .addProcessor(tags)
                    .build();
        } catch (Exception e) {
            tags = null;
            portal = null;
        }
    }

    private AprilTagDetection findTag(int firstId) {
        if (tags == null) return null;
        for (AprilTagDetection d : tags.getDetections()) {
            if (d.ftcPose != null && d.id >= firstId && d.id <= firstId + 3) return d;
        }
        return null;
    }

    private void setShooterRpm(double rpm) {
        if (rpm <= 0) shooter.setPower(0);
        else shooter.setVelocity(rpm * TICKS_PER_REV / 60.0);
    }

    private double currentRpm() {
        return shooter.getVelocity() * 60.0 / TICKS_PER_REV;
    }

    private boolean shooterReady(double rpm) {
        return Math.abs(currentRpm() - rpm) < RPM_TOLERANCE;
    }

    private void setPalo(boolean push) {
        if (push) palo.up(); else palo.down();
    }

    private void stopFeed() {
        intake.setPower(0);
        setPalo(false);
    }

    private void shutdown() {
        if (shooter != null) shooter.setPower(0);
        if (intake != null) intake.setPower(0);
        if (portal != null) portal.close();
    }
}
