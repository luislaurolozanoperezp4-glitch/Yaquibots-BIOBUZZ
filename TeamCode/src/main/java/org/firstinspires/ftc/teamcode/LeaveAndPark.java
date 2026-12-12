package org.firstinspires.ftc.teamcode;

import com.pedropathing.follower.Follower;
import com.pedropathing.geometry.BezierLine;
import com.pedropathing.geometry.Pose;
import com.pedropathing.paths.PathChain;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.teamcode.pedroPathing.Constants;

/**
 * Autónomo LEAVE + PARK para FTC BIOBUZZ 2026-2027 (base para Rojo y Azul).
 *
 * Reglas oficiales (Competition Manual BIOBUZZ, versión TU13):
 *   - LEAVE (3 pts AUTO, 10.5.4): al final de AUTO el robot ya NO toca la pared del perímetro.
 *   - PARK  (5 pts AUTO, 10.5.4): al final de AUTO el robot está al menos PARCIALMENTE
 *     dentro de la LOADING ZONE de su alianza (23 x 11 in, pegada a la pared).
 *   - Ambos se evalúan al final de AUTO (10.5.F): el robot debe terminar dentro de la
 *     LOADING ZONE pero SIN tocar la pared, para ganar los dos (8 pts por robot).
 *   - Inicio (G304): tocando la pared, en el lado propio (Rojo = columnas A-C,
 *     Azul = columnas D-F), fuera de la LOADING ZONE, sin tocar una FLOWER, dentro de 18 in.
 *   - G402: no entrar al lado contrario durante AUTO.
 *
 * Sistema de coordenadas (pulgadas, campo de 144 x 144, igual que la Figura 9-5):
 *   origen (0,0) = esquina del TILE A1 (lado del público, pared de la alianza ROJA)
 *   +x = de la columna A hacia la F (hacia la pared AZUL)
 *   +y = de la fila 1 hacia la 6 (alejándose del público)
 *   heading 0° = mirando hacia +x
 *   LOADING ZONE roja = TILE A5 (x 0-11, y ~96.5-119.5)
 *   LOADING ZONE azul = TILE F2 (x 133-144, y ~24.5-47.5)
 *
 * Ruta ROJA (robot de 18 x 18 in):
 *   START (9, 84, 0°)    TILE A4, espalda contra la pared roja, debajo de la LOADING ZONE
 *     └─ LEAVE: 15 in recto hacia el centro, se despega de la pared
 *        LEAVE (24, 84, 0°)
 *          └─ PARK: diagonal de 24 in hacia la LOADING ZONE
 *             PARK (14, 106, 0°)  robot ocupa x 5-23, y 97-115: dentro de la zona y a 5 in de la pared
 *
 * El campo de BIOBUZZ es simétrico por ROTACIÓN de 180° (no espejo): la ruta AZUL es
 * x' = 144 - x, y' = 144 - y, heading' = heading + 180°.
 *
 * Planificador (máquina de estados):
 *   INIT_DELAY -> LEAVE -> PARK -> DONE
 *   - Retraso de inicio: 15 s POR DEFECTO (el robot espera la mitad de AUTO y luego sale).
 *     En INIT se puede cambiar con DPAD ARRIBA/ABAJO (0-20 s)
 *     para no chocar con el robot aliado.
 *   - Cada tramo tiene un tiempo máximo. Si se vence (robot atorado o empujado),
 *     se cancela el seguimiento y se pasa al siguiente estado, para que el robot
 *     nunca se quede empujando contra otro robot hasta el final del periodo.
 *   - Si queda poco tiempo del periodo autónomo, el tramo PARK se omite.
 *
 * IMPORTANTE: el robot debe colocarse EXACTAMENTE en la pose START (espalda tocando la
 * pared, centro a 84 in del lado del público en rojo / a 60 in en azul). Pedro Pathing
 * confía en esa pose. Si el robot no mide 18 in de largo, ajusta ROBOT_HALF_LENGTH.
 * Coordina con tu aliado: él no debe iniciar en el mismo TILE.
 */
public abstract class LeaveAndPark extends LinearOpMode {

    // ======================= RUTA (ALIANZA ROJA) =======================
    /** Mitad del largo del robot (frente a espalda), en pulgadas. 9.0 = robot de 18 in. */
    public static final double ROBOT_HALF_LENGTH = 9.0;

    public static final Pose RED_START = new Pose(ROBOT_HALF_LENGTH, 84.0, Math.toRadians(0));
    public static final Pose RED_LEAVE = new Pose(24.0,  84.0, Math.toRadians(0));
    public static final Pose RED_PARK  = new Pose(14.0, 106.0, Math.toRadians(0));

    public static final double FIELD_SIZE_IN = 144.0;

    // ======================= SEGURIDAD =======================
    private static final double MAX_POWER          = 0.6;  // velocidad moderada = más precisión
    private static final double LEAVE_TIMEOUT_S    = 4.0;
    private static final double PARK_TIMEOUT_S     = 4.0;
    private static final double AUTO_LENGTH_S      = 30.0;
    private static final double MIN_TIME_FOR_PARK  = 3.0;  // si queda menos, no se intenta el PARK
    /** Retraso por defecto: espera 15 s de los 30 s de AUTO para dejar libre el camino al aliado. */
    public static final double DEFAULT_START_DELAY_S = 15.0;
    private static final double MAX_START_DELAY_S  = 20.0;

    private enum State { INIT_DELAY, LEAVE, PARK, DONE }

    /** true = alianza roja; false = alianza azul (ruta roja rotada 180°). */
    protected abstract boolean isRed();

    /** Rota una pose roja 180° alrededor del centro del campo para obtener la azul. */
    public static Pose rotate180(Pose p) {
        return new Pose(FIELD_SIZE_IN - p.getX(), FIELD_SIZE_IN - p.getY(),
                wrapAngle(p.getHeading() + Math.PI));
    }

    private static double wrapAngle(double rad) {
        while (rad > Math.PI) rad -= 2 * Math.PI;
        while (rad <= -Math.PI) rad += 2 * Math.PI;
        return rad;
    }

    @Override
    public void runOpMode() {
        Pose start = isRed() ? RED_START : rotate180(RED_START);
        Pose leave = isRed() ? RED_LEAVE : rotate180(RED_LEAVE);
        Pose park  = isRed() ? RED_PARK  : rotate180(RED_PARK);

        Follower follower = Constants.createFollower(hardwareMap);
        follower.setStartingPose(start);
        follower.setMaxPower(MAX_POWER);

        PathChain leavePath = follower.pathBuilder()
                .addPath(new BezierLine(start, leave))
                .setLinearHeadingInterpolation(start.getHeading(), leave.getHeading())
                .build();

        PathChain parkPath = follower.pathBuilder()
                .addPath(new BezierLine(leave, park))
                .setLinearHeadingInterpolation(leave.getHeading(), park.getHeading())
                .build();

        // ---------- INIT: selección de retraso ----------
        double startDelay = DEFAULT_START_DELAY_S;
        boolean lastUp = false, lastDown = false;

        while (opModeInInit()) {
            if (gamepad1.dpad_up && !lastUp)     startDelay = Math.min(MAX_START_DELAY_S, startDelay + 1.0);
            if (gamepad1.dpad_down && !lastDown) startDelay = Math.max(0.0, startDelay - 1.0);
            lastUp = gamepad1.dpad_up;
            lastDown = gamepad1.dpad_down;

            telemetry.addLine("=== LEAVE + PARK " + (isRed() ? "ROJO" : "AZUL") + " ===");
            telemetry.addData("Retraso de inicio", "%.0f s  (DPAD ARRIBA/ABAJO)", startDelay);
            telemetry.addData("Start", fmt(start));
            telemetry.addData("Leave", fmt(leave));
            telemetry.addData("Park",  fmt(park));
            telemetry.addLine(isRed()
                    ? "Inicio: TILE A4, espalda contra la pared ROJA, centro a 84 in del lado del público"
                    : "Inicio: TILE F3, espalda contra la pared AZUL, centro a 60 in del lado del público");
            telemetry.addLine("Meta: dentro de la LOADING ZONE sin tocar la pared (LEAVE 3 + PARK 5)");
            telemetry.update();
        }
        if (isStopRequested()) return;

        // ---------- AUTÓNOMO ----------
        ElapsedTime matchTimer = new ElapsedTime();
        ElapsedTime stateTimer = new ElapsedTime();
        State state = State.INIT_DELAY;
        String result = "";

        while (opModeIsActive() && state != State.DONE) {
            follower.update();

            switch (state) {
                case INIT_DELAY:
                    if (matchTimer.seconds() >= startDelay) {
                        follower.followPath(leavePath, true);
                        stateTimer.reset();
                        state = State.LEAVE;
                    }
                    break;

                case LEAVE:
                    if (!follower.isBusy() || stateTimer.seconds() > LEAVE_TIMEOUT_S) {
                        if (follower.isBusy()) {
                            follower.breakFollowing();
                            result = "LEAVE por tiempo límite; ";
                        }
                        double timeLeft = AUTO_LENGTH_S - matchTimer.seconds();
                        if (timeLeft >= MIN_TIME_FOR_PARK) {
                            follower.followPath(parkPath, true);
                            stateTimer.reset();
                            state = State.PARK;
                        } else {
                            result += "PARK omitido (sin tiempo)";
                            state = State.DONE;
                        }
                    }
                    break;

                case PARK:
                    if (!follower.isBusy() || stateTimer.seconds() > PARK_TIMEOUT_S) {
                        if (follower.isBusy()) {
                            follower.breakFollowing();
                            result += "PARK por tiempo límite";
                        } else {
                            result += "PARK completado";
                        }
                        state = State.DONE;
                    }
                    break;

                default:
                    break;
            }

            telemetry.addData("Estado", state);
            telemetry.addData("Tiempo", "%.1f s", matchTimer.seconds());
            telemetry.addData("Pose", fmt(follower.getPose()));
            telemetry.update();
        }

        // Robot detenido y quieto hasta el final del periodo.
        follower.breakFollowing();
        while (opModeIsActive()) {
            telemetry.addData("Estado", "DONE");
            telemetry.addData("Resultado", result);
            telemetry.addData("Pose final", fmt(follower.getPose()));
            telemetry.update();
            idle();
        }
    }

    private static String fmt(Pose p) {
        return String.format("(%.1f, %.1f, %.0f°)", p.getX(), p.getY(), Math.toDegrees(p.getHeading()));
    }
}
