package org.firstinspires.ftc.teamcode;

import com.pedropathing.follower.Follower;
import com.pedropathing.geometry.BezierLine;
import com.pedropathing.geometry.Pose;
import com.pedropathing.paths.PathChain;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;

import org.firstinspires.ftc.teamcode.pedroPathing.Constants;

/**
 * Autónomo AutoV1Proto
 *
 * Recorrido:
 * - Inicio (start) : (5.85, 108.48, 0°)
 * - Tramo 1 (point1): (29.31, 108.79, 0°) - Interpolación Lineal
 */
@Autonomous(name = "AutoV1Proto", group = "Autonomous")
public class AutoV1Proto extends LinearOpMode {

    private Follower follower;

    // Coordenadas exportadas de Pedro Pathing Visualizer
    private final Pose startPose = new Pose(5.85, 108.4774, Math.toRadians(0));
    private final Pose point1    = new Pose(29.3051, 108.7903, Math.toRadians(0));

    private PathChain pathChain;

    @Override
    public void runOpMode() {

        // Inicializar el Follower usando las constantes calibradas de tu robot
        follower = Constants.createFollower(hardwareMap);
        follower.setStartingPose(startPose);

        // Construir la trayectoria (PathChain) exportada del Visualizer
        pathChain = follower.pathBuilder()
                .addPath(new BezierLine(startPose, point1))
                .setLinearHeadingInterpolation(startPose.getHeading(), point1.getHeading())
                .build();

        telemetry.addData("Estado", "Inicializado y listo");
        telemetry.addData("Pose Inicial", "X: %.2f, Y: %.2f, Heading: %.1f°",
                startPose.getX(), startPose.getY(), Math.toDegrees(startPose.getHeading()));
        telemetry.update();

        waitForStart();

        if (isStopRequested()) return;

        // Iniciar la trayectoria autónoma
        follower.followPath(pathChain, true);

        while (opModeIsActive() && !isStopRequested()) {
            follower.update();

            telemetry.addLine("=== AUTÓNOMO AutoV1Proto ===");
            telemetry.addData("Posición X", "%.2f in", follower.getPose().getX());
            telemetry.addData("Posición Y", "%.2f in", follower.getPose().getY());
            telemetry.addData("Orientación (Heading)", "%.2f°", Math.toDegrees(follower.getPose().getHeading()));
            telemetry.addData("Estado Ruta", follower.isBusy() ? "En Progreso" : "Completado");

            telemetry.update();
        }
    }
}
