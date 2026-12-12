package org.firstinspires.ftc.teamcode.pedroPathing;

import com.pedropathing.follower.Follower;
import com.pedropathing.follower.FollowerConstants;
import com.pedropathing.ftc.FollowerBuilder;
import com.pedropathing.ftc.drivetrains.MecanumConstants;
import com.pedropathing.ftc.localization.Encoder;
import com.pedropathing.ftc.localization.constants.TwoWheelConstants;
import com.pedropathing.paths.PathConstraints;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.HardwareMap;

import org.firstinspires.ftc.teamcode.DriveConfig;

public class Constants {
    // Configuración de nombres de los motores para la Driver Station:
    public static String leftFrontMotorName  = "frontleft";
    public static String leftRearMotorName   = "backleft";
    public static String rightFrontMotorName = "frontright";
    public static String rightRearMotorName  = "backright";

    // Nombres para Odometría (REV Through Bore Encoders en el Expansion Hub)
    public static String forwardEncoderName = "encoderForward"; // Puerto 4
    public static String strafeEncoderName  = "encoderStrafe";  // Puerto 3

    // Nombres para Tank Drive (2 motores)
    public static String leftMotorName       = "leftMotor";
    public static String rightMotorName      = "rightMotor";

    public static FollowerConstants followerConstants = new FollowerConstants();

    public static PathConstraints pathConstraints = new PathConstraints(0.99, 100, 1.2, 0.85);

    public static Follower createFollower(HardwareMap hardwareMap) {
        // Configuración del chasis Mecanum de 4 motores
        MecanumConstants mecanumConstants = new MecanumConstants();
        mecanumConstants.leftFrontMotorName  = leftFrontMotorName;
        mecanumConstants.leftRearMotorName   = leftRearMotorName;
        mecanumConstants.rightFrontMotorName = rightFrontMotorName;
        mecanumConstants.rightRearMotorName  = rightRearMotorName;

        // Direcciones compartidas con los TeleOps: se calibran en DriveConfig.java
        mecanumConstants.leftFrontMotorDirection  = DriveConfig.FRONT_LEFT_DIRECTION;
        mecanumConstants.leftRearMotorDirection   = DriveConfig.BACK_LEFT_DIRECTION;
        mecanumConstants.rightFrontMotorDirection = DriveConfig.FRONT_RIGHT_DIRECTION;
        mecanumConstants.rightRearMotorDirection  = DriveConfig.BACK_RIGHT_DIRECTION;
        mecanumConstants.xVelocity                = 78.0231308206286;
        mecanumConstants.yVelocity                = 74.69035987875951;

        // Configuración de desaceleración sin potencia ajustada para evitar sobrepasos
        followerConstants.forwardZeroPowerAcceleration = -42.5;
        followerConstants.lateralZeroPowerAcceleration = -50.0;
        followerConstants.headingPIDFCoefficients(new com.pedropathing.control.PIDFCoefficients(1.8, 0, 0.03, 0));
        followerConstants.translationalPIDFCoefficients(new com.pedropathing.control.PIDFCoefficients(0.2, 0, 0.015, 0));
        followerConstants.holdPointTranslationalScaling = 0.35;
        followerConstants.holdPointHeadingScaling       = 0.35;
        followerConstants.centripetalScaling             = 0.0008;

        // Configuración de la Odometría (2 REV Through Bore Encoders + IMU)
        TwoWheelConstants twoWheelConstants = new TwoWheelConstants();
        twoWheelConstants.forwardEncoder_HardwareMapName = forwardEncoderName; // encoderForward
        twoWheelConstants.strafeEncoder_HardwareMapName  = strafeEncoderName;  // encoderStrafe
        twoWheelConstants.IMU_HardwareMapName            = "imu";

        // Multiplicadores calibrados con máxima precisión para REV Through Bore
        twoWheelConstants.forwardTicksToInches = 0.001003435377220134;
        twoWheelConstants.strafeTicksToInches  = 0.0009926248541921533;

        // Invertimos la dirección de forward; cambiamos strafe a FORWARD para corregir retroalimentación positiva
        twoWheelConstants.forwardEncoderDirection = Encoder.REVERSE;
        twoWheelConstants.strafeEncoderDirection  = Encoder.FORWARD;

        // Offsets físicos de las Ruedas de Odometría desde el centro del robot (en pulgadas):
        // (0.0 por defecto para evitar desviaciones calculadas incorrectamente)
        twoWheelConstants.forwardPodY = 0.0; // Distancia lateral del encoder forward al centro
        twoWheelConstants.strafePodX  = 0.0; // Distancia longitudinal del encoder strafe al centro

        // Orientación del Control Hub (Vertical en la espalda del robot, Logo mirando hacia ATRÁS, USB hacia ARRIBA)
        twoWheelConstants.IMU_Orientation = DriveConfig.hubOrientation(); // definido en DriveConfig

        return new FollowerBuilder(followerConstants, hardwareMap)
                .mecanumDrivetrain(mecanumConstants) // Configura el robot para 4 motores Mecanum
                .twoWheelLocalizer(twoWheelConstants) // <--- Localizador de Odometría (TwoWheelLocalizer)
                .pathConstraints(pathConstraints)
                .build();
    }
}
