package org.firstinspires.ftc.teamcode;

import com.qualcomm.robotcore.hardware.HardwareMap;
import org.firstinspires.ftc.robotcore.external.hardware.camera.WebcamName;
import org.firstinspires.ftc.vision.VisionPortal;
import org.firstinspires.ftc.vision.apriltag.AprilTagDetection;
import org.firstinspires.ftc.vision.apriltag.AprilTagProcessor;

import java.util.List;

/**
 * Clase de Visión para Detección de AprilTags y Cálculo de Tiro (BioBuzz).
 * Se utiliza tanto en TeleOp como en Autónomo.
 */
public class AprilTagShooterVision {

    private VisionPortal visionPortal;
    private AprilTagProcessor aprilTagProcessor;
    private String webcamName;

    // Coeficientes de la curva de potencia según la distancia en pulgadas.
    // Fórmula: Potencia = A * d^2 + B * d + C
    private double powerCoeffA = 0.00005; // Corrección por resistencia de aire a larga distancia
    private double powerCoeffB = 0.00600; // Incremento proporcional lineal
    private double powerCoeffC = 0.30000; // Potencia base requerida a distancia mínima

    // Ganancia Proporcional (Kp) para girar y alinearse horizontalmente al AprilTag
    private double headingKp = 0.025;

    // Margen de tolerancia angular en grados (ejemplo: +-1.5°)
    private double angleToleranceDegrees = 1.5;

    public AprilTagShooterVision() {
        this("Webcam 1");
    }

    public AprilTagShooterVision(String webcamName) {
        this.webcamName = webcamName;
    }

    /**
     * Inicializa la webcam y el procesador de AprilTags.
     * Llamar en el init() del OpMode.
     */
    public void init(HardwareMap hardwareMap) {
        aprilTagProcessor = new AprilTagProcessor.Builder()
                .build();

        VisionPortal.Builder builder = new VisionPortal.Builder();
        builder.setCamera(hardwareMap.get(WebcamName.class, webcamName));
        builder.addProcessor(aprilTagProcessor);

        visionPortal = builder.build();
    }

    /**
     * Retorna todas las detecciones visibles en el fotograma actual.
     */
    public List<AprilTagDetection> getDetections() {
        if (aprilTagProcessor == null) return null;
        return aprilTagProcessor.getDetections();
    }

    /**
     * Busca la detección correspondiente a un AprilTag por su ID específico.
     */
    public AprilTagDetection getDetectionById(int targetId) {
        List<AprilTagDetection> detections = getDetections();
        if (detections == null) return null;

        for (AprilTagDetection detection : detections) {
            if (detection.id == targetId && detection.ftcPose != null) {
                return detection;
            }
        }
        return null;
    }

    /**
     * Retorna el AprilTag más cercano detectado en el campo.
     */
    public AprilTagDetection getClosestDetection() {
        List<AprilTagDetection> detections = getDetections();
        if (detections == null || detections.isEmpty()) return null;

        AprilTagDetection closest = null;
        double minRange = Double.MAX_VALUE;

        for (AprilTagDetection detection : detections) {
            if (detection.ftcPose != null && detection.ftcPose.range < minRange) {
                minRange = detection.ftcPose.range;
                closest = detection;
            }
        }
        return closest;
    }

    /**
     * Calcula la distancia estimada (en pulgadas) desde la cámara hasta el AprilTag.
     */
    public double getDistanceInches(AprilTagDetection detection) {
        if (detection == null || detection.ftcPose == null) return -1;
        return detection.ftcPose.range;
    }

    /**
     * Calcula el error de ángulo horizontal (bearing) en grados.
     * Convención del SDK de FTC (ftcPose.bearing):
     * Valor positivo = El objetivo está a la IZQUIERDA.
     * Valor negativo = El objetivo está a la DERECHA.
     */
    public double getBearingDegrees(AprilTagDetection detection) {
        if (detection == null || detection.ftcPose == null) return 0;
        return detection.ftcPose.bearing;
    }

    /**
     * Calcula la potencia requerida para el motor del lanzador (de 0.0 a 1.0)
     * basándose en la distancia calculada al objetivo.
     */
    public double calculateShooterPower(double distanceInches) {
        if (distanceInches <= 0) return 0.0;

        // Potencia = A * d^2 + B * d + C
        double power = powerCoeffA * Math.pow(distanceInches, 2) + powerCoeffB * distanceInches + powerCoeffC;

        // Limita la potencia entre 0% y 100% (0.0 a 1.0)
        return Math.max(0.0, Math.min(1.0, power));
    }

    /**
     * Calcula la potencia de rotación (-0.8 a 0.8) para centrar el robot con el AprilTag.
     * Usa la misma convención que gamepad.right_stick_x: positivo = girar a la derecha.
     * Como un bearing positivo significa que el tag está a la izquierda, se invierte el signo.
     */
    public double calculateTurnPower(double bearingDegrees) {
        if (Math.abs(bearingDegrees) <= angleToleranceDegrees) {
            return 0.0; // Ya está alineado dentro de la tolerancia
        }
        double turnPower = -bearingDegrees * headingKp;
        return Math.max(-0.8, Math.min(0.8, turnPower));
    }

    /**
     * Verifica si el robot ya se encuentra centrado con el objetivo.
     */
    public boolean isTargetAligned(AprilTagDetection detection) {
        if (detection == null || detection.ftcPose == null) return false;
        return Math.abs(detection.ftcPose.bearing) <= angleToleranceDegrees;
    }

    /**
     * Calibra la fórmula de potencia del lanzador según las pruebas físicas.
     */
    public void setShooterCalibration(double coeffA, double coeffB, double coeffC) {
        this.powerCoeffA = coeffA;
        this.powerCoeffB = coeffB;
        this.powerCoeffC = coeffC;
    }

    /**
     * Ajusta la ganancia de alineación y la tolerancia en grados.
     */
    public void setAimingParameters(double kp, double toleranceDegrees) {
        this.headingKp = kp;
        this.angleToleranceDegrees = toleranceDegrees;
    }

    /**
     * Cierra la transmisión de la cámara para liberar recursos.
     */
    public void close() {
        if (visionPortal != null) {
            visionPortal.close();
        }
    }
}