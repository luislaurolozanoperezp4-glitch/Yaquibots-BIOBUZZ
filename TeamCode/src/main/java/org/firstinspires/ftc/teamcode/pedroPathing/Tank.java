package org.firstinspires.ftc.teamcode.pedroPathing;

import com.pedropathing.drivetrain.Drivetrain;
import com.pedropathing.math.Vector;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.VoltageSensor;

import java.util.Arrays;
import java.util.List;

/**
 * Una implementación simplificada de Tank Drive (2 motores) para Pedro Pathing.
 * Nota: Pedro Pathing está diseñado para robots omnidireccionales, por lo que
 * los movimientos laterales (strafe) no funcionarán con este hardware.
 */
public class Tank extends Drivetrain {
    private final DcMotorEx leftMotor;
    private final DcMotorEx rightMotor;
    private final List<DcMotorEx> motors;
    private final VoltageSensor voltageSensor;
    private double motorCachingThreshold = 0.01;
    private double lastLeftPower = 0;
    private double lastRightPower = 0;

    public Tank(HardwareMap hardwareMap) {
        leftMotor = hardwareMap.get(DcMotorEx.class, Constants.leftMotorName);
        rightMotor = hardwareMap.get(DcMotorEx.class, Constants.rightMotorName);
        motors = Arrays.asList(leftMotor, rightMotor);
        voltageSensor = hardwareMap.voltageSensor.iterator().next();

        // El campo heredado maxPowerScaling vale 0.0 por defecto; sin esto el robot no se movería.
        maxPowerScaling = 1.0;

        leftMotor.setDirection(DcMotorSimple.Direction.REVERSE);
        rightMotor.setDirection(DcMotorSimple.Direction.FORWARD);
        
        setMotorsToFloat();
    }

    @Override
    public double[] calculateDrive(Vector correctivePower, Vector headingPower, Vector pathingPower, double robotHeading) {
        // Pedro Pathing entrega los vectores en coordenadas del CAMPO. Para un tank drive
        // proyectamos cada vector sobre la dirección hacia adelante del robot
        // (cos(heading), sin(heading)) y descartamos la componente lateral.
        double cosH = Math.cos(robotHeading);
        double sinH = Math.sin(robotHeading);

        double forward = (pathingPower.getXComponent() + correctivePower.getXComponent()) * cosH
                + (pathingPower.getYComponent() + correctivePower.getYComponent()) * sinH;

        // El signo del giro está codificado en la DIRECCIÓN de headingPower (no en su magnitud,
        // que siempre es >= 0). Igual que en Mecanum: izquierda = -heading, derecha = +heading.
        double turn = headingPower.getXComponent() * cosH + headingPower.getYComponent() * sinH;

        double left = forward - turn;
        double right = forward + turn;

        // Normalizar para no exceder la potencia máxima
        double max = Math.max(Math.abs(left), Math.abs(right));
        if (max > maxPowerScaling && max > 0) {
            left = left / max * maxPowerScaling;
            right = right / max * maxPowerScaling;
        }

        // Pedro Pathing espera 4 potencias, aunque solo usemos 2
        return new double[]{left, left, right, right};
    }

    @Override
    public void updateConstants() {
        // Aquí podrías actualizar direcciones si fuera necesario
    }

    @Override
    public void breakFollowing() {
        for (DcMotorEx motor : motors) motor.setPower(0);
        setMotorsToFloat();
    }

    @Override
    public void runDrive(double[] powers) {
        // Usamos powers[0] para izquierda y powers[2] para derecha (siguiendo el orden de Mecanum)
        if (Math.abs(lastLeftPower - powers[0]) > motorCachingThreshold) {
            leftMotor.setPower(powers[0]);
            lastLeftPower = powers[0];
        }
        if (Math.abs(lastRightPower - powers[2]) > motorCachingThreshold) {
            rightMotor.setPower(powers[2]);
            lastRightPower = powers[2];
        }
    }

    @Override
    public void startTeleopDrive() {
        setMotorsToBrake();
    }

    @Override
    public void startTeleopDrive(boolean brake) {
        if (brake) setMotorsToBrake(); else setMotorsToFloat();
    }

    private void setMotorsToBrake() {
        for (DcMotorEx motor : motors) motor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
    }

    private void setMotorsToFloat() {
        for (DcMotorEx motor : motors) motor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);
    }

    @Override
    public double xVelocity() { return 50; } // Valor aproximado

    @Override
    public double yVelocity() { return 0; } // No puede moverse lateralmente

    @Override
    public void setXVelocity(double v) {}
    @Override
    public void setYVelocity(double v) {}

    @Override
    public double getVoltage() { return voltageSensor.getVoltage(); }

    @Override
    public String debugString() {
        return "Tank{" +
                "leftMotor=" + leftMotor +
                ", rightMotor=" + rightMotor +
                '}';
    }
}
