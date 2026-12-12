package org.firstinspires.ftc.teamcode;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.Gamepad;
import com.qualcomm.robotcore.hardware.IMU;

import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;

/**
 * Base de "Black Solo" (todo en Gamepad 1) y "Black Dual" (mecanismos en Gamepad 2).
 *
 * Gamepad 1 (chasis): sticks; L1 = precisión (30%); Y = field-centric on/off; DPAD ARRIBA = reset del norte
 * Mecanismos (Gamepad 1 o 2):
 *   A = shooter on/off, DPAD IZQ/DER = potencia del shooter -/+ 5 %
 *   Gatillo Der/Izq = intake tragar/expulsar
 *   Palo: X + B juntos lo habilitan (en la mitad del recorrido); luego B sube, X baja, soltar = se queda
 *         (en Black Solo, DPAD ARRIBA es del chasis; el palo usa X/B, así que no chocan)
 */
public abstract class BlackPractice extends LinearOpMode {

    private static final double STICK_DEADZONE = 0.06;
    private static final double PRECISION_SPEED = 0.30;
    private static final int SHOOTER_STEP_PERCENT = 5;

    /** Recorrido del palo por segundo (fracción del total). Recorrido completo ~10 s. */
    private static final double SHOVEL_JOG_RATE = 0.10;
    private static final double SHOVEL_START_POSITION = 0.50;

    protected abstract boolean dual();

    private static double shape(double input) {
        double magnitude = Math.max(0.0, (Math.abs(input) - STICK_DEADZONE) / (1.0 - STICK_DEADZONE));
        double curved = 0.4 * magnitude + 0.6 * magnitude * magnitude * magnitude;
        return Math.copySign(curved, input);
    }

    private DcMotor mechanism(String name) {
        DcMotor m = hardwareMap.get(DcMotor.class, name);
        m.setDirection(DcMotor.Direction.FORWARD);
        m.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        m.setPower(0);
        return m;
    }

    @Override
    public void runOpMode() {
        DcMotor[] drive = DriveConfig.initMecanum(hardwareMap);
        DcMotor intake  = mechanism("intake");
        DcMotor shooter = mechanism("shooter");
        PaloServos shovel = new PaloServos(hardwareMap);

        IMU imu = hardwareMap.get(IMU.class, "imu");
        boolean imuReady = imu.initialize(new IMU.Parameters(DriveConfig.hubOrientation()));

        Gamepad operator = dual() ? gamepad2 : gamepad1;
        boolean fieldCentric = imuReady;
        boolean shooterOn = false;
        int shooterPowerPercent = 100;

        telemetry.addLine("Pon el robot mirando hacia el frente del campo antes de START.");
        telemetry.addData("Manejo", imuReady ? "Field-centric listo" : "Robot-centric (IMU no lista)");
        telemetry.addData("Mecanismos", dual() ? "Gamepad 2" : "Gamepad 1");
        telemetry.addData("Palo", shovel.status());
        telemetry.update();

        waitForStart();
        if (isStopRequested()) return;

        if (imuReady) imu.resetYaw();

        boolean previousY = gamepad1.y;
        boolean previousUp = gamepad1.dpad_up;
        boolean previousA = operator.a;
        boolean previousLeft = operator.dpad_left;
        boolean previousRight = operator.dpad_right;
        boolean shovelEnabled = false;
        boolean shovelButtonsReleased = false;
        boolean enableReady = false;
        double shovelPosition = SHOVEL_START_POSITION;
        long lastLoop = System.nanoTime();

        try {
            while (opModeIsActive()) {
                long now = System.nanoTime();
                // Limita el avance tras un ciclo lento para que el palo no salte.
                double dt = Math.min((now - lastLoop) / 1_000_000_000.0, 0.05);
                lastLoop = now;

                boolean yPressed = gamepad1.y;
                boolean upPressed = gamepad1.dpad_up;
                boolean aPressed = operator.a;
                boolean leftPressed = operator.dpad_left;
                boolean rightPressed = operator.dpad_right;

                if (imuReady && yPressed && !previousY) fieldCentric = !fieldCentric;
                if (imuReady && upPressed && !previousUp) imu.resetYaw();
                if (aPressed && !previousA) shooterOn = !shooterOn;
                if (leftPressed && !previousLeft && !rightPressed) {
                    shooterPowerPercent = Math.max(0, shooterPowerPercent - SHOOTER_STEP_PERCENT);
                }
                if (rightPressed && !previousRight && !leftPressed) {
                    shooterPowerPercent = Math.min(100, shooterPowerPercent + SHOOTER_STEP_PERCENT);
                }
                previousY = yPressed;
                previousUp = upPressed;
                previousA = aPressed;
                previousLeft = leftPressed;
                previousRight = rightPressed;

                // ---------- PALO: gesto X+B nuevo después de START ----------
                boolean xPressed = operator.x;
                boolean bPressed = operator.b;
                if (!xPressed && !bPressed) {
                    enableReady = true;
                    shovelButtonsReleased = true;
                }
                if (!shovelEnabled && enableReady && xPressed && bPressed) {
                    shovelEnabled = true;
                    shovelButtonsReleased = false;
                }
                if (shovelEnabled) {
                    if (shovelButtonsReleased && xPressed != bPressed) {
                        double direction = bPressed ? 1.0 : -1.0;
                        shovelPosition = Math.max(0.0, Math.min(1.0,
                                shovelPosition + direction * SHOVEL_JOG_RATE * dt));
                    }
                    shovel.set(shovelPosition);   // cada servo a su posición espejo calibrada
                }

                // ---------- CHASIS field-centric / robot-centric ----------
                double x = shape(gamepad1.left_stick_x);
                double y = shape(-gamepad1.left_stick_y);
                double turn = shape(gamepad1.right_stick_x);

                double heading = 0.0;
                if (fieldCentric) {
                    heading = imu.getRobotYawPitchRollAngles().getYaw(AngleUnit.RADIANS);
                    if (!Double.isFinite(heading)) {
                        fieldCentric = false;
                        heading = 0.0;
                    }
                }
                double side = x * Math.cos(heading) + y * Math.sin(heading);
                double forward = y * Math.cos(heading) - x * Math.sin(heading);
                DriveConfig.driveMecanum(drive, forward, side, turn,
                        gamepad1.left_bumper ? PRECISION_SPEED : 1.0);

                shooter.setPower(shooterOn ? shooterPowerPercent / 100.0 : 0.0);
                intake.setPower(operator.right_trigger - operator.left_trigger);

                telemetry.addData("Manejo", fieldCentric ? "Field-centric" : "Robot-centric");
                telemetry.addData("Shooter", "%s  %d%%", shooterOn ? "ON" : "OFF", shooterPowerPercent);
                if (shovelEnabled) {
                    telemetry.addData("Palo", "%.0f%% del recorrido", shovelPosition * 100);
                    telemetry.addLine("B sube | X baja | soltar = se queda");
                } else {
                    telemetry.addLine("Palo inactivo | X + B lo habilita a la mitad");
                }
                telemetry.update();
                idle();
            }
        } finally {
            DriveConfig.stop(drive);
            intake.setPower(0);
            shooter.setPower(0);
        }
    }
}
