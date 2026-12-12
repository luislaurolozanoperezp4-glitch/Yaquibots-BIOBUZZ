package org.firstinspires.ftc.teamcode;

import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.hardware.ServoImplEx;

/**
 * Los dos servos del "palo" ("right" y "left") como UN solo mecanismo.
 *
 * Los servos están montados en ESPEJO (calibración de PrincipalA / Black Servo Calibration):
 *   ARRIBA: right = 0.0000, left = 1.0000
 *   ABAJO : right = 0.7306, left = 0.2777
 * Por eso NUNCA se les manda la misma posición: con el travesaño puesto, pelearían entre sí.
 * Aquí se maneja una sola posición del mecanismo, t = 0.0 (ABAJO) ... 1.0 (ARRIBA), y cada servo
 * recibe su propio valor entre sus dos puntos calibrados. Tampoco puede salirse de ese rango.
 *
 * Los servos NO se energizan en INIT ni al dar START: solo con la primera orden del piloto
 * (regla G403 / evita que el palo salte al iniciar).
 *
 * Si recalibras con "Black Servo Calibration", cambia solo las 4 constantes de abajo.
 */
public class PaloServos {

    public static final double RIGHT_DOWN = 0.7306;
    public static final double LEFT_DOWN  = 0.2777;
    public static final double RIGHT_UP   = 0.0000;
    public static final double LEFT_UP    = 1.0000;

    private final Servo right;
    private final Servo left;
    private boolean energized = false;
    private double t = 0.0;

    public PaloServos(HardwareMap hw) {
        right = find(hw, "right", "Servo3", "servos", "servo");
        left  = find(hw, "left",  "Servo4", "servo2", "servos2");
        if (right != null) right.setDirection(Servo.Direction.FORWARD);
        if (left != null)  left.setDirection(Servo.Direction.FORWARD);
    }

    /** Posición del mecanismo: 0.0 = abajo, 1.0 = arriba. */
    public void set(double position) {
        t = Math.max(0.0, Math.min(1.0, position));
        if (!energized) {
            energized = true;
            if (right instanceof ServoImplEx) ((ServoImplEx) right).setPwmEnable();
            if (left instanceof ServoImplEx)  ((ServoImplEx) left).setPwmEnable();
        }
        if (right != null) right.setPosition(RIGHT_DOWN + (RIGHT_UP - RIGHT_DOWN) * t);
        if (left != null)  left.setPosition(LEFT_DOWN + (LEFT_UP - LEFT_DOWN) * t);
    }

    public void up()   { set(1.0); }
    public void down() { set(0.0); }

    public double get()          { return t; }
    public boolean isEnergized() { return energized; }
    public boolean hasRight()    { return right != null; }
    public boolean hasLeft()     { return left != null; }

    public String status() {
        if (right == null && left == null) return "NO DETECTADOS ('right'/'left')";
        if (right == null) return "FALTA 'right' (solo 'left')";
        if (left == null)  return "FALTA 'left' (solo 'right')";
        return "OK";
    }

    private static Servo find(HardwareMap hw, String... names) {
        for (String n : names) {
            try { return hw.get(Servo.class, n); } catch (Exception ignored) { }
        }
        return null;
    }
}
