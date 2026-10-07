package org.firstinspires.ftc.teamcode.Teleop;

import android.graphics.Color;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DistanceSensor;
import com.qualcomm.robotcore.hardware.NormalizedRGBA;
import com.qualcomm.robotcore.hardware.PIDFCoefficients;

import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
import org.firstinspires.ftc.teamcode.Init.Robot;

@TeleOp
public class TLOP extends LinearOpMode {

    // ================= CALIBRAR: LANZADOR =================
    public static double PID_P = 10.0; // Subir hasta corregir error rápido sin oscilar
    public static double PID_I = 0.0;  // Dejarlo en 0 a menos que veas error residual constante
    public static double PID_D = 0.0;  // Subir solo si oscila al recuperar velocidad tras disparar
    public static double PID_F = 12.0; // Subir primero esto: entre más alto, menos corrige el PID

    // ================= CALIBRAR: VELOCIDADES (tiro pegado a la pared) =================
    // El robot siempre dispara pegado a la pared. Estos valores son un punto de partida.
    public static double VELOCITY_RED_BLUE = 2200.0; // CAMBIAR
    public static double VELOCITY_YELLOW   = 1750.0; // CAMBIAR

    // CAMBIAR: velocidad máxima de tu motor en ticks/seg.
    // goBILDA serie 5000 (Yellow Jacket): el encoder está en el motor ANTES de la caja
    // (28 ticks por vuelta del motor), así que el máximo es ~2800 ticks/seg SIN IMPORTAR
    // la reducción (6000 RPM × 28 / 60). En la práctica con batería normal llega a ~2500-2600.
    // Mantén el objetivo abajo de ~2300 para que recupere rápido entre tiros.
    public static double MAX_MOTOR_VELOCITY = 2800.0;
    // PID_F ≈ 32767 / 2800 ≈ 11.7, por eso 12 está bien. Recalcúlalo si cambias el máximo.

    public static double TUNE_STEP = 25.0; // Cuánto sube/baja cada toque del dpad

    // ================= CALIBRAR: SENSOR DE COLOR =================
    // CAMBIAR: ganancia. Para detectar de más lejos hay que subirla (prueba 30-60).
    // Con la pelota a la distancia MÁS LEJANA que quieras, el "Brillo" debe quedar
    // arriba de MIN_BRIGHTNESS. Con la pelota PEGADA, ningún canal debe llegar a 1.000.
    public static float SENSOR_GAIN = 40f;

    // CAMBIAR: brillo mínimo (el canal más alto de RGB) para considerar que hay pelota.
    // Mira "Brillo" SIN pelota y ponlo un poco arriba. Este filtro es el que más
    // importa a distancia, porque el filtro de distancia del sensor deja de ser confiable.
    public static double MIN_BRIGHTNESS = 0.08;

    // CAMBIAR: saturación mínima. A distancia la saturación baja, por eso está más baja
    // que antes. Si sin pelota te detecta colores, súbela un poco.
    public static double MIN_SATURATION = 0.15;

    // CAMBIAR: rangos de hue (anota el "H" de cada pelota a la distancia que usarás).
    // OJO: en el REV Color Sensor V3 el amarillo suele salir entre 60 y 100, más alto
    // de lo "teórico", porque el canal verde es más sensible. Por eso se amplió el rango.
    public static double RED_HUE_MAX      = 30;
    public static double RED_HUE_WRAP_MIN = 340;
    public static double YELLOW_HUE_MIN   = 35;
    public static double YELLOW_HUE_MAX   = 100;
    public static double BLUE_HUE_MIN     = 170;
    public static double BLUE_HUE_MAX     = 260;

    // CAMBIAR: detección extra de amarillo por proporciones (funciona aunque el hue falle).
    // Amarillo = rojo y verde parecidos, azul bajo. Mira "R/G" y "B/max" con la pelota amarilla:
    //  - YELLOW_MIN_RG: pon un poco MENOS que el R/G que ves con amarillo (y más que con rojo).
    //  - YELLOW_MAX_B:  pon un poco MÁS que el B/max que ves con amarillo.
    public static double YELLOW_MIN_RG = 0.55;
    public static double YELLOW_MAX_B  = 0.65;

    // CAMBIAR: el filtro de distancia del V3 solo sirve bien hasta ~5-6 cm.
    // Si quieres detectar más lejos, ponlo en false y confía en MIN_BRIGHTNESS.
    public static boolean USE_DISTANCE = true;
    public static double MAX_DISTANCE_CM = 6.0;

    private final float[] hsv = new float[3];

    // Siempre arranca en amarillo. Solo cambia cuando el sensor ve otro color,
    // y se queda así hasta que vuelva a ver amarillo.
    private String lastColor = "YELLOW";

    // Modo pared y botones (para detectar un solo toque y no uno por ciclo)
    private boolean prevDpadUp = false;
    private boolean prevDpadDown = false;

    @Override
    public void runOpMode() {
        Robot robot = new Robot(hardwareMap, telemetry);

        PIDFCoefficients pidf = new PIDFCoefficients(PID_P, PID_I, PID_D, PID_F);
        robot.outtake.setPIDFCoefficients(DcMotor.RunMode.RUN_USING_ENCODER, pidf);

        // robot.colorSensor debe ser NormalizedColorSensor (o RevColorSensorV3) en Robot.
        robot.colorSensor.setGain(SENSOR_GAIN);

        waitForStart();

        while (!isStopRequested() && opModeIsActive()) {
            double speed = 1;

            robot.chassis.move2(
                    gamepad1.left_stick_y * speed,
                    gamepad1.left_stick_x * speed,
                    gamepad1.right_stick_x * speed
            );

            if (gamepad1.a) {
                robot.intake.setPower(0.8);
            } else if (gamepad1.b) {
                robot.intake.setPower(-0.8);
            } else {
                robot.intake.setPower(0);
            }

            // ---- Cambio de velocidad ----
            // Rojo o azul -> cambia a velocidad rojo/azul y SE QUEDA así.
            // Amarillo    -> regresa a velocidad amarillo y se queda así.
            // UNKNOWN     -> no cambia nada (mantiene la última velocidad).
            String detected = detectColor(robot);
            if (detected.equals("RED") || detected.equals("BLUE")) {
                lastColor = "RED_BLUE";
            } else if (detected.equals("YELLOW")) {
                lastColor = "YELLOW";
            }

            // ---- Ajuste en vivo con dpad (cambia la velocidad del color que se está usando) ----
            double delta = 0;
            if (gamepad1.dpad_up && !prevDpadUp) delta = TUNE_STEP;
            if (gamepad1.dpad_down && !prevDpadDown) delta = -TUNE_STEP;
            if (delta != 0) {
                if (lastColor.equals("YELLOW")) {
                    VELOCITY_YELLOW = clampVel(VELOCITY_YELLOW + delta);
                } else {
                    VELOCITY_RED_BLUE = clampVel(VELOCITY_RED_BLUE + delta);
                }
            }
            prevDpadUp = gamepad1.dpad_up;
            prevDpadDown = gamepad1.dpad_down;

            double targetVelocity = clampVel(velocityForColor(lastColor));
            robot.outtake.setVelocity(targetVelocity);

            telemetry.addData("Vel rojo/azul", VELOCITY_RED_BLUE);
            telemetry.addData("Vel amarillo", VELOCITY_YELLOW);
            telemetry.addData("Color detectado ahora", detected);
            telemetry.addData("Color usado", lastColor);
            telemetry.addData("Vel objetivo", targetVelocity);
            telemetry.addData("Vel actual", robot.outtake.getVelocity());
            telemetry.update();
        }
    }

    private String detectColor(Robot robot) {
        NormalizedRGBA c = robot.colorSensor.getNormalizedColors();

        // Brillo = el canal más fuerte. A distancia todo se ve más oscuro.
        float max = Math.max(c.red, Math.max(c.green, c.blue));

        // MEJORA: antes se usaba c.toColor(), que redondea a 0-255 y con poca luz
        // (pelota lejos) el hue salía casi aleatorio. Ahora se escala el canal más
        // fuerte a 255 antes de calcular HSV, así el hue es estable aunque esté oscuro.
        int r = 0, g = 0, b = 0;
        if (max > 0) {
            r = Math.round(c.red   / max * 255);
            g = Math.round(c.green / max * 255);
            b = Math.round(c.blue  / max * 255);
        }
        Color.RGBToHSV(r, g, b, hsv);
        float hue = hsv[0];
        float saturation = hsv[1];

        // Proporciones para la detección extra de amarillo
        double rg = (c.green > 0) ? Math.min(c.red, c.green) / Math.max(c.red, c.green) : 0;
        double bRatio = (max > 0) ? c.blue / max : 1;

        // ---- Telemetría para calibrar ----
        telemetry.addData("RGB", "%.3f  %.3f  %.3f", c.red, c.green, c.blue);
        telemetry.addData("Brillo", "%.3f", max);
        telemetry.addData("H  S", "%.0f  %.2f", hue, saturation);
        telemetry.addData("R/G  B/max", "%.2f  %.2f", rg, bRatio);

        // ---- Filtro por distancia (solo cerca) ----
        if (USE_DISTANCE && robot.colorSensor instanceof DistanceSensor) {
            double dist = ((DistanceSensor) robot.colorSensor).getDistance(DistanceUnit.CM);
            telemetry.addData("Distancia cm", "%.1f", dist);
            if (dist > MAX_DISTANCE_CM) return "UNKNOWN";
        }

        // ---- Filtro por brillo: si está muy oscuro, no hay pelota ----
        if (max < MIN_BRIGHTNESS) return "UNKNOWN";

        // ---- Amarillo por proporciones (se revisa primero para que no lo confunda con rojo) ----
        if (rg >= YELLOW_MIN_RG && bRatio <= YELLOW_MAX_B) return "YELLOW";

        // ---- Filtro por saturación ----
        if (saturation < MIN_SATURATION) return "UNKNOWN";

        // ---- Clasificación por hue ----
        if (hue >= YELLOW_HUE_MIN && hue <= YELLOW_HUE_MAX) return "YELLOW";
        if (hue <= RED_HUE_MAX || hue >= RED_HUE_WRAP_MIN) return "RED";
        if (hue >= BLUE_HUE_MIN && hue <= BLUE_HUE_MAX) return "BLUE";
        return "UNKNOWN";
    }

    private double velocityForColor(String color) {
        switch (color) {
            case "RED_BLUE":
                return VELOCITY_RED_BLUE;
            default: // "YELLOW"
                return VELOCITY_YELLOW;
        }
    }

    // Evita pedir más velocidad de la que el motor puede dar (o valores negativos)
    private double clampVel(double v) {
        return Math.max(0, Math.min(v, MAX_MOTOR_VELOCITY));
    }

}