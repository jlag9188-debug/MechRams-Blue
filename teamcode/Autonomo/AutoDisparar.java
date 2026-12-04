package org.firstinspires.ftc.teamcode.Autonomo;

import com.pedropathing.ftc.localization.localizers.PinpointLocalizer;
import com.pedropathing.geometry.Pose;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.PIDFCoefficients;
import com.qualcomm.robotcore.util.ElapsedTime;
import com.qualcomm.robotcore.util.Range;

import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.teamcode.Init.Robot;
import org.firstinspires.ftc.teamcode.pedroPathing.Constants;

/*
 * Autónomo: prende el flywheel a VELOCIDAD_DISPARO, espera SIEMPRE ESPERA_FLYWHEEL segundos,
 * dispara las pelotas UNA POR UNA (el intake espera a que el flywheel se recupere entre tiros),
 * APAGA intake y flywheel, y luego
 * va a la loading zone en 3 pasos (PASO1..PASO3, en pulgadas, medidos desde el robot).
 *
 * Usa la ODOMETRÍA (Pinpoint, configurado en pedroPathing/Constants.java) para:
 *   - medir cuánto se ha movido y detenerse en la distancia exacta (no depende de la batería),
 *   - mantener el ángulo para que no rote mientras se mueve de lado.
 * No usa el seguimiento de rutas de Pedro, así que funciona aunque aún no corran los tuners.
 */
@Autonomous(name = "AutoDisparar", group = "Autonomo")
public class AutoDisparar extends LinearOpMode {

    // ===== CALIBRAR: DISPARO =====
    public static double VELOCIDAD_DISPARO = 800.0;  // ticks/seg del flywheel
    // Intake LENTO para que las pelotas entren separadas y el flywheel se recupere entre tiros.
    // Positivo = hacia adentro (con negativo giraba al revés). 1.0 = máxima velocidad.
    // Si salen pelotas pegadas, bájalo (0.25). Si alguna se atora o no sale, súbelo (0.4).
    public static double INTAKE_ADENTRO = 0.6;
    public static double TIEMPO_INTAKE = 10.0;       // MÁXIMO de segundos disparando (termina antes si ya tiró todas)
    public static double ESPERA_FLYWHEEL = 4.0;      // segundos para que el flywheel llegue a velocidad

    // ===== DISPARO UNA POR UNA =====
    // El intake SOLO empuja cuando el flywheel está a velocidad. Cuando una pelota sale, el flywheel
    // baja de velocidad: el intake se detiene (y retrocede un poquito para despegar la siguiente
    // pelota del flywheel) hasta que se recupera. Así todas salen a la misma velocidad que la primera.
    public static int PELOTAS = 4;                   // al contar estos tiros, termina
    // ticks/seg: "listo" si vel >= objetivo - esto. Si el intake NUNCA empuja, súbelo (60).
    public static double MARGEN_LISTO = 40.0;
    public static double CAIDA_TIRO = 80.0;          // ticks/seg: si baja más que esto, salió una pelota
    public static double RETROCESO_POTENCIA = -0.3;  // intake hacia afuera tras cada tiro (0 = no retrocede)
    public static double RETROCESO_TIEMPO = 0.12;    // segundos que retrocede
    public static double ESPERA_ULTIMA = 0.5;        // segundos extra tras el último tiro antes de apagar

    // ===== CALIBRAR: RUTA A LA LOADING ZONE (3 pasos, uno después del otro) =====
    // Cada paso es cuánto se mueve DESDE donde terminó el paso anterior, en pulgadas,
    // visto desde el robot (hacia dónde mira su frente al empezar; no gira en toda la ruta):
    //   ADELANTE: + = hacia el frente del robot, - = hacia atrás
    //   IZQUIERDA: + = hacia la izquierda del robot, - = hacia la derecha
    // Para quitar un paso, pon sus dos valores en 0.
    // Ahora solo se mueve un poco a la izquierda para despegarse de la pared (LEAVE).
    // Ruta completa a la loading zone (no alcanzó el tiempo): 34 izq, 92 adelante, 8 izq.
    public static double PASO1_ADELANTE = 0.0,  PASO1_IZQUIERDA = 10.0;
    public static double PASO2_ADELANTE = 0.0,  PASO2_IZQUIERDA = 0.0;
    public static double PASO3_ADELANTE = 0.0,  PASO3_IZQUIERDA = 0.0;

    public static double POTENCIA_MAX = 0.5;         // potencia máxima al moverse
    public static double POTENCIA_MIN = 0.2;         // potencia mínima (para que no se quede corto)
    public static double KP_DISTANCIA = 0.05;        // frena al acercarse: potencia = KP * pulgadas que faltan
    public static double TOLERANCIA = 0.75;          // pulgadas: con esto ya llegó
    // Segundos por paso antes de rendirse y pasar al siguiente: TIEMPO_MAX_MOVER + pulgadas/15
    // (8" -> 3.5 s, 34" -> 4.3 s, 92" -> 8.1 s).
    public static double TIEMPO_MAX_MOVER = 2.0;
    // En la prueba, +potencia lateral en move2 fue a la izquierda. Si va al revés, cambia a -1.
    public static double SENTIDO_IZQUIERDA = 1.0;
    // En TLOP, stick hacia adelante = valor negativo, por eso -1. Si va hacia atrás, cambia a 1.
    public static double SENTIDO_ADELANTE = -1.0;

    // Mantener el ángulo (heading del Pinpoint)
    public static double KP_GIRO = 1.5;              // si en vez de corregir rota MÁS, ponlo negativo
    public static double MAX_GIRO = 0.3;

    // PIDF del flywheel. F = 11.75 es el valor que funcionó en la cancha.
    public static double PID_P = 10.0, PID_I = 0.0, PID_D = 0.0, PID_F = 11.75;

    private PinpointLocalizer odometria;
    private Pose inicio; // pose al empezar a moverse; todos los pasos se miden desde aquí

    @Override
    public void runOpMode() {
        Robot robot = new Robot(hardwareMap, telemetry); // ya configura intake, outtake y bulk reads
        robot.outtake.setPIDFCoefficients(DcMotor.RunMode.RUN_USING_ENCODER,
                new PIDFCoefficients(PID_P, PID_I, PID_D, PID_F));

        // Odometría con las medidas de Constants.java (pods, direcciones, "pinpoint" en I2C 1)
        odometria = new PinpointLocalizer(hardwareMap, Constants.localizerConstants, new Pose(0, 0, 0));

        while (opModeInInit()) {
            odometria.update();
            telemetry.addLine("Listo. NO muevas el robot hasta darle START.");
            telemetry.addData("Flywheel", "%.0f  (espera %.1f s)", VELOCIDAD_DISPARO, ESPERA_FLYWHEEL);
            telemetry.addData("Intake", "%.0f s a %.2f", TIEMPO_INTAKE, INTAKE_ADENTRO);
            telemetry.addData("Paso 1", "adelante %.1f, izquierda %.1f", PASO1_ADELANTE, PASO1_IZQUIERDA);
            telemetry.addData("Paso 2", "adelante %.1f, izquierda %.1f", PASO2_ADELANTE, PASO2_IZQUIERDA);
            telemetry.addData("Paso 3", "adelante %.1f, izquierda %.1f", PASO3_ADELANTE, PASO3_IZQUIERDA);
            mostrarPose();
            telemetry.update();
        }
        if (isStopRequested()) return;

        ElapsedTime timer = new ElapsedTime();

        // 1) Prender flywheel y esperar SIEMPRE ESPERA_FLYWHEEL segundos
        robot.outtake.setVelocity(VELOCIDAD_DISPARO);
        while (opModeIsActive() && timer.seconds() < ESPERA_FLYWHEEL) {
            mostrar(robot, "1/3 Subiendo flywheel", timer.seconds());
        }

        // 2) Disparar una por una: el intake solo empuja cuando el flywheel está a velocidad
        timer.reset();
        ElapsedTime retroceso = new ElapsedTime();
        ElapsedTime desdeUltimo = new ElapsedTime();
        int tiros = 0;
        boolean armado = false;      // true = flywheel a velocidad, esperando que salga una pelota
        boolean retrocediendo = false;
        while (opModeIsActive() && timer.seconds() < TIEMPO_INTAKE) {
            double vel = robot.outtake.getVelocity();

            if (tiros >= PELOTAS) {
                // Ya salieron todas: espera un momento y termina
                robot.intake.setPower(0);
                if (desdeUltimo.seconds() > ESPERA_ULTIMA) break;
            } else if (retrocediendo) {
                // Despega la siguiente pelota del flywheel para que se recupere más rápido
                robot.intake.setPower(RETROCESO_POTENCIA);
                if (retroceso.seconds() > RETROCESO_TIEMPO) retrocediendo = false;
            } else if (armado && vel < VELOCIDAD_DISPARO - CAIDA_TIRO) {
                // Bajó la velocidad: salió una pelota
                tiros++;
                armado = false;
                desdeUltimo.reset();
                if (RETROCESO_POTENCIA != 0) { retrocediendo = true; retroceso.reset(); }
                robot.intake.setPower(0);
            } else if (vel >= VELOCIDAD_DISPARO - MARGEN_LISTO) {
                // A velocidad: empuja la siguiente pelota
                armado = true;
                robot.intake.setPower(INTAKE_ADENTRO);
            } else if (!armado) {
                // Recuperándose: no empujar todavía
                robot.intake.setPower(0);
            }

            telemetry.addData("Tiros detectados", "%d / %d", tiros, PELOTAS);
            telemetry.addData("Intake", retrocediendo ? "retrocediendo" : (armado ? "EMPUJANDO" : "esperando flywheel"));
            mostrar(robot, "2/3 Disparando", timer.seconds());
        }

        // 3) Apagar intake y frenar el flywheel
        robot.intake.setPower(0);
        robot.outtake.setVelocity(0);

        // 4) Ir a la loading zone en 3 pasos, manteniendo el ángulo.
        //    Los objetivos se suman desde el INICIO, así el error de un paso no se acumula al siguiente.
        odometria.update();
        inicio = odometria.getPose();
        double[][] pasos = {
                {PASO1_ADELANTE, PASO1_IZQUIERDA},
                {PASO2_ADELANTE, PASO2_IZQUIERDA},
                {PASO3_ADELANTE, PASO3_IZQUIERDA},
        };
        double objAdelante = 0, objIzquierda = 0;
        String[] resultados = {"-", "-", "-"};
        for (int i = 0; i < pasos.length && opModeIsActive(); i++) {
            if (pasos[i][0] == 0 && pasos[i][1] == 0) { resultados[i] = "desactivado"; continue; }
            double desdeAdelante = objAdelante, desdeIzquierda = objIzquierda;
            objAdelante += pasos[i][0];
            objIzquierda += pasos[i][1];
            String error = irA(robot, i + 1, objAdelante, objIzquierda, desdeAdelante, desdeIzquierda);
            resultados[i] = (error == null) ? "OK" : error;
            // Si se le acabó el tiempo a un paso, SIGUE con el siguiente (no se detiene toda la ruta).
            // Solo se detiene si se fue al lado contrario, para no ir a donde no debe.
            if (error != null && (error.startsWith("SE FUE") || error.startsWith("FUE AL"))) break;
        }
        robot.chassis.stopChassis();

        // 5) Terminado: muestra cómo terminó cada paso
        robot.stopAll();
        while (opModeIsActive()) {
            odometria.update();
            telemetry.addData("Estado", "Terminado");
            telemetry.addData("Paso 1", resultados[0]);
            telemetry.addData("Paso 2", resultados[1]);
            telemetry.addData("Paso 3", resultados[2]);
            mostrarPose();
            telemetry.update();
        }
    }

    private void mostrar(Robot robot, String estado, double segundos) {
        odometria.update();
        telemetry.addData("Estado", estado);
        telemetry.addData("Tiempo", "%.1f s", segundos);
        telemetry.addData("Intake potencia", "%.2f", robot.intake.getPower());
        telemetry.addData("Flywheel vel actual / objetivo", "%.0f / %.0f",
                robot.outtake.getVelocity(), VELOCIDAD_DISPARO);
        mostrarPose();
        telemetry.update();
    }

    /**
     * Mueve el robot hasta (objAdelante, objIzquierda) pulgadas desde el inicio, sin girar.
     * Devuelve null si llegó, o un mensaje si tuvo que detenerse.
     */
    private String irA(Robot robot, int paso, double objAdelante, double objIzquierda,
                       double desdeAdelante, double desdeIzquierda) {
        double h0 = inicio.getHeading();
        ElapsedTime timer = new ElapsedTime();

        while (opModeIsActive()) {
            odometria.update();
            Pose p = odometria.getPose();

            // Cuánto se ha movido desde el inicio, visto desde el robot (pulgadas)
            double dx = p.getX() - inicio.getX();
            double dy = p.getY() - inicio.getY();
            double avanceAdelante = dx * Math.cos(h0) + dy * Math.sin(h0);
            double avanceIzquierda = -dx * Math.sin(h0) + dy * Math.cos(h0);

            double faltaAdelante = objAdelante - avanceAdelante;
            double faltaIzquierda = objIzquierda - avanceIzquierda;
            double faltaTotal = Math.hypot(faltaAdelante, faltaIzquierda);

            if (faltaTotal <= TOLERANCIA) return null;
            if (vaAlReves(objIzquierda - desdeIzquierda, avanceIzquierda - desdeIzquierda)) {
                return "SE FUE AL LADO CONTRARIO: cambia SENTIDO_IZQUIERDA";
            }
            if (vaAlReves(objAdelante - desdeAdelante, avanceAdelante - desdeAdelante)) {
                return "FUE AL REVÉS (adelante/atrás): cambia SENTIDO_ADELANTE";
            }
            // Tiempo máximo según el largo del paso (92" necesita más tiempo que 8")
            double largoPaso = Math.hypot(objAdelante - desdeAdelante, objIzquierda - desdeIzquierda);
            double tiempoMax = TIEMPO_MAX_MOVER + largoPaso / 15.0;
            if (timer.seconds() > tiempoMax) {
                return String.format("Tiempo máximo, le faltaron %.1f in", faltaTotal);
            }

            // Frena al acercarse; la potencia se reparte según lo que falta en cada eje
            double potencia = Range.clip(KP_DISTANCIA * faltaTotal, POTENCIA_MIN, POTENCIA_MAX);
            double potAdelante = potencia * faltaAdelante / faltaTotal;
            double potIzquierda = potencia * faltaIzquierda / faltaTotal;

            double errorGiro = AngleUnit.normalizeRadians(p.getHeading() - h0);
            double giro = Range.clip(KP_GIRO * errorGiro, -MAX_GIRO, MAX_GIRO);

            robot.chassis.move2(SENTIDO_ADELANTE * potAdelante, SENTIDO_IZQUIERDA * potIzquierda, giro);

            telemetry.addData("Estado", "3/3 Paso %d de 3 hacia la loading zone", paso);
            telemetry.addData("Adelante", "%.1f / %.1f in", avanceAdelante, objAdelante);
            telemetry.addData("Izquierda", "%.1f / %.1f in", avanceIzquierda, objIzquierda);
            mostrarPose();
            telemetry.update();
        }
        return "Detenido";
    }

    /** true si en un eje se movió más de 3" en sentido contrario al que tenía que ir. */
    private boolean vaAlReves(double objetivo, double avance) {
        if (Math.abs(objetivo) < 3.0) return false; // eje casi sin movimiento: no se revisa
        return Math.signum(avance) != Math.signum(objetivo) && Math.abs(avance) > 3.0;
    }

    private void mostrarPose() {
        Pose p = odometria.getPose();
        telemetry.addData("X / Y", "%.1f / %.1f in", p.getX(), p.getY());
        telemetry.addData("Ángulo", "%.1f°", Math.toDegrees(p.getHeading()));
    }
}
