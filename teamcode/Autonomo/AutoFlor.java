package org.firstinspires.ftc.teamcode.Autonomo;

import com.bylazar.configurables.annotations.Configurable;
import com.qualcomm.hardware.gobilda.GoBildaPinpointDriver;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.util.ElapsedTime;
import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
import org.firstinspires.ftc.robotcore.external.navigation.Pose2D;
import org.firstinspires.ftc.teamcode.Init.Robot;

/**
 * Ruta:
 *  1) Avanza
 *  2) Gira 90° a la IZQUIERDA y avanza
 *  3) Gira 90° a la DERECHA y avanza
 *  4) Gira 90° a la DERECHA
 *  5) Baja los servos de la flor
 *  6) Avanza lento con el intake prendido hacia la flor
 *  7) Termina
 *
 * Distancias medidas del dibujo de la ruta (1 tile = 24 in). Ajustarlas en Panels.
 * Usa el Pinpoint para los giros y la distancia, igual que AutoGarden.
 */
@Autonomous(name = "AutoFlor", group = "Autonomo")
@Configurable
public class AutoFlor extends LinearOpMode {

    // ===== Distancias (pulgadas) =====
    public static double DIST_1 = 10.0;            // avance inicial
    public static double DIST_2 = 19.5;            // después del giro a la izquierda
    public static double DIST_3 = 13.5;            // después del primer giro a la derecha
    public static double DIST_FLOR = 20.0;         // avance lento hacia la flor

    // ===== Potencias =====
    public static double POTENCIA = 0.5;
    public static double POTENCIA_FLOR = 0.25;     // lento para que el intake alcance a agarrar
    public static double INTAKE_POWER = 0.9;       // igual que TLOP
    public static double ESPERA_FLOR_ABAJO = 0.4;  // s para que bajen los servos antes de avanzar
    public static double ESPERA_FINAL_INTAKE = 0.5;// s extra con intake al llegar a la flor
    public static double FLOR_TIMEOUT = 6.0;       // s máximo del avance lento

    // ===== Giros =====
    public static double GIRO_KP = 0.012;
    public static double GIRO_MIN = 0.15;
    public static double GIRO_MAX = 0.5;
    public static double GIRO_TOLERANCIA = 2.0;    // grados
    public static double GIRO_TIMEOUT = 3.0;       // s

    // ===== Avance recto =====
    public static double RECTO_KP = 0.04;
    public static double RECTO_KD = 0.003;
    public static double RECTO_MAX = 0.4;
    public static double AVANCE_TIMEOUT = 5.0;     // s

    // ===== Signos (mismos que AutoGarden, ya probados) =====
    public static double SIGNO_ADELANTE = -1.0;
    public static double SIGNO_GIRO = 1.0;

    private Robot robot;
    private GoBildaPinpointDriver pinpoint;
    private String fase = "Init";
    private double headingAnterior = 0;
    private double velGiro = 0;
    private final ElapsedTime loopTimer = new ElapsedTime();

    @Override
    public void runOpMode() {
        robot = new Robot(hardwareMap, telemetry);
        robot.intake.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        robot.intake.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);

        // Pinpoint configurado igual que AutoGarden / Constants
        pinpoint = hardwareMap.get(GoBildaPinpointDriver.class, "pinpoint");
        pinpoint.setOffsets(-190, -230, DistanceUnit.MM);
        pinpoint.setEncoderResolution(GoBildaPinpointDriver.GoBildaOdometryPods.goBILDA_4_BAR_POD);
        pinpoint.setEncoderDirections(
                GoBildaPinpointDriver.EncoderDirection.FORWARD,
                GoBildaPinpointDriver.EncoderDirection.FORWARD);
        pinpoint.resetPosAndIMU();

        // La flor empieza arriba
        florArriba();

        telemetry.addLine("AutoFlor listo. NO mover el robot (calibrando Pinpoint).");
        telemetry.addData("Servos flor", (robot.F_izq != null && robot.F_der != null) ? "OK" : "NO CONFIGURADOS");
        telemetry.update();

        waitForStart();
        if (isStopRequested()) return;

        pinpoint.resetPosAndIMU();
        sleep(300);  // tiempo para que el Pinpoint calibre el IMU

        // Ángulos absolutos: + = izquierda, - = derecha
        // 1) Avanza
        avanzar(DIST_1, POTENCIA, 0, AVANCE_TIMEOUT, "Avance 1");

        // 2) 90° a la izquierda y avanza
        girarA(90, "Giro izquierda");
        avanzar(DIST_2, POTENCIA, 90, AVANCE_TIMEOUT, "Avance 2");

        // 3) 90° a la derecha (vuelve a 0°) y avanza
        girarA(0, "Giro derecha 1");
        avanzar(DIST_3, POTENCIA, 0, AVANCE_TIMEOUT, "Avance 3");

        // 4) 90° a la derecha -> mira a -90°, hacia la flor
        girarA(-90, "Giro derecha 2");

        // 5) Bajar los servos de la flor
        fase = "Bajando flor";
        florAbajo();
        esperar(ESPERA_FLOR_ABAJO, "Bajando flor");

        // 6) Avanza lento con el intake prendido
        robot.intake.setPower(INTAKE_POWER);
        avanzar(DIST_FLOR, POTENCIA_FLOR, -90, FLOR_TIMEOUT, "Hacia la flor (intake)");
        esperar(ESPERA_FINAL_INTAKE, "Terminando de recoger");

        // 7) Fin
        robot.stopAll();
        robot.chassis.stopChassis();
        while (opModeIsActive()) {
            fase = "Terminado";
            actualizar();
        }
    }

    // ------------------------------------------------------------------
    // Acciones
    // ------------------------------------------------------------------

    private void florAbajo() {
        if (robot.F_izq != null && robot.F_der != null) robot.Flor_Down();
    }

    private void florArriba() {
        if (robot.F_izq != null && robot.F_der != null) robot.Flor_up();
    }

    /** Gira en su lugar hasta el ángulo absoluto objetivo (grados, + = izquierda). */
    private void girarA(double objetivo, String nombre) {
        fase = nombre;
        ElapsedTime timer = new ElapsedTime();
        while (opModeIsActive() && timer.seconds() < GIRO_TIMEOUT) {
            actualizar();
            double error = errorAngulo(objetivo);
            if (Math.abs(error) < GIRO_TOLERANCIA) break;

            double potencia = Math.min(GIRO_MAX, Math.max(GIRO_MIN, Math.abs(error) * GIRO_KP));
            double turn = -Math.signum(error) * potencia * SIGNO_GIRO;
            robot.chassis.move2(0, 0, turn);
        }
        robot.chassis.stopChassis();
    }

    /** Avanza en línea recta manteniendo el ángulo; distancia medida con el Pinpoint. */
    private void avanzar(double distanciaIn, double potencia, double anguloMantener,
                         double timeout, String nombre) {
        fase = nombre;
        actualizar();
        Pose2D inicio = pinpoint.getPosition();
        double x0 = inicio.getX(DistanceUnit.INCH);
        double y0 = inicio.getY(DistanceUnit.INCH);
        double direccion = Math.signum(distanciaIn);
        double meta = Math.abs(distanciaIn);

        ElapsedTime timer = new ElapsedTime();
        while (opModeIsActive() && timer.seconds() < timeout) {
            actualizar();
            Pose2D p = pinpoint.getPosition();
            double recorrido = Math.hypot(p.getX(DistanceUnit.INCH) - x0, p.getY(DistanceUnit.INCH) - y0);
            if (recorrido >= meta) break;

            // Frena un poco en las últimas 6 pulgadas (sin bajar de 0.2 ni subir de la potencia pedida)
            double faltante = meta - recorrido;
            double pot = faltante < 6 ? Math.min(potencia, Math.max(0.2, potencia * faltante / 6)) : potencia;

            double correccion = correccionRecta(anguloMantener);
            robot.chassis.mover(direccion * pot * SIGNO_ADELANTE, 0, correccion);
        }
        robot.chassis.stopChassis();
    }

    private void esperar(double segundos, String nombre) {
        fase = nombre;
        ElapsedTime timer = new ElapsedTime();
        while (opModeIsActive() && timer.seconds() < segundos) {
            actualizar();
        }
    }

    // ------------------------------------------------------------------
    // Helpers
    // ------------------------------------------------------------------

    private void actualizar() {
        pinpoint.update();

        double heading = pinpoint.getPosition().getHeading(AngleUnit.DEGREES);
        double dt = Math.max(loopTimer.seconds(), 0.001);
        loopTimer.reset();
        double cambio = heading - headingAnterior;
        while (cambio > 180) cambio -= 360;
        while (cambio < -180) cambio += 360;
        velGiro = cambio / dt;
        headingAnterior = heading;

        Pose2D p = pinpoint.getPosition();
        telemetry.addData("Fase", fase);
        telemetry.addData("Pose", "x %.1f  y %.1f in  |  %.1f°",
                p.getX(DistanceUnit.INCH), p.getY(DistanceUnit.INCH), p.getHeading(AngleUnit.DEGREES));
        telemetry.update();
    }

    private double correccionRecta(double anguloMantener) {
        double c = (-errorAngulo(anguloMantener) * RECTO_KP + velGiro * RECTO_KD) * SIGNO_GIRO;
        return Math.max(-RECTO_MAX, Math.min(RECTO_MAX, c));
    }

    /** objetivo - actual, normalizado a [-180, 180]. */
    private double errorAngulo(double objetivo) {
        double actual = pinpoint.getPosition().getHeading(AngleUnit.DEGREES);
        double e = objetivo - actual;
        while (e > 180) e -= 360;
        while (e < -180) e += 360;
        return e;
    }
}
