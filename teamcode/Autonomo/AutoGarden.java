package org.firstinspires.ftc.teamcode.Autonomo;

import com.bylazar.configurables.annotations.Configurable;
import com.bylazar.telemetry.PanelsTelemetry;
import com.pedropathing.control.PIDFController;
import com.qualcomm.hardware.gobilda.GoBildaPinpointDriver;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.util.ElapsedTime;
import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
import org.firstinspires.ftc.robotcore.external.navigation.Pose2D;
import org.firstinspires.ftc.teamcode.Init.Robot;
import org.firstinspires.ftc.teamcode.Teleop.TLOP;

/**
 * Ruta:
 *  1) Dispara las precargadas
 *  2) Gira 90° a la DERECHA
 *  3) Avanza con el intake prendido recogiendo las pelotas del garden
 *  4) Regresa en reversa la misma distancia
 *  5) Gira 90° a la IZQUIERDA (queda viendo igual que al inicio)
 *
 * Usa el Pinpoint para medir el ángulo (giros exactos) y la distancia recorrida.
 * El outtake solo se prende al disparar.
 */
@Autonomous(name = "AutoGarden", group = "Autonomo")
@Configurable
public class AutoGarden extends LinearOpMode {

    // ===== Flywheel / disparo =====
    public static double FLYWHEEL_VELOCITY = 1050.0;   // ticks/s (TLOP marca 1025; +25 para las precargadas)
    public static double OUTTAKE_EXTRA_MAX = 0.3;      // máximo que el PID sube/baja la potencia base
    public static double TOLERANCIA_VEL = 25.0;        // "en velocidad" = arriba de 1025 - 25
    public static double TIEMPO_ESTABLE = 0.3;         // s seguidos en velocidad antes de meter cada pelota
    // Se dispara de UNA pelota a la vez: cuando la velocidad cae más de CAIDA_TIRO, se cuenta
    // un tiro, el intake se apaga (y jala tantito para atrás) hasta que el outtake se recupere.
    public static int PELOTAS = 4;
    public static double CAIDA_TIRO = 50.0;            // ticks/s que baja al pasar una pelota
    public static double REVERSA_TIEMPO = 0.1;         // s que el intake jala para atrás tras cada tiro
    public static double REVERSA_POWER = 0.5;
    public static double MAX_ALIMENTAR = 1.5;          // s con intake prendido sin tiro = ya no hay pelotas
    public static double TIMEOUT_DISPARO = 12.0;       // s máximo de todo el disparo
    public static double INTAKE_POWER = 0.9;           // igual que TLOP

    // ===== Disparo rápido del garden (después de regresar y voltear al goal) =====
    public static boolean DISPARO_GARDEN = true;
    public static int PELOTAS_GARDEN = 3;
    public static double ESTABLE_RAPIDO = 0.1;         // s estable entre pelotas (el normal es 0.3)
    public static double MAX_ALIMENTAR_RAPIDO = 1.0;   // s sin tiro = ya no hay pelotas
    public static double TIMEOUT_GARDEN = 4.0;         // s máximo, para que alcance a estacionarse

    // ===== Recolección en el garden =====
    public static double DISTANCIA_GARDEN = 48.0;      // pulgadas que avanza (1 tile = 24 in)
    public static double POTENCIA_RECOGER = 0.35;      // lento para que el intake alcance a agarrar
    public static double POTENCIA_REGRESO = 0.5;
    public static double ZONA_FRENADO = 12.0;          // in antes del punto donde empieza a bajar la velocidad
    public static double POTENCIA_MIN = 0.18;          // potencia mínima al llegar
    public static double FRENO_FUERZA = 0.4;           // contra-pulso al llegar para no pasarse
    public static double FRENO_TIEMPO = 0.12;          // s
    public static double ESPERA_FINAL_INTAKE = 0.5;    // s extra con intake al terminar de avanzar

    // ===== Pegarse a la pared (después del primer giro) =====
    public static double POTENCIA_PARED = 0.35;
    public static double TIEMPO_PARED = 0.6;           // s de lado a la izquierda

    // ===== Giros =====
    public static double GIRO_GRADOS = 90.0;
    public static double GIRO_KP = 0.012;              // potencia por grado de error
    public static double GIRO_MIN = 0.15;              // potencia mínima (move2 ignora < 0.1)
    public static double GIRO_MAX = 0.5;
    public static double GIRO_TOLERANCIA = 2.0;        // grados
    public static double GIRO_TIMEOUT = 3.0;           // s

    // ===== Avance recto =====
    public static double RECTO_KP = 0.04;              // corrección por grado de error al avanzar/ir de lado
    public static double RECTO_KD = 0.003;             // corrección por grado/s que está rotando
    public static double RECTO_MAX = 0.4;              // corrección máxima
    public static double AVANCE_TIMEOUT = 5.0;         // s

    // ===== Estacionarse al final =====
    public static boolean ESTACIONAR = true;
    public static double ESPERA_ANTES_ESTACIONAR = 1.0; // s quieto antes de empezar
    public static double ESTAC_DIST_1 = 35.0;          // in: después del 1er giro a la derecha
    public static double ESTAC_DIST_2 = 79.0;          // in: después del 2do giro, hasta el ladito del estacionamiento
    public static double ESTAC_DIST_3 = 11.0;          // in: entrando. Medir: lo justo para que el borde pase la línea + 2 in de margen
    public static double ESTAC_POTENCIA = 0.5;         // avance 1
    public static double ESTAC_POTENCIA_2 = 0.7;       // avance 2 y el último (entrando)

    // ===== Signos (cambiar a -1 si el robot hace lo contrario) =====
    // Probado en el robot: con +1 avanzaba para atrás, así que es -1.
    public static double SIGNO_ADELANTE = -1.0;
    // move2(0,0,+) gira a la derecha igual que el stick derecho en TLOP.
    public static double SIGNO_GIRO = 1.0;
    // move2(0,+,0) va a la derecha igual que el stick izquierdo en TLOP. Si se va a la derecha
    // en vez de a la izquierda al pegarse a la pared, cámbialo a -1.
    public static double SIGNO_LADO = 1.0;

    private final PIDFController outtakeController = new PIDFController(TLOP.outtakeCoefficients);
    private Robot robot;
    private GoBildaPinpointDriver pinpoint;
    private String fase = "Init";
    private boolean outtakeOn = false;
    private double potenciaOuttake = 0;
    private double headingAnterior = 0;
    private double velGiro = 0;
    private final ElapsedTime loopTimer = new ElapsedTime();

    @Override
    public void runOpMode() {
        robot = new Robot(hardwareMap, telemetry);
        robot.intake.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        robot.intake.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        robot.outtake.setDirection(DcMotorSimple.Direction.FORWARD);
        robot.outtake.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        robot.outtake.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);

        // Pinpoint configurado igual que OdometryTest / Constants
        pinpoint = hardwareMap.get(GoBildaPinpointDriver.class, "pinpoint");
        pinpoint.setOffsets(-190, -230, DistanceUnit.MM);
        pinpoint.setEncoderResolution(GoBildaPinpointDriver.GoBildaOdometryPods.goBILDA_4_BAR_POD);
        pinpoint.setEncoderDirections(
                GoBildaPinpointDriver.EncoderDirection.FORWARD,
                GoBildaPinpointDriver.EncoderDirection.FORWARD);
        pinpoint.resetPosAndIMU();

        // La pluma empieza abierta
        robot.setPluma(TLOP.PLUMA_ABIERTA);
        robot.setLuz(Robot.LUZ_VERDE);

        telemetry.addLine("AutoGarden listo. NO mover el robot (calibrando Pinpoint).");
        telemetry.addData("Flywheel", FLYWHEEL_VELOCITY);
        telemetry.addData("Garden", "%.0f in", DISTANCIA_GARDEN);
        telemetry.update();

        waitForStart();
        if (isStopRequested()) return;

        pinpoint.resetPosAndIMU();
        sleep(300);  // tiempo para que el Pinpoint calibre el IMU (el flywheel aún no arranca)

        // 1) Disparar precargadas
        disparar("Disparo 1 (precargadas)");

        // 2) Girar 90° a la derecha (en el Pinpoint, derecha = ángulo negativo)
        girarA(-GIRO_GRADOS, "Giro derecha");

        // 2b) Un poquito a la izquierda para pegarse a la pared
        deLado(-POTENCIA_PARED, TIEMPO_PARED, -GIRO_GRADOS, "Pegándose a la pared");
        // Endereza otra vez por si el empujón contra la pared lo torció
        girarA(-GIRO_GRADOS, "Enderezando");

        // Ya pegado a la pared: cierra la pluma (las pelotas se quedan adentro)
        robot.setPluma(TLOP.PLUMA_CERRADA);
        robot.setLuz(Robot.LUZ_ROJO);

        // Guarda dónde empezó a recoger, para regresar exactamente a este punto
        actualizar();
        double inicioX = pinpoint.getPosition().getX(DistanceUnit.INCH);
        double inicioY = pinpoint.getPosition().getY(DistanceUnit.INCH);

        // 3) Avanzar recogiendo
        robot.intake.setPower(INTAKE_POWER);
        avanzar(DISTANCIA_GARDEN, POTENCIA_RECOGER, -GIRO_GRADOS, "Recogiendo garden");
        esperar(ESPERA_FINAL_INTAKE, "Terminando de recoger");

        // 4) Regresar en reversa al punto donde empezó (intake sigue prendido para no soltar pelotas).
        // Si va a disparar el garden, el outtake se prende desde aquí para que ya esté en
        // velocidad al voltear (la pluma sigue cerrada, así que no se va ninguna pelota).
        if (DISPARO_GARDEN) outtakeOn = true;
        regresarA(inicioX, inicioY, POTENCIA_REGRESO, -GIRO_GRADOS, "Regresando en reversa");
        robot.intake.setPower(0);

        // 5) Girar 90° a la izquierda: vuelve a 0° (como empezó), viendo al goal
        girarA(0, "Giro izquierda");

        // Justo después de girar: abre la pluma
        robot.setPluma(TLOP.PLUMA_ABIERTA);
        robot.setLuz(Robot.LUZ_VERDE);

        // 5b) Disparo rápido de las pelotas del garden
        if (DISPARO_GARDEN) {
            disparar("Disparo garden", PELOTAS_GARDEN, ESTABLE_RAPIDO,
                    MAX_ALIMENTAR_RAPIDO, TIMEOUT_GARDEN);
        }

        // 6) Estacionarse con el tiempo que sobra (ahora mira a 0°)
        if (ESTACIONAR) {
            esperar(ESPERA_ANTES_ESTACIONAR, "Esperando para estacionar");
            // 90° a la derecha -> mira a -90°, y avanza
            girarA(-90, "Estacionar: giro derecha 1");
            avanzar(ESTAC_DIST_1, ESTAC_POTENCIA, -90, "Estacionar: avance 1");
            // otros 90° a la derecha -> mira a 180°, y avanza hasta el ladito del estacionamiento
            girarA(180, "Estacionar: giro derecha 2");
            avanzar(ESTAC_DIST_2, ESTAC_POTENCIA_2, 180, "Estacionar: avance 2");
            // 90° a la izquierda -> mira a -90°, y entra
            girarA(-90, "Estacionar: giro izquierda");
            avanzar(ESTAC_DIST_3, ESTAC_POTENCIA_2, -90, "Estacionar: entrando");
            // Freno en seco para quedar en la orillita y dejar espacio al otro robot
            frenar();
        }

        robot.stopAll();
        robot.chassis.stopChassis();
        while (opModeIsActive()) {
            fase = "Terminado";
            mostrarTelemetry();
        }
    }

    // ------------------------------------------------------------------
    // Acciones
    // ------------------------------------------------------------------

    /**
     * Dispara de una pelota a la vez:
     *  1) intake apagado hasta que el outtake lleve TIEMPO_ESTABLE en velocidad
     *  2) intake prendido hasta detectar el tiro (la velocidad cae más de CAIDA_TIRO)
     *  3) intake apagado y jala tantito para atrás, para que la siguiente pelota no entre
     *     mientras el outtake todavía va lento; vuelve a 1)
     * Termina al contar PELOTAS tiros, si pasa MAX_ALIMENTAR sin tiro (ya no hay pelotas)
     * o al llegar a TIMEOUT_DISPARO.
     */
    private void disparar(String nombre) {
        disparar(nombre, PELOTAS, TIEMPO_ESTABLE, MAX_ALIMENTAR, TIMEOUT_DISPARO);
    }

    private void disparar(String nombre, int pelotas, double tiempoEstable,
                          double maxAlimentar, double timeout) {
        robot.chassis.stopChassis();
        outtakeOn = true;
        robot.intake.setPower(0);

        ElapsedTime total = new ElapsedTime();
        int tiros = 0;
        while (opModeIsActive() && tiros < pelotas && total.seconds() < timeout) {
            // 1) Esperar a que esté estable en velocidad
            fase = nombre + " - esperando outtake (" + tiros + "/" + pelotas + ")";
            robot.intake.setPower(0);
            ElapsedTime estable = new ElapsedTime();
            while (opModeIsActive() && total.seconds() < timeout
                    && estable.seconds() < tiempoEstable) {
                actualizar();
                if (robot.outtake.getVelocity() < FLYWHEEL_VELOCITY - TOLERANCIA_VEL) estable.reset();
            }

            // 2) Meter UNA pelota hasta que se note el tiro
            fase = nombre + " - disparando (" + tiros + "/" + pelotas + ")";
            robot.intake.setPower(INTAKE_POWER);
            boolean tiro = false;
            ElapsedTime alimentando = new ElapsedTime();
            while (opModeIsActive() && total.seconds() < timeout
                    && alimentando.seconds() < maxAlimentar) {
                actualizar();
                if (robot.outtake.getVelocity() < FLYWHEEL_VELOCITY - CAIDA_TIRO) {
                    tiro = true;
                    break;
                }
            }
            if (!tiro) break;   // no salió nada: ya no quedan pelotas
            tiros++;

            // 3) Detener la siguiente pelota mientras el outtake se recupera
            robot.intake.setPower(-REVERSA_POWER);
            ElapsedTime reversa = new ElapsedTime();
            while (opModeIsActive() && reversa.seconds() < REVERSA_TIEMPO) {
                actualizar();
            }
        }

        robot.intake.setPower(0);
        outtakeOn = false;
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
            // error + => hay que girar a la izquierda => turn negativo en move2
            double turn = -Math.signum(error) * potencia * SIGNO_GIRO;
            robot.chassis.move2(0, 0, turn);
        }
        robot.chassis.stopChassis();
    }

    /**
     * Avanza (o retrocede si distancia < 0) en línea recta manteniendo el ángulo dado.
     * La distancia se mide con el Pinpoint desde el punto donde empezó.
     */
    private void avanzar(double distanciaIn, double potencia, double anguloMantener, String nombre) {
        fase = nombre;
        actualizar();
        Pose2D inicio = pinpoint.getPosition();
        double x0 = inicio.getX(DistanceUnit.INCH);
        double y0 = inicio.getY(DistanceUnit.INCH);
        double direccion = Math.signum(distanciaIn);
        double meta = Math.abs(distanciaIn);

        ElapsedTime timer = new ElapsedTime();
        while (opModeIsActive() && timer.seconds() < AVANCE_TIMEOUT) {
            actualizar();
            Pose2D p = pinpoint.getPosition();
            double recorrido = Math.hypot(p.getX(DistanceUnit.INCH) - x0, p.getY(DistanceUnit.INCH) - y0);
            if (recorrido >= meta) break;

            // Frena un poco en las últimas 6 pulgadas
            double faltante = meta - recorrido;
            double pot = faltante < 6 ? Math.max(0.2, potencia * faltante / 6) : potencia;

            double correccion = correccionRecta(anguloMantener);
            robot.chassis.mover(direccion * pot * SIGNO_ADELANTE, 0, correccion);
            telemetry.addData("Recorrido", "%.1f / %.1f in", recorrido, meta);
        }
        robot.chassis.stopChassis();
    }

    /**
     * Regresa en reversa hasta el punto (x, y), frenando al llegar para no pasarse.
     * Se detiene cuando está a menos de 1 in, o si la distancia empieza a crecer (ya se pasó).
     */
    private void regresarA(double x, double y, double potencia, double anguloMantener, String nombre) {
        fase = nombre;
        double mejor = Double.MAX_VALUE;
        ElapsedTime timer = new ElapsedTime();
        while (opModeIsActive() && timer.seconds() < AVANCE_TIMEOUT) {
            actualizar();
            Pose2D p = pinpoint.getPosition();
            double faltante = Math.hypot(p.getX(DistanceUnit.INCH) - x, p.getY(DistanceUnit.INCH) - y);
            if (faltante < 1.0 || faltante > mejor + 0.5) break;
            mejor = Math.min(mejor, faltante);

            double pot = faltante < ZONA_FRENADO
                    ? Math.max(POTENCIA_MIN, potencia * faltante / ZONA_FRENADO)
                    : potencia;
            double correccion = correccionRecta(anguloMantener);
            robot.chassis.mover(-pot * SIGNO_ADELANTE, 0, correccion);
        }
        frenar();
    }

    /** Contra-pulso corto para que el robot no se deje ir, y luego BRAKE. */
    private void frenar() {
        ElapsedTime timer = new ElapsedTime();
        while (opModeIsActive() && timer.seconds() < FRENO_TIEMPO) {
            robot.chassis.contraPulso(FRENO_FUERZA);
            actualizar();
        }
        robot.chassis.stopChassis();
    }

    /**
     * Se mueve de lado por tiempo (potencia negativa = izquierda) manteniendo el ángulo.
     * Por tiempo y no por distancia porque al tocar la pared ya no avanza.
     */
    private void deLado(double potencia, double segundos, double anguloMantener, String nombre) {
        fase = nombre;
        ElapsedTime timer = new ElapsedTime();
        while (opModeIsActive() && timer.seconds() < segundos) {
            actualizar();
            double correccion = correccionRecta(anguloMantener);
            robot.chassis.mover(0, potencia * SIGNO_LADO, correccion);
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

    /** Se llama en cada vuelta de cualquier loop: Pinpoint + flywheel + telemetry. */
    private void actualizar() {
        pinpoint.update();

        // Qué tan rápido está rotando (grados/s)
        double heading = pinpoint.getPosition().getHeading(AngleUnit.DEGREES);
        double dt = Math.max(loopTimer.seconds(), 0.001);
        loopTimer.reset();
        double cambio = heading - headingAnterior;
        while (cambio > 180) cambio -= 360;
        while (cambio < -180) cambio += 360;
        velGiro = cambio / dt;
        headingAnterior = heading;

        controlarFlywheel();
        mostrarTelemetry();
    }

    private void controlarFlywheel() {
        if (!outtakeOn) {
            outtakeController.reset();
            potenciaOuttake = 0;
            robot.outtake.setPower(0);
            return;
        }
        double actual = robot.outtake.getVelocity();
        double base = TLOP.OUTTAKE_KV * FLYWHEEL_VELOCITY;
        outtakeController.updateError(FLYWHEEL_VELOCITY - actual);
        // El PID solo puede sumar/restar OUTTAKE_EXTRA_MAX a la potencia base
        double extra = Math.max(-OUTTAKE_EXTRA_MAX, Math.min(OUTTAKE_EXTRA_MAX, outtakeController.run()));
        double potencia = base + extra;
        // Tope de 1025: arriba de 1025 nunca le da más que la potencia base
        // (antes lo apagaba en 0, y la pelota le pegaba a la rueda sin potencia)
        if (actual >= FLYWHEEL_VELOCITY) potencia = Math.min(potencia, base);
        potenciaOuttake = Math.max(0, Math.min(potencia, 1));
        robot.outtake.setPower(potenciaOuttake);
    }

    /**
     * Giro para mantener el ángulo mientras avanza o va de lado. Va sin zona muerta (mover),
     * así que corrige desde el primer grado, y con la parte de velocidad reacciona en cuanto
     * empieza a rotar.
     */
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

    private void mostrarTelemetry() {
        Pose2D p = pinpoint.getPosition();
        double velocidad = robot.outtake.getVelocity();
        PanelsTelemetry.INSTANCE.getTelemetry().addData("target velocity", FLYWHEEL_VELOCITY);
        PanelsTelemetry.INSTANCE.getTelemetry().addData("current velocity", velocidad);
        PanelsTelemetry.INSTANCE.getTelemetry().addData("outtake power", potenciaOuttake);
        PanelsTelemetry.INSTANCE.getTelemetry().update();

        telemetry.addData("Fase", fase);
        telemetry.addData("target velocity", FLYWHEEL_VELOCITY);
        telemetry.addData("current velocity", "%.0f", velocidad);
        telemetry.addData("outtake power", "%.2f", potenciaOuttake);
        telemetry.addData("Pose", "x %.1f  y %.1f in  |  %.1f°",
                p.getX(DistanceUnit.INCH), p.getY(DistanceUnit.INCH), p.getHeading(AngleUnit.DEGREES));
        telemetry.update();
    }
}
