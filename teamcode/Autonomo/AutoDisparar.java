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

@Autonomous(name = "AutoDisparar", group = "Autonomo")
public class AutoDisparar extends LinearOpMode {

    public static double VELOCIDAD_DISPARO = 800.0;
    public static double INTAKE_ADENTRO = 1.0;
    public static double TIEMPO_INTAKE = 5.0;
    public static double ESPERA_FLYWHEEL = 2.0;
    public static double MARGEN_LISTO = 40.0;
    public static double MAX_SUBIR_FLYWHEEL = 4.0;

    public static double PASO1_ADELANTE = 0.0,  PASO1_IZQUIERDA = 32.0;
    public static double PASO2_ADELANTE = 87.0, PASO2_IZQUIERDA = 0.0;
    public static double PASO3_ADELANTE = 0.0,  PASO3_IZQUIERDA = 25.0;

    public static double POTENCIA_MAX = 0.5;
    public static double POTENCIA_MIN = 0.2;
    public static double KP_DISTANCIA = 0.05;
    public static double TOLERANCIA = 0.75;
    public static double TIEMPO_MAX_MOVER = 2.0;
    public static double SENTIDO_IZQUIERDA = 1.0;
    public static double SENTIDO_ADELANTE = -1.0;

    public static double KP_GIRO = 1.5;
    public static double MAX_GIRO = 0.3;

    public static double PID_P = 10.0, PID_I = 0.0, PID_D = 0.0, PID_F = 11.75;

    private PinpointLocalizer odometria;
    private Pose inicio;

    @Override
    public void runOpMode() {
        Robot robot = new Robot(hardwareMap, telemetry);
        robot.outtake.setPIDFCoefficients(DcMotor.RunMode.RUN_USING_ENCODER,
                new PIDFCoefficients(PID_P, PID_I, PID_D, PID_F));

        odometria = new PinpointLocalizer(hardwareMap, Constants.localizerConstants, new Pose(0, 0, 0));

        while (opModeInInit()) {
            odometria.update();
            idle();
        }
        if (isStopRequested()) return;

        ElapsedTime timer = new ElapsedTime();

        robot.outtake.setVelocity(VELOCIDAD_DISPARO);
        while (opModeIsActive() && timer.seconds() < MAX_SUBIR_FLYWHEEL
                && robot.outtake.getVelocity() < VELOCIDAD_DISPARO - MARGEN_LISTO) {
            idle();
        }
        timer.reset();
        while (opModeIsActive() && timer.seconds() < ESPERA_FLYWHEEL) {
            idle();
        }

        timer.reset();
        robot.intake.setPower(INTAKE_ADENTRO);
        while (opModeIsActive() && timer.seconds() < TIEMPO_INTAKE) {
            idle();
        }

        robot.intake.setPower(0);
        robot.outtake.setVelocity(0);

        odometria.update();
        inicio = odometria.getPose();
        double[][] pasos = {
                {PASO1_ADELANTE, PASO1_IZQUIERDA},
                {PASO2_ADELANTE, PASO2_IZQUIERDA},
                {PASO3_ADELANTE, PASO3_IZQUIERDA},
        };
        double objAdelante = 0, objIzquierda = 0;
        for (int i = 0; i < pasos.length && opModeIsActive(); i++) {
            if (pasos[i][0] == 0 && pasos[i][1] == 0) continue;
            double desdeAdelante = objAdelante, desdeIzquierda = objIzquierda;
            objAdelante += pasos[i][0];
            objIzquierda += pasos[i][1];
            boolean alReves = !irA(robot, objAdelante, objIzquierda, desdeAdelante, desdeIzquierda);
            if (alReves) break;
        }

        robot.chassis.stopChassis();
        robot.stopAll();
    }

    private boolean irA(Robot robot, double objAdelante, double objIzquierda,
                        double desdeAdelante, double desdeIzquierda) {
        double h0 = inicio.getHeading();
        double largoPaso = Math.hypot(objAdelante - desdeAdelante, objIzquierda - desdeIzquierda);
        double tiempoMax = TIEMPO_MAX_MOVER + largoPaso / 15.0;
        ElapsedTime timer = new ElapsedTime();
        boolean primeraVuelta = true;
        double realDesdeAdelante = desdeAdelante, realDesdeIzquierda = desdeIzquierda;

        while (opModeIsActive()) {
            odometria.update();
            Pose p = odometria.getPose();

            double dx = p.getX() - inicio.getX();
            double dy = p.getY() - inicio.getY();
            double avanceAdelante = dx * Math.cos(h0) + dy * Math.sin(h0);
            double avanceIzquierda = -dx * Math.sin(h0) + dy * Math.cos(h0);
            if (primeraVuelta) {
                realDesdeAdelante = avanceAdelante;
                realDesdeIzquierda = avanceIzquierda;
                primeraVuelta = false;
            }

            double faltaAdelante = objAdelante - avanceAdelante;
            double faltaIzquierda = objIzquierda - avanceIzquierda;
            double faltaTotal = Math.hypot(faltaAdelante, faltaIzquierda);

            if (faltaTotal <= TOLERANCIA) break;
            if (vaAlReves(objIzquierda - realDesdeIzquierda, avanceIzquierda - realDesdeIzquierda)
                    || vaAlReves(objAdelante - realDesdeAdelante, avanceAdelante - realDesdeAdelante)) {
                robot.chassis.stopChassis();
                return false;
            }
            if (timer.seconds() > tiempoMax) break;

            double potencia = Range.clip(KP_DISTANCIA * faltaTotal, POTENCIA_MIN, POTENCIA_MAX);
            double potAdelante = potencia * faltaAdelante / faltaTotal;
            double potIzquierda = potencia * faltaIzquierda / faltaTotal;

            double errorGiro = AngleUnit.normalizeRadians(p.getHeading() - h0);
            double giro = Range.clip(KP_GIRO * errorGiro, -MAX_GIRO, MAX_GIRO);

            robot.chassis.move2(SENTIDO_ADELANTE * potAdelante, SENTIDO_IZQUIERDA * potIzquierda, giro);
        }
        robot.chassis.stopChassis();
        return true;
    }

    private boolean vaAlReves(double objetivo, double avance) {
        if (Math.abs(objetivo) < 6.0) return false;
        return Math.signum(avance) != Math.signum(objetivo) && Math.abs(avance) > 6.0;
    }
}
