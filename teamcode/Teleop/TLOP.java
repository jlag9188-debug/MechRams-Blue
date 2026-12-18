package org.firstinspires.ftc.teamcode.Teleop;

import com.bylazar.configurables.annotations.Configurable;
import com.bylazar.telemetry.PanelsTelemetry;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.util.ElapsedTime;
import com.qualcomm.hardware.gobilda.GoBildaPinpointDriver;

import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
import com.pedropathing.control.PIDFCoefficients;
import com.pedropathing.control.PIDFController;

import org.firstinspires.ftc.teamcode.Init.Robot;

@TeleOp
@Configurable
public class TLOP extends LinearOpMode {

    public static double INTAKE_POWER = 0.9;

    public static double VELOCIDAD_LENTA = 0.35;   // velocidad del chasis con right trigger (gamepad1)

    public static double OUTTAKE_KV = 0.00036;
    public static PIDFCoefficients outtakeCoefficients = new PIDFCoefficients(0.006, 0, 0, 0);

    public static double FLYWHEEL_VELOCITY = 1025.0;

    public static double MAX_MOTOR_VELOCITY = 2800.0;

    public static double TUNE_STEP = 25.0;

    public static double PLUMA_ABIERTA = 0.0;
    public static double PLUMA_CERRADA = 0.14;


    // Freno al soltar los sticks (se ajusta en Panels)
    public static boolean FRENO_ACTIVO = true;
    public static double FRENO_FUERZA = 0.4;     // qué tan fuerte empuja al revés (0 a 1)
    public static double FRENO_TIEMPO = 0.15;    // s que dura el contra-pulso

    private boolean frenando = false;
    private final ElapsedTime frenoTimer = new ElapsedTime();

    // Heading hold: mantiene el ángulo al ir de lado/adelante (se ajusta en Panels)
    public static boolean HOLD_ACTIVO = true;
    public static double HOLD_KP = 0.04;         // potencia de giro por grado de error
    public static double HOLD_KD = 0.003;        // potencia por grado/s que está rotando (reacciona antes)
    public static double HOLD_MAX = 0.5;         // corrección máxima
    public static double HOLD_ESPERA = 0.2;      // s después de soltar el giro antes de fijar el ángulo
    public static double SIGNO_HOLD = 1.0;       // cambiar a -1 si en vez de corregir gira más
    // Giro fijo que se suma al ir de lado, para contrarrestar el drift desde el inicio.
    // Empieza en 0; prueba 0.05, 0.1... y si empeora usa negativo.
    public static double COMP_LADO = 0.0;

    private GoBildaPinpointDriver pinpoint;
    private double headingObjetivo = 0;
    private double headingAnterior = 0;
    private final ElapsedTime loopTimer = new ElapsedTime();
    private final ElapsedTime giroTimer = new ElapsedTime();

    private boolean outtakeOn = false;

    private final PIDFController outtakeController = new PIDFController(outtakeCoefficients);

    private boolean prevDpadUp = false;
    private boolean prevDpadDown = false;

    private double plumaPos = PLUMA_CERRADA;

    @Override
    public void runOpMode() {
        Robot robot = new Robot(hardwareMap, telemetry);
        robot.intake.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        robot.intake.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        robot.outtake.setDirection(DcMotorSimple.Direction.FORWARD);
        robot.outtake.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        robot.outtake.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);

        // Pinpoint para el heading hold (no mover el robot en init mientras calibra)
        pinpoint = hardwareMap.tryGet(GoBildaPinpointDriver.class, "pinpoint");
        if (pinpoint != null) {
            pinpoint.setOffsets(-190, -230, DistanceUnit.MM);
            pinpoint.setEncoderResolution(GoBildaPinpointDriver.GoBildaOdometryPods.goBILDA_4_BAR_POD);
            pinpoint.setEncoderDirections(
                    GoBildaPinpointDriver.EncoderDirection.FORWARD,
                    GoBildaPinpointDriver.EncoderDirection.FORWARD);
            pinpoint.resetPosAndIMU();
        }
        waitForStart();
        giroTimer.reset();
        robot.pluma.setPosition(0);
        plumaPos = 0;

        while (!isStopRequested() && opModeIsActive()) {
            // Right trigger apretado = modo lento
            double speed = gamepad1.right_trigger > 0.3 ? VELOCIDAD_LENTA : 1;

            double adelante = zona(gamepad1.left_stick_y);
            double lado = zona(gamepad1.left_stick_x);
            double giro = zona(gamepad1.right_stick_x);
            boolean sticksSueltos = adelante == 0 && lado == 0 && giro == 0;

            // Heading hold: si no estás girando con el stick, corrige solo para no rotar
            double correccion = 0;
            if (pinpoint != null) {
                pinpoint.update();
                double heading = pinpoint.getPosition().getHeading(AngleUnit.DEGREES);

                // Qué tan rápido está rotando (grados/s), para reaccionar antes de que se desvíe
                double dt = Math.max(loopTimer.seconds(), 0.001);
                loopTimer.reset();
                double cambio = heading - headingAnterior;
                while (cambio > 180) cambio -= 360;
                while (cambio < -180) cambio += 360;
                double velGiro = cambio / dt;
                headingAnterior = heading;

                if (giro != 0) {
                    giroTimer.reset();
                } else if (giroTimer.seconds() < HOLD_ESPERA) {
                    // recién soltaste el giro: deja que se asiente y guarda el nuevo ángulo
                    headingObjetivo = heading;
                } else if (HOLD_ACTIVO) {
                    double error = headingObjetivo - heading;
                    while (error > 180) error -= 360;
                    while (error < -180) error += 360;
                    correccion = (-error * HOLD_KP + velGiro * HOLD_KD) * SIGNO_HOLD
                            + lado * COMP_LADO;
                    correccion = Math.max(-HOLD_MAX, Math.min(HOLD_MAX, correccion));
                }
            }

            if (sticksSueltos && FRENO_ACTIVO) {
                // Al soltar: un empujón corto al revés en las 4 llantas y luego BRAKE
                if (!frenando) {
                    frenando = true;
                    frenoTimer.reset();
                }
                if (frenoTimer.seconds() < FRENO_TIEMPO) {
                    robot.chassis.contraPulso(FRENO_FUERZA);
                } else {
                    robot.chassis.stopChassis();
                }
            } else {
                frenando = false;
                robot.chassis.mover(adelante * speed, lado * speed, giro * speed + correccion);
            }

            boolean btnA      = gamepad2.a;
            boolean btnB      = gamepad2.b;
            boolean btnX      = gamepad2.x;
            boolean btnY      = gamepad2.y;
            boolean bumperDer = gamepad2.right_bumper;
            boolean bumperIzq = gamepad2.left_bumper;
            boolean dpadUp    = gamepad2.dpad_up;
            boolean dpadDown  = gamepad2.dpad_down;
            boolean dpadLeft  = gamepad2.dpad_left;
            boolean dpadRight = gamepad2.dpad_right;

            if (btnA) {
                robot.intake.setPower(INTAKE_POWER);
            } else if (btnB) {
                robot.intake.setPower(-INTAKE_POWER);
            } else {
                robot.intake.setPower(0);
            }
            if (dpadLeft) {
                robot.Flor_Down();
            }
            if (dpadRight){
                robot.Flor_up();
            }

            if (bumperDer) outtakeOn = true;
            if (bumperIzq) outtakeOn = false;

            if (dpadUp && !prevDpadUp) {
                FLYWHEEL_VELOCITY = clampVel(FLYWHEEL_VELOCITY + TUNE_STEP);
            }
            if (dpadDown && !prevDpadDown) {
                FLYWHEEL_VELOCITY = clampVel(FLYWHEEL_VELOCITY - TUNE_STEP);
            }
            prevDpadUp = dpadUp;
            prevDpadDown = dpadDown;

            if (btnY) {
                plumaPos = PLUMA_ABIERTA;
            } else if (btnX) {
                plumaPos = PLUMA_CERRADA;
            }
            robot.setPluma(plumaPos);
            boolean plumaAbierta = plumaPos == PLUMA_ABIERTA;
            robot.setLuz(plumaAbierta ? Robot.LUZ_VERDE : Robot.LUZ_ROJO);

            double targetVelocity = clampVel(FLYWHEEL_VELOCITY);
            double currentVelocity = robot.outtake.getVelocity();
            double outtakePower = 0;
            if (outtakeOn) {
                outtakeController.updateError(targetVelocity - currentVelocity);
                outtakePower = OUTTAKE_KV * targetVelocity + outtakeController.run();
                outtakePower = Math.max(0, Math.min(outtakePower, 1));
            } else {
                outtakeController.reset();
            }
            robot.outtake.setPower(outtakePower);

            PanelsTelemetry.INSTANCE.getTelemetry().addData("target velocity", targetVelocity);
            PanelsTelemetry.INSTANCE.getTelemetry().addData("current velocity", currentVelocity);
            PanelsTelemetry.INSTANCE.getTelemetry().addData("outtake power", outtakePower);

            PanelsTelemetry.INSTANCE.getTelemetry().update();
            telemetry.addData("target velocity", targetVelocity);
            telemetry.addData("current velocity", currentVelocity);
            telemetry.addData("outtake power", outtakePower);
            telemetry.addData("Pluma", "%s (%.2f) - %s",
                    plumaAbierta ? "ABIERTA" : "CERRADA", plumaPos, robot.estadoPluma());
            telemetry.addData("Luz", "%s - %s", plumaAbierta ? "VERDE" : "ROJO", robot.estadoLuz());
            telemetry.update();
        }

        robot.outtake.setPower(0);
        robot.intake.setPower(0);
    }

    private double zona(double v) {
        return Math.abs(v) < 0.1 ? 0 : v;
    }

    private double clampVel(double v) {
        return Math.max(0, Math.min(v, MAX_MOTOR_VELOCITY));
    }
}
