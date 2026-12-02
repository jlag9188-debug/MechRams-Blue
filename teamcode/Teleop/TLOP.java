package org.firstinspires.ftc.teamcode.Teleop;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.PIDFCoefficients;

import org.firstinspires.ftc.teamcode.Init.Robot;

@TeleOp
public class TLOP extends LinearOpMode {

    // ================= CALIBRAR: INTAKE =================
    public static double INTAKE_POWER = 1.0; // A = agarra, B = suelta (con -1.0 estaba al revés)

    // ================= CALIBRAR: FLYWHEEL (OUTTAKE) =================
    public static double PID_P = 10.0; // Subir hasta corregir error rápido sin oscilar
    public static double PID_I = 0.0;  // Dejarlo en 0 a menos que veas error residual constante
    public static double PID_D = 0.0;  // Subir solo si oscila al recuperar velocidad tras disparar
    public static double PID_F = 12.0; // Subir primero esto: entre más alto, menos corrige el PID

    // CAMBIAR: velocidad para tirar las pelotas amarillas (tiro pegado a la pared).
    public static double FLYWHEEL_VELOCITY = 750.0;

    // goBILDA serie 5000: encoder de 28 ticks por vuelta del motor, máximo ~2800 ticks/seg.
    public static double MAX_MOTOR_VELOCITY = 2800.0;
    // PID_F ≈ 32767 / 2800 ≈ 11.7, por eso 12 está bien. Recalcúlalo si cambias el máximo.

    public static double TUNE_STEP = 25.0; // Cuánto sube/baja cada toque del dpad

    // ================= CALIBRAR: PLUMA =================
    // Compuerta: horizontal = cerrada; se abre bajando ~40° mientras se mantiene Y (gamepad2).
    // goBILDA Dual Mode (Speed): 0.0 → 1.0 ≈ 300°, así que 40° ≈ 0.13.
    // Si abre hacia el lado equivocado, cambia FORWARD/REVERSE en Robot.java.
    public static double PLUMA_CERRADA = 0.0;
    public static double PLUMA_ABIERTA = 0.13;

    // El flywheel arranca APAGADO; se prende con right bumper.
    private boolean outtakeOn = false;

    private boolean prevDpadUp = false;
    private boolean prevDpadDown = false;

    private double plumaPos = PLUMA_CERRADA;

    @Override
    public void runOpMode() {
        Robot robot = new Robot(hardwareMap, telemetry);

        // Intake a MÁXIMA potencia: sin encoder, setPower(1.0) manda el 100% del voltaje.
        // (Con RUN_USING_ENCODER el control de velocidad deja al motor por debajo de su tope.)
        robot.intake.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        // BRAKE: al soltar A/B los rodillos se detienen de inmediato.
        robot.intake.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);

        // Flywheel: invierte el sentido de giro (estaba al revés).
        // Si vuelve a quedar al revés, cambia FORWARD por REVERSE.
        robot.outtake.setDirection(DcMotorSimple.Direction.FORWARD);

        // Flywheel: usa el encoder para mantener la velocidad con PIDF.
        robot.outtake.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        PIDFCoefficients pidf = new PIDFCoefficients(PID_P, PID_I, PID_D, PID_F);
        robot.outtake.setPIDFCoefficients(DcMotor.RunMode.RUN_USING_ENCODER, pidf);
        // FLOAT: al apagarlo la rueda gira libre y se detiene sola (no frena de golpe).
        robot.outtake.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);

        waitForStart();

        // La pluma solo se mueve después de Start (no durante Init); arranca cerrada.
        plumaPos = PLUMA_CERRADA;
        robot.setPluma(plumaPos);

        while (!isStopRequested() && opModeIsActive()) {
            double speed = 1;

            // ---- Chasis ----
            robot.chassis.move2(
                    gamepad1.left_stick_y * speed,
                    gamepad1.left_stick_x * speed,
                    gamepad1.right_stick_x * speed
            );

            // Piloto A (gamepad1): SOLO chasis.
            // Piloto B (gamepad2): TODOS los mecanismos (intake, outtake, pluma).
            // El control del piloto B se asigna con Start + B.
            boolean btnA      = gamepad2.a;
            boolean btnB      = gamepad2.b;
            boolean btnX      = gamepad2.x;
            boolean btnY      = gamepad2.y;
            boolean bumperDer = gamepad2.right_bumper;
            boolean bumperIzq = gamepad2.left_bumper;
            boolean dpadUp    = gamepad2.dpad_up;
            boolean dpadDown  = gamepad2.dpad_down;

            // ---- Intake (un motor, 3 rodillos) ----
            if (btnA) {
                robot.intake.setPower(INTAKE_POWER);      // agarra
            } else if (btnB) {
                robot.intake.setPower(-INTAKE_POWER);     // suelta
            } else {
                robot.intake.setPower(0);
            }

            // ---- Encender / apagar flywheel ----
            if (bumperDer) outtakeOn = true;
            if (bumperIzq) outtakeOn = false; // apagar tiene prioridad

            // ---- Ajuste en vivo con dpad ----
            if (dpadUp && !prevDpadUp) {
                FLYWHEEL_VELOCITY = clampVel(FLYWHEEL_VELOCITY + TUNE_STEP);
            }
            if (dpadDown && !prevDpadDown) {
                FLYWHEEL_VELOCITY = clampVel(FLYWHEEL_VELOCITY - TUNE_STEP);
            }
            prevDpadUp = dpadUp;
            prevDpadDown = dpadDown;

            // ---- Pluma: mantener Y = abierta, soltar = se cierra ----
            plumaPos = btnY ? PLUMA_ABIERTA : PLUMA_CERRADA;
            robot.setPluma(plumaPos);

            double targetVelocity = clampVel(FLYWHEEL_VELOCITY);
            if (outtakeOn) {
                robot.outtake.setVelocity(targetVelocity);
            } else {
                robot.outtake.setPower(0); // apagado: sin PID, gira libre hasta parar
            }

            // ---- Telemetría ----
            telemetry.addData("Flywheel", outtakeOn ? "ENCENDIDO" : "APAGADO");
            telemetry.addData("Vel configurada", FLYWHEEL_VELOCITY);
            telemetry.addData("Vel objetivo", outtakeOn ? targetVelocity : 0);
            telemetry.addData("Vel actual", robot.outtake.getVelocity());
            // Diagnóstico: si el piloto B aprieta A/B y aquí no cambia a "true",
            // su control no está asignado como gamepad2 (debe presionar Start + B).
            telemetry.addData("Piloto B (gamepad2) A / B", "%b / %b", gamepad2.a, gamepad2.b);
            telemetry.addData("Intake potencia", "%.2f", robot.intake.getPower());
            telemetry.addData("Pluma", "%s (%.2f) - %s",
                    plumaPos == PLUMA_ABIERTA ? "ABIERTA" : "CERRADA", plumaPos, robot.estadoPluma());
            telemetry.update();
        }

        robot.outtake.setPower(0);
        robot.intake.setPower(0);
    }

    // Evita pedir más velocidad de la que el motor puede dar (o valores negativos)
    private double clampVel(double v) {
        return Math.max(0, Math.min(v, MAX_MOTOR_VELOCITY));
    }
}
