package org.firstinspires.ftc.teamcode.Teleop;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.util.Range;

@TeleOp(name = "Mariquita", group = "MECHRAMS")
public class Mariquita extends LinearOpMode {

    // ---------- MOTOR BRAZO ----------
    // Potencia del brazo (0.0 a 1.0). Bájala si gira muy rápido.
    private static final double POTENCIA_BRAZO = 0.5;

    // ---------- SERVO GIRO (el de la base roja) ----------
    // Posiciones de 0.0 a 1.0. Ajústalas probando con la telemetría.
    // LÍMITES: el servo NUNCA pasa de aquí, ni con X/B ni con los bumpers.
    // Si todavía gira de más, acércalos a 0.5.
    private static final double GIRO_MIN = 0.35;
    private static final double GIRO_MAX = 0.65;
    private static final double GIRO_POS_A = GIRO_MIN;  // un lado (botón X)
    private static final double GIRO_POS_B = GIRO_MAX;  // el otro lado (botón B)
    private static final double GIRO_INICIAL = 0.5;     // centro al iniciar
    // Cuánto se mueve por ciclo mientras mantienes un bumper
    private static final double GIRO_PASO = 0.01;

    // ---------- SERVO MUÑECA (el de la base azul, rota la pinza) ----------
    // Posiciones de 0.0 a 1.0. Ajústalas probando con la telemetría.
    private static final double MUNECA_POS_1 = 0.0;   // pinza abierta hacia arriba (botón Y)
    private static final double MUNECA_POS_2 = 0.6;   // pinza girada de lado (botón A)
    private static final double MUNECA_PASO = 0.01;   // ajuste fino con dpad arriba/abajo

    @Override
    public void runOpMode() {
        // Los nombres deben coincidir con la configuración del Driver Hub
        DcMotor brazo = hardwareMap.get(DcMotor.class, "brazo");
        Servo giro = hardwareMap.get(Servo.class, "giro");
        Servo muneca = hardwareMap.get(Servo.class, "muneca");

        brazo.setDirection(DcMotorSimple.Direction.FORWARD);
        brazo.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        // BRAKE: al soltar el dpad el motor frena y se queda en su lugar
        brazo.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);

        double posicionGiro = GIRO_INICIAL;
        double posicionMuneca = MUNECA_POS_1;

        telemetry.addData("Estado", "Listo");
        telemetry.update();

        waitForStart();

        // El servo se mueve hasta que inicia el OpMode
        giro.setPosition(posicionGiro);
        muneca.setPosition(posicionMuneca);

        while (opModeIsActive()) {
            // ---------- MOTOR BRAZO (dpad) ----------
            double potencia;
            if (gamepad1.dpad_left) {
                potencia = -POTENCIA_BRAZO;   // gira a la izquierda mientras lo mantienes
            } else if (gamepad1.dpad_right) {
                potencia = POTENCIA_BRAZO;    // gira a la derecha mientras lo mantienes
            } else {
                potencia = 0;                 // sueltas el dpad y se detiene
            }
            brazo.setPower(potencia);

            // ---------- SERVO GIRO ----------
            // X / B: va directo a cada lado
            if (gamepad1.x) {
                posicionGiro = GIRO_POS_A;
            } else if (gamepad1.b) {
                posicionGiro = GIRO_POS_B;
            }
            // Bumpers: gira poco a poco mientras lo mantienes; al soltar se queda ahí
            if (gamepad1.left_bumper) {
                posicionGiro -= GIRO_PASO;
            } else if (gamepad1.right_bumper) {
                posicionGiro += GIRO_PASO;
            }
            posicionGiro = Range.clip(posicionGiro, GIRO_MIN, GIRO_MAX);
            giro.setPosition(posicionGiro);

            // ---------- SERVO MUÑECA ----------
            // Y / A: gira la pinza a cada posición
            if (gamepad1.y) {
                posicionMuneca = MUNECA_POS_1;
            } else if (gamepad1.a) {
                posicionMuneca = MUNECA_POS_2;
            }
            // Dpad arriba/abajo: ajuste fino mientras lo mantienes
            if (gamepad1.dpad_up) {
                posicionMuneca += MUNECA_PASO;
            } else if (gamepad1.dpad_down) {
                posicionMuneca -= MUNECA_PASO;
            }
            posicionMuneca = Range.clip(posicionMuneca, 0.0, 1.0);
            muneca.setPosition(posicionMuneca);

            telemetry.addData("Potencia brazo", potencia);
            telemetry.addData("Posicion giro", "%.2f", posicionGiro);
            telemetry.addData("Posicion muneca", "%.2f", posicionMuneca);
            telemetry.update();

            sleep(10);
        }

        brazo.setPower(0);
    }
}