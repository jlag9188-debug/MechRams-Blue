package org.firstinspires.ftc.teamcode.Init;

import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.HardwareMap;
import org.firstinspires.ftc.robotcore.external.Telemetry;

// Clase que controla el chasis mecanum (4 motores) del robot FTC
public class Chassis {
    // Multiplicador global de velocidad: se aplica a TODAS las salidas de potencia.
    // Si lo bajas a 0.5, el robot se mueve a la mitad de velocidad en todo momento.
    public static final double SPEED = 1;

    // Referencias a los 4 motores del chasis (mecanum: cada rueda gira independiente)
    private final DcMotor rightFront, rightRear, leftFront, leftRear;
    static Telemetry telemetry; // Para mostrar datos en el Driver Station

    // Constructor: se ejecuta al crear el objeto Chassis, generalmente en el OpMode
    public Chassis(HardwareMap hardwareMap, Telemetry telemetry) {
        Chassis.telemetry = telemetry;

        // Se obtienen los motores por su nombre de configuración en el Robot Controller
        rightFront = hardwareMap.get(DcMotor.class, "RF"); // puerto 1
        rightRear  = hardwareMap.get(DcMotor.class, "RB"); // puerto 3
        leftFront  = hardwareMap.get(DcMotor.class, "LF"); // puerto 0
        leftRear   = hardwareMap.get(DcMotor.class, "LB"); // puerto 2

        // Se reinician los encoders a 0 (borra cualquier conteo previo)
        rightFront.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
        rightRear.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
        leftFront.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
        leftRear.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);

        // Se pone el modo "sin encoder": los motores giran solo con el valor de power,
        // sin que el firmware intente corregir velocidad usando el encoder
        rightFront.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        rightRear.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        leftFront.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        leftRear.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);

        // Modo freno: al poner power = 0, el motor resiste ser empujado
        // (en vez de girar libremente/"flotar")
        rightFront.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        rightRear.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        leftFront.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        leftRear.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
    }

    // Movimiento estilo "mecanum drive" con joystick: adelante/atrás, izq/der, giro,
    // todo combinado (permite moverse en cualquier dirección sin girar el robot)
    public void move2(double forwardPower, double leftPower, double turnPower) {
        // Se aplica una "zona muerta" (deadzone) a cada entrada para ignorar ruido del stick
        forwardPower = normalizeInput(forwardPower);
        leftPower = normalizeInput(-leftPower);   // se invierte el signo (ajuste de orientación del stick)
        turnPower = normalizeInput(-turnPower);   // igual, invertido

        // Fórmula clásica de mecanum: cada rueda combina las 3 componentes de movimiento
        double rf = -forwardPower + leftPower + turnPower;
        double rr = -forwardPower - leftPower + turnPower;
        double lf =  forwardPower + leftPower + turnPower;
        double lr =  forwardPower - leftPower + turnPower;

        // Se calcula el valor absoluto más grande (mínimo 1.0) para normalizar
        // así ninguna rueda pide más de 100% de potencia, pero se conserva la proporción entre ruedas
        double maxPower = Math.max(1.0, Math.abs(rf));
        maxPower = Math.max(maxPower, Math.abs(rr));
        maxPower = Math.max(maxPower, Math.abs(lf));
        maxPower = Math.max(maxPower, Math.abs(lr));

        // Se aplica la potencia final a cada motor, escalada por SPEED
        rightFront.setPower((rf / maxPower) * SPEED);
        rightRear.setPower((rr / maxPower) * SPEED);
        leftFront.setPower((lf / maxPower) * SPEED);
        leftRear.setPower((lr / maxPower) * SPEED);
    }

    // Deadzone: si el valor absoluto es menor a 0.1, se considera "sin intención" y se pone en 0
    // (evita que el robot se mueva solo por ruido eléctrico del joystick)
    // CORREGIDO: se eliminó el comentario desactualizado que decía "bajado de 0.2 a 0.05",
    // ya que el valor real usado en el código siempre fue 0.1.
    private double normalizeInput(double value) {
        return (Math.abs(value) < 0.1) ? 0 : value;
    }

    // CORREGIDO: se eliminó el método "countNonZero" porque no se usaba en ninguna
    // parte de la clase (código muerto). Si lo necesitas más adelante, dime y lo agrego de nuevo.

    // Convierte una distancia en pulgadas a "ticks" de encoder,
    // usando el diámetro de la llanta para sacar la circunferencia
    private int calculateTargetTicks(double distanceIn) {
        int ticksPerRevolution = 753; // ticks del encoder por vuelta completa de la llanta
        double wheelCircumference = (43.982 / 2.54); // 43.982 cm de circunferencia, convertido a pulgadas
        return (int) ((distanceIn / wheelCircumference) * ticksPerRevolution);
    }

    // Aplica la misma potencia a los 4 motores a la vez (útil en movimientos por encoder)
    private void setMotorPower(double power) {
        rightFront.setPower(power);
        rightRear.setPower(power);
        leftFront.setPower(power);
        leftRear.setPower(power);
    }

    // Regresa los motores al modo normal (con corrección de encoder)
    // después de terminar un movimiento por encoder
    private void resetEncoderMode() {
        rightFront.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        rightRear.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        leftFront.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        leftRear.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
    }

    // Imprime en telemetry la posición actual (en ticks) de cada motor — para debug
    // CORREGIDO: typo "leftLear" -> "leftRear" (no compilaba antes)
    public void logEncoderValues() {
        telemetry.addData("Right Front Position", rightFront.getCurrentPosition());
        telemetry.addData("Right Rear Position", rightRear.getCurrentPosition());
        telemetry.addData("Left Front Position", leftFront.getCurrentPosition());
        telemetry.addData("Left Rear Position", leftRear.getCurrentPosition());
        telemetry.update();
    }

    // Mueve el robot hacia adelante una distancia exacta usando encoders
    public void forwardEncoder(double distanceIn, double speed) {
        int targetTicks = calculateTargetTicks(distanceIn);

        // RF y RR restan ticks, LF y LR suman ticks → así las 4 ruedas giran "hacia adelante"
        // (los motores derechos están espejeados respecto a los izquierdos)
        rightFront.setTargetPosition(rightFront.getCurrentPosition() - targetTicks);
        rightRear.setTargetPosition(rightRear.getCurrentPosition() - targetTicks);
        leftFront.setTargetPosition(leftFront.getCurrentPosition() + targetTicks);
        leftRear.setTargetPosition(leftRear.getCurrentPosition() + targetTicks);

        // Modo "ir a posición": el motor se mueve solo hasta el target y se detiene
        rightFront.setMode(DcMotor.RunMode.RUN_TO_POSITION);
        rightRear.setMode(DcMotor.RunMode.RUN_TO_POSITION);
        leftFront.setMode(DcMotor.RunMode.RUN_TO_POSITION);
        leftRear.setMode(DcMotor.RunMode.RUN_TO_POSITION);

        setMotorPower(speed); // se le da la potencia (velocidad) con la que se moverá

        // Bucle bloqueante: espera hasta que TODOS los motores lleguen a su posición
        long lastLog = 0;
        while (rightFront.isBusy() && rightRear.isBusy() &&
                leftFront.isBusy() && leftRear.isBusy()) {
            long now = System.currentTimeMillis();
            if (now - lastLog > 200) { // cada 200ms se imprime telemetry (evita saturar el log)
                logEncoderValues();
                lastLog = now;
            }
        }

        setMotorPower(0);      // se detienen los motores
        resetEncoderMode();    // se regresa al modo normal
    }

    // Gira el robot a la derecha una distancia/ángulo dado en "ticks equivalentes"
    // Las 4 ruedas restan ticks → giran todas en el mismo sentido → el robot rota sobre su eje
    public void turnRightEncoder(double distanceIn, double speed) {
        int targetTicks = calculateTargetTicks(distanceIn);

        rightFront.setTargetPosition(rightFront.getCurrentPosition() - targetTicks);
        rightRear.setTargetPosition(rightRear.getCurrentPosition() - targetTicks);
        leftFront.setTargetPosition(leftFront.getCurrentPosition() - targetTicks);
        leftRear.setTargetPosition(leftRear.getCurrentPosition() - targetTicks);

        rightFront.setMode(DcMotor.RunMode.RUN_TO_POSITION);
        rightRear.setMode(DcMotor.RunMode.RUN_TO_POSITION);
        leftFront.setMode(DcMotor.RunMode.RUN_TO_POSITION);
        leftRear.setMode(DcMotor.RunMode.RUN_TO_POSITION);

        setMotorPower(speed);

        long lastLog = 0;
        while (rightFront.isBusy() && rightRear.isBusy() &&
                leftFront.isBusy() && leftRear.isBusy()) {
            long now = System.currentTimeMillis();
            if (now - lastLog > 200) {
                logEncoderValues();
                lastLog = now;
            }
        }

        setMotorPower(0);
        resetEncoderMode();
    }

    // Movimiento lateral (strafe) hacia la izquierda una distancia exacta usando encoders
    // Combinación diagonal típica del mecanum: RF y LR van un sentido, RR y LF el otro
    public void leftRunEncoder(double distanceIn, double speed) {
        int targetTicks = calculateTargetTicks(distanceIn);

        rightFront.setTargetPosition(rightFront.getCurrentPosition() - targetTicks);
        rightRear.setTargetPosition(rightRear.getCurrentPosition() + targetTicks);
        leftFront.setTargetPosition(leftFront.getCurrentPosition() - targetTicks);
        leftRear.setTargetPosition(leftRear.getCurrentPosition() + targetTicks);

        rightFront.setMode(DcMotor.RunMode.RUN_TO_POSITION);
        rightRear.setMode(DcMotor.RunMode.RUN_TO_POSITION);
        leftFront.setMode(DcMotor.RunMode.RUN_TO_POSITION);
        leftRear.setMode(DcMotor.RunMode.RUN_TO_POSITION);

        setMotorPower(speed);

        long lastLog = 0;
        while (rightFront.isBusy() && rightRear.isBusy() &&
                leftFront.isBusy() && leftRear.isBusy()) {
            long now = System.currentTimeMillis();
            if (now - lastLog > 200) {
                logEncoderValues();
                lastLog = now;
            }
        }

        setMotorPower(0);
        resetEncoderMode();
    }

    // Movimiento simple hacia adelante SIN encoder (a lazo abierto, solo potencia directa)
    // Se usa normalmente en teleop con joystick para adelante/atrás recto
    public void forward(double power) {
        rightFront.setPower(-power * SPEED);
        rightRear.setPower(-power * SPEED);
        leftFront.setPower(power * SPEED);
        leftRear.setPower(power * SPEED);
    }

    // Gira el robot sobre su propio eje (sin encoder), sin importar velocidad exacta
    public void turnRight(double power) {
        rightFront.setPower(-power * SPEED);
        rightRear.setPower(-power * SPEED);
        leftFront.setPower(-power * SPEED);
        leftRear.setPower(-power * SPEED);
    }

    // Movimiento lateral (strafe) sin encoder
    public void leftRun(double power) {
        rightFront.setPower(-power * SPEED);
        rightRear.setPower(power * SPEED);
        leftFront.setPower(-power * SPEED);
        leftRear.setPower(power * SPEED);
    }

    // Detiene por completo el chasis (potencia 0 en las 4 ruedas)
    public void stopChassis() {
        rightFront.setPower(0);
        rightRear.setPower(0);
        leftFront.setPower(0);
        leftRear.setPower(0);
    }
}