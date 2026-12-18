package org.firstinspires.ftc.teamcode.Init;

import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.HardwareMap;
import org.firstinspires.ftc.robotcore.external.Telemetry;

public class Chassis {
    public static final double SPEED = 1;

    private final DcMotorEx rightFront, rightRear, leftFront, leftRear;
    static Telemetry telemetry;

    public Chassis(HardwareMap hardwareMap, Telemetry telemetry) {
        Chassis.telemetry = telemetry;

        rightFront = hardwareMap.get(DcMotorEx.class, "RF");
        rightRear  = hardwareMap.get(DcMotorEx.class, "RB");
        leftFront  = hardwareMap.get(DcMotorEx.class, "LF");
        leftRear   = hardwareMap.get(DcMotorEx.class, "LB");

        rightFront.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
        rightRear.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
        leftFront.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
        leftRear.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);

        rightFront.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        rightRear.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        leftFront.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        leftRear.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);

        rightFront.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        rightRear.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        leftFront.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        leftRear.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
    }

    public void move2(double forwardPower, double leftPower, double turnPower) {
        mover(normalizeInput(forwardPower), normalizeInput(leftPower), normalizeInput(turnPower));
    }

    /**
     * Igual que move2 (mismos signos) pero SIN zona muerta, para correcciones chiquitas
     * como el heading hold, que move2 borraría por ser menores a 0.1.
     */
    public void mover(double forwardPower, double leftPower, double turnPower) {
        leftPower = -leftPower;
        turnPower = -turnPower;

        double rf = -forwardPower + leftPower + turnPower;
        double rr = -forwardPower - leftPower + turnPower;
        double lf =  forwardPower + leftPower + turnPower;
        double lr =  forwardPower - leftPower + turnPower;

        double maxPower = Math.max(1.0, Math.abs(rf));
        maxPower = Math.max(maxPower, Math.abs(rr));
        maxPower = Math.max(maxPower, Math.abs(lf));
        maxPower = Math.max(maxPower, Math.abs(lr));

        ultRf = (rf / maxPower) * SPEED;
        ultRr = (rr / maxPower) * SPEED;
        ultLf = (lf / maxPower) * SPEED;
        ultLr = (lr / maxPower) * SPEED;

        rightFront.setPower(ultRf);
        rightRear.setPower(ultRr);
        leftFront.setPower(ultLf);
        leftRear.setPower(ultLr);
    }

    // Última potencia que move2 le mandó a cada motor (para el freno)
    private double ultRf, ultRr, ultLf, ultLr;

    private double normalizeInput(double value) {
        return (Math.abs(value) < 0.1) ? 0 : value;
    }

    private int calculateTargetTicks(double distanceIn) {
        int ticksPerRevolution = 753;
        double wheelCircumference = (43.982 / 2.54);
        return (int) ((distanceIn / wheelCircumference) * ticksPerRevolution);
    }

    private void setMotorPower(double power) {
        rightFront.setPower(power);
        rightRear.setPower(power);
        leftFront.setPower(power);
        leftRear.setPower(power);
    }

    private void resetEncoderMode() {
        rightFront.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        rightRear.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        leftFront.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        leftRear.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
    }

    public void logEncoderValues() {
        telemetry.addData("Right Front Position", rightFront.getCurrentPosition());
        telemetry.addData("Right Rear Position", rightRear.getCurrentPosition());
        telemetry.addData("Left Front Position", leftFront.getCurrentPosition());
        telemetry.addData("Left Rear Position", leftRear.getCurrentPosition());
        telemetry.update();
    }

    public void forwardEncoder(double distanceIn, double speed) {
        int targetTicks = calculateTargetTicks(distanceIn);

        rightFront.setTargetPosition(rightFront.getCurrentPosition() - targetTicks);
        rightRear.setTargetPosition(rightRear.getCurrentPosition() - targetTicks);
        leftFront.setTargetPosition(leftFront.getCurrentPosition() + targetTicks);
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

    public void forward(double power) {
        rightFront.setPower(-power * SPEED);
        rightRear.setPower(-power * SPEED);
        leftFront.setPower(power * SPEED);
        leftRear.setPower(power * SPEED);
    }

    public void turnRight(double power) {
        rightFront.setPower(-power * SPEED);
        rightRear.setPower(-power * SPEED);
        leftFront.setPower(-power * SPEED);
        leftRear.setPower(-power * SPEED);
    }

    public void leftRun(double power) {
        rightFront.setPower(-power * SPEED);
        rightRear.setPower(power * SPEED);
        leftFront.setPower(-power * SPEED);
        leftRear.setPower(power * SPEED);
    }

    /**
     * Contra-pulso para frenar: le manda a cada motor lo contrario de lo último que move2 le mandó,
     * multiplicado por "fuerza". Frena las 4 llantas en cualquier dirección y no necesita encoders.
     */
    public void contraPulso(double fuerza) {
        rightFront.setPower(-ultRf * fuerza);
        rightRear.setPower(-ultRr * fuerza);
        leftFront.setPower(-ultLf * fuerza);
        leftRear.setPower(-ultLr * fuerza);
    }

    public void stopChassis() {
        rightFront.setPower(0);
        rightRear.setPower(0);
        leftFront.setPower(0);
        leftRear.setPower(0);
    }
}
