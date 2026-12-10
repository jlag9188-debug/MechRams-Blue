package org.firstinspires.ftc.teamcode.Init;

import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.HardwareMap;
import org.firstinspires.ftc.robotcore.external.Telemetry;

public class Chassis {
    public static final double SPEED = 1;

    private final DcMotor rightFront, rightRear, leftFront, leftRear;
    static Telemetry telemetry;

    public Chassis(HardwareMap hardwareMap, Telemetry telemetry) {
        Chassis.telemetry = telemetry;

        rightFront = hardwareMap.get(DcMotor.class, "RF");
        rightRear  = hardwareMap.get(DcMotor.class, "RB");
        leftFront  = hardwareMap.get(DcMotor.class, "LF");
        leftRear   = hardwareMap.get(DcMotor.class, "LB");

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
        forwardPower = normalizeInput(forwardPower);
        leftPower = normalizeInput(-leftPower);
        turnPower = normalizeInput(-turnPower);

        double rf = -forwardPower + leftPower + turnPower;
        double rr = -forwardPower - leftPower + turnPower;
        double lf =  forwardPower + leftPower + turnPower;
        double lr =  forwardPower - leftPower + turnPower;

        double maxPower = Math.max(1.0, Math.abs(rf));
        maxPower = Math.max(maxPower, Math.abs(rr));
        maxPower = Math.max(maxPower, Math.abs(lf));
        maxPower = Math.max(maxPower, Math.abs(lr));

        rightFront.setPower((rf / maxPower) * SPEED);
        rightRear.setPower((rr / maxPower) * SPEED);
        leftFront.setPower((lf / maxPower) * SPEED);
        leftRear.setPower((lr / maxPower) * SPEED);
    }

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

    public void stopChassis() {
        rightFront.setPower(0);
        rightRear.setPower(0);
        leftFront.setPower(0);
        leftRear.setPower(0);
    }
}
