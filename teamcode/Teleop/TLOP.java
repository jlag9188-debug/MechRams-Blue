package org.firstinspires.ftc.teamcode.Teleop;

import com.bylazar.configurables.annotations.Configurable;
import com.bylazar.telemetry.PanelsTelemetry;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.pedropathing.control.PIDFCoefficients;
import com.pedropathing.control.PIDFController;

import org.firstinspires.ftc.teamcode.Init.Robot;

@TeleOp
@Configurable
public class TLOP extends LinearOpMode {

    public static double INTAKE_POWER = 1.0;

    public static double OUTTAKE_KV = 0.00036;
    public static PIDFCoefficients outtakeCoefficients = new PIDFCoefficients(0.006, 0, 0, 0);

    public static double FLYWHEEL_VELOCITY = 1025.0;

    public static double MAX_MOTOR_VELOCITY = 2800.0;

    public static double TUNE_STEP = 25.0;

    public static double PLUMA_ABIERTA = 0.0;
    public static double PLUMA_CERRADA = 0.13;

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
        waitForStart();
        robot.pluma.setPosition(0);
        plumaPos = 0;

        while (!isStopRequested() && opModeIsActive()) {
            double speed = 1;

            robot.chassis.move2(
                    gamepad1.left_stick_y * speed,
                    gamepad1.left_stick_x * speed,
                    gamepad1.right_stick_x * speed
            );

            boolean btnA      = gamepad2.a;
            boolean btnB      = gamepad2.b;
            boolean btnX      = gamepad2.x;
            boolean btnY      = gamepad2.y;
            boolean bumperDer = gamepad2.right_bumper;
            boolean bumperIzq = gamepad2.left_bumper;
            boolean dpadUp    = gamepad2.dpad_up;
            boolean dpadDown  = gamepad2.dpad_down;

            if (btnA) {
                robot.intake.setPower(INTAKE_POWER);
            } else if (btnB) {
                robot.intake.setPower(-INTAKE_POWER);
            } else {
                robot.intake.setPower(0);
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
            // luz: verde = pluma abierta, rojo = pluma cerrada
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

    private double clampVel(double v) {
        return Math.max(0, Math.min(v, MAX_MOTOR_VELOCITY));
    }
}