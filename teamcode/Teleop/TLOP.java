package org.firstinspires.ftc.teamcode.Teleop;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.PIDFCoefficients;

import org.firstinspires.ftc.teamcode.Init.Robot;

@TeleOp
public class TLOP extends LinearOpMode {

    public static double INTAKE_POWER = 1.0;

    public static double PID_P = 10.0;
    public static double PID_I = 0.0;
    public static double PID_D = 0.0;
    public static double PID_F = 12.0;

    public static double FLYWHEEL_VELOCITY = 750.0;

    public static double MAX_MOTOR_VELOCITY = 2800.0;

    public static double TUNE_STEP = 25.0;

    public static double PLUMA_CERRADA = 0.0;
    public static double PLUMA_ABIERTA = 0.13;

    private boolean outtakeOn = false;

    private boolean prevDpadUp = false;
    private boolean prevDpadDown = false;

    private double plumaPos = PLUMA_CERRADA;

    @Override
    public void runOpMode() {
        Robot robot = new Robot(hardwareMap, telemetry);

        robot.intake.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        robot.intake.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);

        robot.outtake.setDirection(DcMotorSimple.Direction.FORWARD);

        robot.outtake.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        PIDFCoefficients pidf = new PIDFCoefficients(PID_P, PID_I, PID_D, PID_F);
        robot.outtake.setPIDFCoefficients(DcMotor.RunMode.RUN_USING_ENCODER, pidf);
        robot.outtake.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);

        waitForStart();

        plumaPos = PLUMA_CERRADA;
        robot.setPluma(plumaPos);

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

            plumaPos = btnY ? PLUMA_ABIERTA : PLUMA_CERRADA;
            robot.setPluma(plumaPos);

            double targetVelocity = clampVel(FLYWHEEL_VELOCITY);
            if (outtakeOn) {
                robot.outtake.setVelocity(targetVelocity);
            } else {
                robot.outtake.setPower(0);
            }
            
            telemetry.addData("Pluma", "%s (%.2f) - %s",
                    plumaPos == PLUMA_ABIERTA ? "ABIERTA" : "CERRADA", plumaPos, robot.estadoPluma());
            telemetry.update();
        }

        robot.outtake.setPower(0);
        robot.intake.setPower(0);
    }

    private double clampVel(double v) {
        return Math.max(0, Math.min(v, MAX_MOTOR_VELOCITY));
    }
}
