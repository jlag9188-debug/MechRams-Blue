
package org.firstinspires.ftc.teamcode.Autonomo;

import com.qualcomm.hardware.gobilda.GoBildaPinpointDriver;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;

import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
import org.firstinspires.ftc.robotcore.external.navigation.Pose2D;

@Autonomous(name = "Odometry Test", group = "Test")
public class OdometryTest extends LinearOpMode {

    private GoBildaPinpointDriver pinpoint;

    // Offsets del robot (mm)
    private static final double X_OFFSET = -190;
    private static final double Y_OFFSET = -230;

    @Override
    public void runOpMode() {

        // 1. Inicializar Pinpoint
        pinpoint = hardwareMap.get(
                GoBildaPinpointDriver.class, "pinpoint"
        );

        // 2. Configurar posición de los pods
        pinpoint.setOffsets(
                X_OFFSET,
                Y_OFFSET,
                DistanceUnit.MM
        );

        // 3. Configurar resolución de encoders
        pinpoint.setEncoderResolution(
                GoBildaPinpointDriver.GoBildaOdometryPods.goBILDA_4_BAR_POD
        );

        // 4. Configurar direcciones
        pinpoint.setEncoderDirections(
                GoBildaPinpointDriver.EncoderDirection.FORWARD,
                GoBildaPinpointDriver.EncoderDirection.FORWARD
        );

        telemetry.addLine("PINPOINT INITIALIZED");
        telemetry.addLine("Waiting for START...");
        telemetry.addLine("Keep robot stationary during calibration.");
        telemetry.update();

        waitForStart();

        if (isStopRequested()) return;

        // 5. Reiniciar posición y calibrar IMU
        pinpoint.resetPosAndIMU();

        sleep(300);

        // 6. Leer información continuamente
        while (opModeIsActive()) {

            pinpoint.update();

            Pose2D position = pinpoint.getPosition();

            double x = position.getX(DistanceUnit.MM);
            double y = position.getY(DistanceUnit.MM);
            double heading = position.getHeading(AngleUnit.DEGREES);

            telemetry.addLine("===== PINPOINT DATA =====");

            telemetry.addData("X Position", "%.2f mm", x);
            telemetry.addData("Y Position", "%.2f mm", y);
            telemetry.addData("Heading", "%.2f degrees", heading);

            telemetry.addLine("-------------------------");

            telemetry.addData("X Position", "%.2f in",
                    position.getX(DistanceUnit.INCH));

            telemetry.addData("Y Position", "%.2f in",
                    position.getY(DistanceUnit.INCH));

            telemetry.addLine("-------------------------");
            telemetry.addLine("ODOMETRY RUNNING");

            telemetry.update();
        }
    }
}
