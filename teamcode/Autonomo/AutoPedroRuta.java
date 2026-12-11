package org.firstinspires.ftc.teamcode.Autonomo;

import com.pedropathing.follower.Follower;
import com.pedropathing.geometry.BezierLine;
import com.pedropathing.geometry.Pose;
import com.pedropathing.paths.PathChain;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.teamcode.pedroPathing.Constants;

/**
 * Autónomo con Pedro Pathing + Pinpoint:
 *   1) 32 pulgadas a la IZQUIERDA
 *   2) 87 pulgadas al FRENTE
 *   3) 25 pulgadas a la IZQUIERDA
 * El robot mantiene siempre el mismo ángulo (no gira).
 *
 * Coordenadas de Pedro: con heading 0, +X = frente del robot y +Y = izquierda del robot.
 */
@Autonomous(name = "AutoPedroRuta", group = "Autonomo")
public class AutoPedroRuta extends LinearOpMode {

    // ===== Distancias (pulgadas) =====
    public static double IZQUIERDA_1 = 32.0;
    public static double ADELANTE    = 87.0;
    public static double IZQUIERDA_2 = 25.0;

    // Tiempo máximo por paso (seguridad, por si se atora)
    public static double TIEMPO_MAX_PASO = 6.0;

    private static final double HEADING = 0.0;

    // Poses
    private final Pose inicio = new Pose(0, 0, HEADING);
    private final Pose punto1 = new Pose(0, IZQUIERDA_1, HEADING);
    private final Pose punto2 = new Pose(ADELANTE, IZQUIERDA_1, HEADING);
    private final Pose punto3 = new Pose(ADELANTE, IZQUIERDA_1 + IZQUIERDA_2, HEADING);

    private Follower follower;

    @Override
    public void runOpMode() {
        follower = Constants.createFollower(hardwareMap);
        follower.setStartingPose(inicio);

        PathChain paso1 = linea(inicio, punto1);
        PathChain paso2 = linea(punto1, punto2);
        PathChain paso3 = linea(punto2, punto3);

        while (opModeInInit()) {
            follower.update();
            telemetry.addLine("Listo. Ruta: 32\" izq -> 87\" frente -> 25\" izq");
            mostrarPose();
            telemetry.update();
        }
        if (isStopRequested()) return;

        seguir(paso1, "Paso 1: izquierda 32\"");
        seguir(paso2, "Paso 2: frente 87\"");
        seguir(paso3, "Paso 3: izquierda 25\"");

        // Se queda sosteniendo la posición final hasta que termine el autónomo
        while (opModeIsActive()) {
            follower.update();
            telemetry.addLine("Ruta terminada");
            mostrarPose();
            telemetry.update();
        }
    }

    private PathChain linea(Pose desde, Pose hasta) {
        return follower.pathBuilder()
                .addPath(new BezierLine(desde, hasta))
                .setConstantHeadingInterpolation(HEADING)
                .build();
    }

    private void seguir(PathChain camino, String nombre) {
        if (!opModeIsActive()) return;
        follower.followPath(camino, true); // true = sostener posición al terminar
        ElapsedTime timer = new ElapsedTime();
        while (opModeIsActive() && follower.isBusy() && timer.seconds() < TIEMPO_MAX_PASO) {
            follower.update();
            telemetry.addLine(nombre);
            mostrarPose();
            telemetry.update();
        }
    }

    private void mostrarPose() {
        Pose p = follower.getPose();
        telemetry.addData("X (frente)", "%.1f", p.getX());
        telemetry.addData("Y (izquierda)", "%.1f", p.getY());
        telemetry.addData("Heading (deg)", "%.1f", Math.toDegrees(p.getHeading()));
    }
}
