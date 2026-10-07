package org.firstinspires.ftc.teamcode.Autonomo;

import com.pedropathing.follower.Follower;
import com.pedropathing.geometry.BezierLine;
import com.pedropathing.geometry.Pose;
import com.pedropathing.paths.PathChain;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import org.firstinspires.ftc.teamcode.pedroPathing.Constants;
/*/
 * Para agregar un tramo nuevo:
 *   1. Agrega una Pose nueva en la sección "POSES".
 *   2. Agrega un PathChain nuevo en la sección "RUTAS" y constrúyanlo en construirRutas().
 *   3. Agrega un case nuevo en el switch de loop() que siga al último.
 */
@Autonomous(name = "PlantillaAutonomoPedro")
public class PlantillaAutonomoPedro extends OpMode {

    private Follower follower;
    private int estado = 0;

    // ===== POSES =====
    // Agrega aquí cada punto importante de su rutina (inicio, recolección, tiro, parking, etc.)
    private final Pose inicio = new Pose(0, 0, 0);
    private final Pose puntoA = new Pose(24, 24, Math.toRadians(90));
    private final Pose puntoB = new Pose(48, 24, Math.toRadians(0));

    // ===== RUTAS =====
    // Un PathChain por cada tramo entre dos poses
    private PathChain irAPuntoA, irAPuntoB;

    @Override
    public void init() {
        follower = Constants.createFollower(hardwareMap);
        follower.setStartingPose(inicio);
        construirRutas();
    }

    private void construirRutas() {
        irAPuntoA = follower.pathBuilder()
                .addPath(new BezierLine(inicio, puntoA))
                .setLinearHeadingInterpolation(inicio.getHeading(), puntoA.getHeading())
                .build();

        irAPuntoB = follower.pathBuilder()
                .addPath(new BezierLine(puntoA, puntoB))
                .setLinearHeadingInterpolation(puntoA.getHeading(), puntoB.getHeading())
                .build();
    }

    @Override
    public void start() {
        follower.followPath(irAPuntoA);
        estado = 0;
    }

    @Override
    public void loop() {
        follower.update();

        switch (estado) {
            case 0:
                if (!follower.isBusy()) {
                    // TODO: acción al llegar al puntoA (ej: bajar intake, disparar, etc.)
                    follower.followPath(irAPuntoB);
                    estado = 1;
                }
                break;

            case 1:
                if (!follower.isBusy()) {
                    // TODO: acción al llegar al puntoB
                    estado = 2;
                }
                break;

            case 2:
                // Rutina terminada
                break;
        }

        telemetry.addData("Estado", estado);
        telemetry.addData("Pose", follower.getPose());
        telemetry.update();
    }
}