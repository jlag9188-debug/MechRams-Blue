package org.firstinspires.ftc.teamcode.pedroPathing;

import com.pedropathing.follower.Follower;
import com.pedropathing.follower.FollowerConstants;
import com.pedropathing.ftc.FollowerBuilder;
import com.pedropathing.ftc.drivetrains.MecanumConstants;
import com.pedropathing.ftc.localization.constants.PinpointConstants;
import com.pedropathing.paths.PathConstraints;
import com.qualcomm.hardware.gobilda.GoBildaPinpointDriver;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.HardwareMap;
import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;

public class Constants {
    public static FollowerConstants followerConstants = new FollowerConstants()
            //===== Calibrar segun el peso del robot =====
            .mass(5.1)
            .forwardZeroPowerAcceleration(4.5)//Valores temporales
            .lateralZeroPowerAcceleration(3.2);
    public static MecanumConstants driveConstants = new MecanumConstants()
            .maxPower(1)
            .leftFrontMotorName("LF")//Cambiar nombres dependiendo de como las tengamos nosotros en el driver
            .leftRearMotorName("LB")
            .rightFrontMotorName("RF")
            .rightRearMotorName("RB")
            .leftFrontMotorDirection(DcMotorSimple.Direction.REVERSE)
            .leftRearMotorDirection(DcMotorSimple.Direction.REVERSE)
            .rightFrontMotorDirection(DcMotorSimple.Direction.FORWARD)
            .rightRearMotorDirection(DcMotorSimple.Direction.FORWARD)
            .xVelocity(3.5)
            .yVelocity(4.3);//Valores Temporales necesita probarse

    public static PinpointConstants localizerConstants = new PinpointConstants()
            .forwardPodY(-182/2.54) // Medir distancia de las (del centro de ella) LLANTAS MUERTAS AL CENTRO DEL ROBOT para estas 2 medidas
            .strafePodX(-196/2.54) //Estas medidas son las del Coach Pratt el había medido en mm por eso se ven así
            .distanceUnit(DistanceUnit.MM)// Esta también se puede cambiar dependiendo de la medida que quieran usar creoo porque capaz y es a fuerzas en INCH :)
            .hardwareMapName("pinpoint") //Asegurarse de que se llame igual en el driver yyy conectar en (creo) IATC port 3
            //Aquí hizo algo chistoso porque el tiene algo custom entonces cambió la siguiente línea por otra cosita pero según yo en nuestro caso no es necesario :/
            .encoderResolution(GoBildaPinpointDriver.GoBildaOdometryPods.goBILDA_4_BAR_POD)
            //Testear para ver que direcciones son
            .forwardEncoderDirection(GoBildaPinpointDriver.EncoderDirection.FORWARD)
            .strafeEncoderDirection(GoBildaPinpointDriver.EncoderDirection.FORWARD);

    public static PathConstraints pathConstraints = new PathConstraints(0.99, 100, 1, 1);

    public static Follower createFollower(HardwareMap hardwareMap) {
        return new FollowerBuilder(followerConstants, hardwareMap)
                .pinpointLocalizer(localizerConstants)
                .pathConstraints(pathConstraints)
                .mecanumDrivetrain(driveConstants)
                .build();
    }
}
