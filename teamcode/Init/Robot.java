package org.firstinspires.ftc.teamcode.Init;

import com.qualcomm.hardware.lynx.LynxModule;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.Servo;

import org.firstinspires.ftc.robotcore.external.Telemetry;
import org.firstinspires.ftc.robotcore.external.navigation.CurrentUnit;

public class Robot {
    // Nombres en la configuración del Driver Hub
    public static final String INTAKE_NAME = "intake";
    public static final String OUTTAKE_NAME = "outtake";
    public static final String PLUMA_NAME = "pluma"; // servo de la pluma (sube/baja)

    public final Chassis chassis;
    public final DcMotorEx intake;   // DcMotorEx también es DcMotor: TLOP funciona igual
    public final DcMotorEx outtake;
    public final Servo pluma;

    public Robot(HardwareMap hardwareMap, Telemetry telemetry) {
        // Bulk reads: lee todos los sensores del hub en una sola llamada (loop más rápido)
        for (LynxModule hub : hardwareMap.getAll(LynxModule.class)) {
            hub.setBulkCachingMode(LynxModule.BulkCachingMode.AUTO);
        }

        chassis = new Chassis(hardwareMap, telemetry);

        // ---- Intake (sin encoder) ----
        intake = hardwareMap.get(DcMotorEx.class, INTAKE_NAME);
        intake.setDirection(DcMotorSimple.Direction.FORWARD);
        intake.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        intake.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);

        // ---- Outtake / flywheel (con encoder para control de velocidad) ----
        outtake = hardwareMap.get(DcMotorEx.class, OUTTAKE_NAME);
        outtake.setDirection(DcMotorSimple.Direction.FORWARD);
        outtake.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);
        outtake.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
        outtake.setMode(DcMotor.RunMode.RUN_USING_ENCODER);

        // ---- Pluma (servo que sube / baja) ----
        // tryGet: si la pluma NO está en la configuración, queda en null en vez de
        // tumbar todo el programa (así intake, outtake y chasis siguen funcionando).
        // Si sube cuando debería bajar, cambia FORWARD por REVERSE.
        pluma = hardwareMap.tryGet(Servo.class, PLUMA_NAME);
        if (pluma != null) pluma.setDirection(Servo.Direction.FORWARD);
    }

    /** Mueve la pluma a una posición (0.0 a 1.0). */
    public void setPluma(double posicion) {
        if (pluma != null) pluma.setPosition(posicion);
    }

    /** Texto para telemetría: dice si la pluma se encontró en la configuración. */
    public String estadoPluma() {
        return pluma != null ? "OK" : "NO CONFIGURADO";
    }

    /** Corriente del intake en amperes; si sube mucho, probablemente hay una pelota atorada. */
    public double getIntakeCurrent() {
        return intake.getCurrent(CurrentUnit.AMPS);
    }

    /** Apaga todos los mecanismos. Útil al final de TeleOp y Autónomo. */
    public void stopAll() {
        intake.setPower(0);
        outtake.setPower(0);
    }
}
