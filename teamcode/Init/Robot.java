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
    public static final String INTAKE_NAME = "intake";
    public static final String OUTTAKE_NAME = "outtake";
    public static final String PLUMA_NAME = "pluma";
    public static final String LUZ_NAME = "luz";

    // goBILDA RGB Indicator Light: se controla como servo, cada posicion es un color
    public static double LUZ_ROJO = 0.279;
    public static double LUZ_VERDE = 0.500;

    // goBILDA serie 5000: el encoder da 28 ticks por vuelta del MOTOR (antes de cualquier caja).
    public static double FLYWHEEL_TICKS_POR_VUELTA = 28.0;
    // Vueltas del flywheel por cada vuelta del motor. 1.0 = directo.
    // Si hay engranes/banda: dientes del motor / dientes del flywheel (ej. 20/40 = 0.5).
    public static double FLYWHEEL_RELACION = 1.0;

    public final Chassis chassis;
    public final DcMotorEx intake;
    public final DcMotorEx outtake;
    public final Servo pluma;
    public final Servo luz;

    public Robot(HardwareMap hardwareMap, Telemetry telemetry) {
        for (LynxModule hub : hardwareMap.getAll(LynxModule.class)) {
            hub.setBulkCachingMode(LynxModule.BulkCachingMode.AUTO);
        }

        chassis = new Chassis(hardwareMap, telemetry);

        intake = hardwareMap.get(DcMotorEx.class, INTAKE_NAME);
        intake.setDirection(DcMotorSimple.Direction.FORWARD);
        intake.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        intake.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);

        outtake = hardwareMap.get(DcMotorEx.class, OUTTAKE_NAME);
        outtake.setDirection(DcMotorSimple.Direction.FORWARD);
        outtake.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);
        outtake.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
        outtake.setMode(DcMotor.RunMode.RUN_USING_ENCODER);

        pluma = hardwareMap.tryGet(Servo.class, PLUMA_NAME);
        luz = hardwareMap.tryGet(Servo.class, LUZ_NAME);
        // Nombres de todos los servos de la configuracion activa (para diagnosticar nombres)
        servosConfigurados = hardwareMap.getAllNames(Servo.class).toString();
    }

    private final String servosConfigurados;

    public void setLuz(double color) {
        if (luz != null) luz.setPosition(color);
    }

    public String estadoLuz() {
        return luz != null ? "OK" : "NO CONFIGURADO - servos que ve el robot: " + servosConfigurados;
    }

    public void setPluma(double posicion) {
        if (pluma != null) pluma.setPosition(posicion);
    }

    public String estadoPluma() {
        return pluma != null ? "OK" : "NO CONFIGURADO";
    }

    /** getVelocity() da TICKS por segundo, no RPM. Esto lo convierte a RPM del motor. */
    public double getOuttakeMotorRPM() {
        return outtake.getVelocity() * 60.0 / FLYWHEEL_TICKS_POR_VUELTA;
    }

    /** RPM reales de la rueda del flywheel (aplica la relación de engranes/banda). */
    public double getFlywheelRPM() {
        return getOuttakeMotorRPM() * FLYWHEEL_RELACION;
    }

    public double getIntakeCurrent() {
        return intake.getCurrent(CurrentUnit.AMPS);
    }

    public void stopAll() {
        intake.setPower(0);
        outtake.setPower(0);
    }
}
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
    public static final String INTAKE_NAME = "intake";
    public static final String OUTTAKE_NAME = "outtake";
    public static final String PLUMA_NAME = "pluma";
    public static final String LUZ_NAME = "luz";

    // goBILDA RGB Indicator Light: se controla como servo, cada posicion es un color
    public static double LUZ_ROJO = 0.279;
    public static double LUZ_VERDE = 0.500;

    // goBILDA serie 5000: el encoder da 28 ticks por vuelta del MOTOR (antes de cualquier caja).
    public static double FLYWHEEL_TICKS_POR_VUELTA = 28.0;
    // Vueltas del flywheel por cada vuelta del motor. 1.0 = directo.
    // Si hay engranes/banda: dientes del motor / dientes del flywheel (ej. 20/40 = 0.5).
    public static double FLYWHEEL_RELACION = 1.0;

    public final Chassis chassis;
    public final DcMotorEx intake;
    public final DcMotorEx outtake;
    public final Servo pluma;
    public final Servo luz;

    public Robot(HardwareMap hardwareMap, Telemetry telemetry) {
        for (LynxModule hub : hardwareMap.getAll(LynxModule.class)) {
            hub.setBulkCachingMode(LynxModule.BulkCachingMode.AUTO);
        }

        chassis = new Chassis(hardwareMap, telemetry);

        intake = hardwareMap.get(DcMotorEx.class, INTAKE_NAME);
        intake.setDirection(DcMotorSimple.Direction.FORWARD);
        intake.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        intake.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);

        outtake = hardwareMap.get(DcMotorEx.class, OUTTAKE_NAME);
        outtake.setDirection(DcMotorSimple.Direction.FORWARD);
        outtake.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);
        outtake.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
        outtake.setMode(DcMotor.RunMode.RUN_USING_ENCODER);

        pluma = hardwareMap.tryGet(Servo.class, PLUMA_NAME);
        luz = hardwareMap.tryGet(Servo.class, LUZ_NAME);
    }

    public void setLuz(double color) {
        if (luz != null) luz.setPosition(color);
    }

    public String estadoLuz() {
        return luz != null ? "OK" : "NO CONFIGURADO";
    }

    public void setPluma(double posicion) {
        if (pluma != null) pluma.setPosition(posicion);
    }

    public String estadoPluma() {
        return pluma != null ? "OK" : "NO CONFIGURADO";
    }

    /** getVelocity() da TICKS por segundo, no RPM. Esto lo convierte a RPM del motor. */
    public double getOuttakeMotorRPM() {
        return outtake.getVelocity() * 60.0 / FLYWHEEL_TICKS_POR_VUELTA;
    }

    /** RPM reales de la rueda del flywheel (aplica la relación de engranes/banda). */
    public double getFlywheelRPM() {
        return getOuttakeMotorRPM() * FLYWHEEL_RELACION;
    }

    public double getIntakeCurrent() {
        return intake.getCurrent(CurrentUnit.AMPS);
    }

    public void stopAll() {
        intake.setPower(0);
        outtake.setPower(0);
    }
}
