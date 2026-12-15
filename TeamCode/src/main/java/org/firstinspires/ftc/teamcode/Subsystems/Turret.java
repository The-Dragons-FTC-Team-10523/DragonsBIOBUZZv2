package org.firstinspires.ftc.teamcode.Subsystems;

import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.PIDFCoefficients;
import com.qualcomm.robotcore.hardware.Servo;

import org.firstinspires.ftc.robotcore.external.Telemetry;
import org.firstinspires.ftc.teamcode.Utilities.ServoGroup;
import org.firstinspires.ftc.teamcode.Utilities.RobotUtils;



public class Turret {
    public DcMotorEx flyPollen, flyNectar;
    public Servo pollenServo1, pollenServo2;
    public Servo nectarServo1, nectarServo2;
    public ServoGroup pollenServos, nectarServos;
    public PIDFCoefficients pollenPID, nectarPID;

    //distance regulation OoOoOoOoOoOoO
    double targetPollenRPM;
    double targetNectarRPM;
    public static final double defaultManualPollenRPM = 4500.0;
    static final double[] pollenDistTable = {20, 40, 60, 80, 100, 120};              // inches
    static final double[] pollenRPMTable  = {4250, 4250, 4250, 4250, 4250, 4250};    // replace with measured values

    static final double defaultManualNectarRPM = 4500.0;
    static final double[] nectarDistTable= {20, 40, 60, 80, 100, 120};              // inches
    static final double[] nectarRPMTable  = {4000, 4000, 4000, 4000, 4000, 4000};    // replace with measured values

    public static final double defaultAutoDistanceIN = 60.0;
    public static final double ticksPerREV= 28.0;
    public static final double maxTicksPerSec = 2800.0;
    public static final double maxFlywheelRPM = (maxTicksPerSec / ticksPerREV) * 60.0; // 6000
    public static final double maxFlywheelRPS = (maxFlywheelRPM/ 60.0) * ticksPerREV;
    private double rpmOffset = 0.0;
    public Turret(HardwareMap hardwareMap) {
        pollenPID = new PIDFCoefficients(1, 1, 1, 1);
        nectarPID = new PIDFCoefficients(1, 1, 1, 1);
        flyPollen = hardwareMap.tryGet(DcMotorEx.class, "flyPollen");
        flyNectar = hardwareMap.tryGet(DcMotorEx.class, "flyNectar");
        if (flyPollen != null) {flyPollen.setDirection(DcMotorSimple.Direction.FORWARD);}
        if (flyNectar != null) {flyNectar.setDirection(DcMotorSimple.Direction.FORWARD);}
        pollenServo1 = hardwareMap.tryGet(Servo.class, "pollenServo1");
        pollenServo2 = hardwareMap.tryGet(Servo.class, "pollenServo2");
        nectarServo1 = hardwareMap.tryGet(Servo.class, "nectarServo1");
        nectarServo2 = hardwareMap.tryGet(Servo.class, "nectarServo2");
        pollenServos = new ServoGroup(pollenServo1, pollenServo2);
        nectarServos = new ServoGroup(nectarServo1, nectarServo2);


        pollenServos.setPwmRange(500, 2500);
        nectarServos.setPwmRange(500, 2500);
    }
    public void initiateFlywheels() {
        if (flyPollen != null) {
            flyPollen.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);
            flyPollen.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
            flyPollen.setDirection(DcMotorSimple.Direction.REVERSE);
            flyPollen.setVelocityPIDFCoefficients(10.0, 0.0, 0.0, 12.0);
        }
        if (flyNectar != null) {
            flyNectar.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);
            flyNectar.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
            flyNectar.setDirection(DcMotorSimple.Direction.REVERSE);
            flyNectar.setVelocityPIDFCoefficients(10.0, 0.0, 0.0, 12.0);
        }
    }
    public void pollenShoot(boolean autoDistanceMode){
        double basePollenRPM = autoDistanceMode
                ? calculateRPMFromDistance(defaultAutoDistanceIN, pollenDistTable, pollenRPMTable)
                : defaultManualPollenRPM;
        targetPollenRPM = Math.max(0.0, Math.min(maxFlywheelRPM, basePollenRPM + rpmOffset));
        double targetPollenVelTicksPerSec = (targetPollenRPM / 60.0) * ticksPerREV;
        flyPollen.setVelocity(targetPollenVelTicksPerSec);
    }
    public void nectarShoot(boolean autoDistanceMode){
        double basePollenRPM = autoDistanceMode
                ? calculateRPMFromDistance(defaultAutoDistanceIN, nectarDistTable, nectarRPMTable)
                : defaultManualNectarRPM;
        targetNectarRPM = Math.max(0.0, Math.min(maxFlywheelRPM, basePollenRPM + rpmOffset));
        double targetPollenVelTicksPerSec = (targetNectarRPM / 60.0) * ticksPerREV;
        flyPollen.setVelocity(targetPollenVelTicksPerSec);
    }
    public double calculateRPMFromDistance(double distanceInches, double[] distTable, double[] rpmTable) {
        int last = Math.min(distTable.length, rpmTable.length) - 1;
        if (last < 0) return 0.0;
        if (distanceInches <= distTable[0]) return rpmTable[0];
        if (distanceInches >= distTable[last]) return rpmTable[last];

        for (int i = 0; i < last; i++) {
            if (distanceInches <= distTable[i + 1]) {
                double t = (distanceInches - distTable[i]) / (distTable[i + 1] - distTable[i]);
                return rpmTable[i] + t * (rpmTable[i + 1] - rpmTable[i]);
            }
        }
        return rpmTable[last];
    }
    public void turretTelemetry(Telemetry telemetry){
        double currentRpmPollen = flyPollen != null ? (flyPollen.getVelocity() / ticksPerREV) * 60.0 : 0.0;
        double currentRpmNectar = flyNectar != null ? (flyNectar.getVelocity() / ticksPerREV) * 60.0 : 0.0;
        telemetry.addData("Flywheel Pollen (A)", "Target: %.0f RPM | Actual: %.0f RPM", targetPollenRPM, currentRpmPollen);
        telemetry.addData("Flywheel Nectar (Y)", "Target: %.0f RPM | Actual: %.0f RPM", targetNectarRPM, currentRpmNectar);
    }
}