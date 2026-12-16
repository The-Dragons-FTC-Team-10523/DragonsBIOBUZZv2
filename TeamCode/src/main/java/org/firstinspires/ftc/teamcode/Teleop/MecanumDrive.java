package org.firstinspires.ftc.teamcode.Teleop;

import com.qualcomm.hardware.gobilda.GoBildaPinpointDriver;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.HardwareMap;
import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.teamcode.Subsystems.Cameras;
import org.firstinspires.ftc.teamcode.Subsystems.Intake;
import org.firstinspires.ftc.teamcode.Subsystems.RobotClass;
import org.firstinspires.ftc.teamcode.Subsystems.Turret;
@TeleOp(name = "MecanumDrive", group = "TeleOp")
public class MecanumDrive extends OpMode {
    public Turret turret;
    public Intake intake;
    public RobotClass robotClass;
    public Cameras cams;
    boolean prevX;
    boolean prevBack;
    boolean prevDpadUp;
    boolean prevDpadDown;
    private double rpmOffset = 0.0;
    static final double rpmStep = 100;
    private boolean autoDistanceMode = true;
    private boolean adjustingPollenTurret = false; // false = Nectar, true = Pollen
    @Override
    public void init() {

        turret = new Turret(hardwareMap);
        intake = new Intake(hardwareMap);
        robotClass = new RobotClass(hardwareMap);
        turret.initiateFlywheels();
    }
    @Override
    public void loop() {
        if (gamepad1.start) {
            robotClass.resetOdo();
        }
        robotClass.fieldCentricMecanumDrive(gamepad1.left_stick_y, gamepad1.left_stick_x, gamepad1.right_stick_x);
        // Gamepad 2 Controls: Toggle Auto-Distance Mode using gamepad2.x
        boolean xPressed = gamepad2.back || gamepad1.back;
        if (xPressed && !prevX) {
            autoDistanceMode = !autoDistanceMode;
        }
        prevX = xPressed;
        // Switch which turret D-pad Left/Right moves using gamepad2.back
        boolean backPressed = gamepad2.back || gamepad1.back;
        if (backPressed && !prevBack) {
            adjustingPollenTurret = !adjustingPollenTurret;
        }
        prevBack = backPressed;

        // D-pad Up/Down adjusts RPM trim on Gamepad 2 (or Gamepad 1 fallback)
        boolean dpadUp = gamepad2.dpad_up;
        boolean dpadDown = gamepad2.dpad_down;
        if (dpadUp && !prevDpadUp) {
            rpmOffset += rpmStep;
        }
        if (dpadDown && !prevDpadDown) {
            rpmOffset -= rpmStep;
        }
        prevDpadUp = dpadUp;
        prevDpadDown = dpadDown;
        // Gamepad 2 Shooter Motor Controls: Pollen (A / B) and Nectar (Y / B)
        boolean btnA = gamepad2.left_trigger_pressed || gamepad1.a;
        boolean btnY = gamepad2.right_trigger_pressed || gamepad1.y;
        boolean btnB = gamepad2.y || gamepad1.y;

        if (btnA) {
            turret.pollenShoot(autoDistanceMode);
        } else if (btnB){
            turret.flyPollen.setVelocity(turret.maxFlywheelRPS);
        } else {
            turret.flyPollen.setVelocity(0);
        }
        if (btnY){
            turret.nectarShoot(autoDistanceMode);
        } else if (btnB){
            turret.flyNectar.setVelocity(turret.maxFlywheelRPS);
        } else {
            turret.flyNectar.setVelocity(0);
        }
        boolean leftBumper = gamepad2.left_bumper || gamepad1.left_bumper;
        boolean rightBumper = gamepad2.right_bumper || gamepad1.right_bumper;
        if (intake.intakeMotor != null) {
            intake.intakeMotor.setPower(leftBumper ? -1.0 : 0.0);
            intake.intakeMotor.setPower(gamepad2.a ? 1.0 : 0.0);
        }
        if (intake.transferMotor != null) {
            intake.transferMotor.setPower(rightBumper ? 1.0 : 0.0);
            intake.transferMotor.setPower(gamepad2.b ? -1.0 : 0.0);

        }

        turret.turretTelemetry(telemetry);
        robotClass.drivetrainTelemetry(telemetry);
        telemetry.addData("RPM Trim (D-pad)", "%+.0f RPM", rpmOffset);
        telemetry.addData("Control Mode (Press X)", autoDistanceMode ? "AUTO (Table @ %.0f in)" : "MANUAL", turret.defaultAutoDistanceIN);
        telemetry.addData("Turret Target (Press Back)", adjustingPollenTurret ? "POLLEN" : "NECTAR");
        telemetry.update();
    }
}
