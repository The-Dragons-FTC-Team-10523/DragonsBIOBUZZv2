package org.firstinspires.ftc.teamcode.Subsystems;

import com.qualcomm.hardware.gobilda.GoBildaPinpointDriver;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.HardwareMap;

import org.firstinspires.ftc.robotcore.external.Telemetry;
import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;


public class RobotClass {
    public DcMotor frontLeft;
    public DcMotor backLeft;
    public DcMotor frontRight;
    public DcMotor backRight;
    public GoBildaPinpointDriver odo;
    double[] wheelSpeeds = {0, 0, 0, 0};


    public RobotClass(HardwareMap hardwareMap) {
        frontLeft = hardwareMap.get(DcMotor.class, "frontLeft");
        backLeft = hardwareMap.get(DcMotor.class, "backLeft");
        frontRight = hardwareMap.get(DcMotor.class, "frontRight");
        backRight = hardwareMap.get(DcMotor.class, "backRight");

        // Reverse left motors so forward power drives robot forward
        frontLeft.setDirection(DcMotorSimple.Direction.REVERSE);
        backLeft.setDirection(DcMotorSimple.Direction.REVERSE);

        odo = hardwareMap.get(GoBildaPinpointDriver.class, "odo");
        odo.setEncoderResolution(GoBildaPinpointDriver.GoBildaOdometryPods.goBILDA_4_BAR_POD);
        odo.setEncoderDirections(GoBildaPinpointDriver.EncoderDirection.FORWARD, GoBildaPinpointDriver.EncoderDirection.FORWARD); //x encoder should increase when bot moves forward y encoder should increase when robot moves left (if either is opposite set as reverse)
        odo.recalibrateIMU();
    }

    public void resetOdo() { odo.resetPosAndIMU();}

    public double getHeading(AngleUnit angleUnit) {
        odo.update();
        return odo.getHeading(angleUnit);
    }
    public void fieldCentricMecanumDrive (double leftStickY, double leftStickX, double rightStickX) {
        double y = -leftStickY;
        double x = leftStickX;
        double rx = rightStickX;

        double heading = getHeading(AngleUnit.RADIANS);

        double rotX = x * Math.cos(heading) - y * Math.sin(heading);
        double rotY = x * Math.sin(heading) + y * Math.cos(heading);

        wheelSpeeds[0] = (rotY + rotX + rx); // FRONT_LEFT
        wheelSpeeds[1] = (rotY - rotX + rx); // BACK_LEFT
        wheelSpeeds[2] = (rotY - rotX - rx); // FRONT_RIGHT
        wheelSpeeds[3] = (rotY + rotX - rx); // BACK_RIGHT
        double denominator = Math.max(Math.abs(rotY) + Math.abs(rotX) + Math.abs(rx), 1);

        frontLeft.setPower(wheelSpeeds[0] / denominator);
        backLeft.setPower(wheelSpeeds[1] / denominator);
        frontRight.setPower(wheelSpeeds[2] / denominator);
        backRight.setPower(wheelSpeeds[3] / denominator);

    }
    public void drivetrainTelemetry (Telemetry telemetry) {
        telemetry.addData("Heading (Deg)", "%.1f", getHeading(AngleUnit.DEGREES));
        telemetry.addData("X value", "%.1f",odo.getPosX(DistanceUnit.INCH));
        telemetry.addData("Y value", "%.1f", odo.getPosY(DistanceUnit.INCH));
    }
}
