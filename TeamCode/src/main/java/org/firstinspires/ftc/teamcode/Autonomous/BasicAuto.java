package org.firstinspires.ftc.teamcode.Autonomous;

import com.acmerobotics.dashboard.FtcDashboard;
import com.acmerobotics.dashboard.telemetry.MultipleTelemetry;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.teamcode.Subsystems.Intake;
import org.firstinspires.ftc.teamcode.Subsystems.RobotClass;
import org.firstinspires.ftc.teamcode.Subsystems.Turret;
import com.pedropathing.api.PoseFactory;
import com.pedropathing.math.Pose;
import static com.pedropathing.api.Paths.*;
import com.pedropathing.paths.Path;
import com.pedropathing.ivy.Command;
import com.pedropathing.ivy.Scheduler;

import static com.pedropathing.ivy.Command.build;
import static com.pedropathing.ivy.Scheduler.schedule;
import static com.pedropathing.ivy.groups.Groups.sequential;
import static com.pedropathing.ivy.pedro.PedroCommands.follow;
import com.qualcomm.robotcore.util.ElapsedTime;
import com.pedropathing.follower.Follower;
import org.firstinspires.ftc.teamcode.pedro.Constants;
import static com.pedropathing.ivy.commands.Commands.*;
import static com.pedropathing.ivy.groups.Groups.*;

@Autonomous(name = "BasicAuto", group = "Autonomous")
public class BasicAuto extends OpMode {
    private Follower follower;
    public static Turret turret;
    public static Intake intake;
    private final PoseFactory p = PoseFactory.degrees();
    private final Pose startPose = p.of( -1 + 72, 72 -(0.5), -0.1 - (Math.PI /2));
    private final Pose secondPose = p.of( -29.9 + 72, 72 -(-0.2),-2.3 - Math.PI/2);
    private final Pose thirdPose = p.of( -29.9 +72, 72 -(40.1), -2.4 - Math.PI/2);
    private final Pose fourthPose = p.of( -79.5+72, 72 -(56.3),-178.6 - Math.PI/2);
    //Pose convertedPose = new Pose(y + 72, 72 - x, heading - Math.PI / 2);

    private Path firstPath() {
        return line(startPose, secondPose).linear(startPose, secondPose);
    }
    private Path secondPath() {
        return line(secondPose, thirdPose).linear(secondPose, thirdPose);
    }
    private Path thirdPath() {
        return line(thirdPose, fourthPose).linear(thirdPose, fourthPose);
    }



    Command startIntake = instant(() -> intake.intakeMotor.setPower(1.0));
    Command startTransfer = instant(() -> intake.transferMotor.setPower(1));
    Command stopIntake = instant(() -> intake.intakeMotor.setPower(0));
    Command stopTransfer = instant(() -> intake.transferMotor.setPower(0));
    Command stopFlywheel = instant(() -> turret.flyPollen.setVelocity(0));
    Command startFlywheel = instant(() -> turret.pollenShoot(true));

    //    public static Command shootPollen = sequential(
//            startIntake(),
//            waitMs(2000),
//            startIntake(),
//            waitMs(2000),
//            stopTools()
//    );
    private Command basicAuto() {
        return sequential(
                startFlywheel,
                waitMs(2000),
                startIntake,
                startTransfer,
                waitMs(2000),
                stopFlywheel,
                stopIntake,
                stopTransfer,
                waitMs(1500),
                follow(follower, firstPath()),
                follow(follower, secondPath()),
                follow(follower, thirdPath())
        );
    }
    @Override
    public void init() {
        Scheduler.reset();
        turret = new Turret(hardwareMap);
        intake = new Intake(hardwareMap);
        turret.initiateFlywheels();
        follower = Constants.create(hardwareMap);
        follower.setPose(startPose);
        follower.update();

    }
    @Override
    public void start() {
        schedule(basicAuto());
    }

    @Override
    public void loop() {
        follower.update();
        Scheduler.execute();


        telemetry.addData("X", follower.pose().x());
        telemetry.addData("Y", follower.pose().y());
        telemetry.addData("Heading", Math.toDegrees(follower.pose().heading()));
        telemetry.addData("Follower Mode", follower.mode());
        telemetry.update();
    }


}