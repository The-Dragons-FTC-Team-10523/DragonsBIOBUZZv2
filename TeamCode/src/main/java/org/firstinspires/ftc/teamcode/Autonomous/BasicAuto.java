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
    private final PoseFactory poseFactory = PoseFactory.degrees();

    private final Pose startPose = poseFactory.of(62.4241, 8.5072, 180);
    private final Pose secondPose = poseFactory.of(62.2551, 34.9857, 180);
    private final Pose thirdPose = poseFactory.of(28.345, 35.0316, 180);
    private final Pose fourthPose = poseFactory.of(18.2261, 100.2776, 180);

    private Path firstPath() {
        return line(startPose, secondPose).linear(startPose, secondPose);
    }
    private Path secondPath() {
        return line(secondPose, thirdPose).linear(secondPose, thirdPose);
    }
    private Path thirdPath() {
        return line(thirdPose, fourthPose).linear(thirdPose, fourthPose);
    }



    Command startIntake = instant(() -> intake.intakeMotor.setPower(-1.0));
    Command startTransfer = instant(() -> intake.transferMotor.setPower(1));
    Command stopIntake = instant(() -> intake.intakeMotor.setPower(0));
    Command stopTransfer = instant(() -> intake.transferMotor.setPower(0));
    Command stopFlywheel = instant(() -> turret.flyPollen.setVelocity(0));
    Command startFlywheel = instant(() -> turret.pollenShoot(false));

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