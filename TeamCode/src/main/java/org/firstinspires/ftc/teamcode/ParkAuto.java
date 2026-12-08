package org.firstinspires.ftc.teamcode;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;

import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
import org.firstinspires.ftc.robotcore.external.navigation.Pose2D;


@com.qualcomm.robotcore.eventloop.opmode.Autonomous
public class ParkAuto extends LinearOpMode
{
    public Pose2D startPos = new Pose2D(DistanceUnit.INCH, -53.6355, 66.939, AngleUnit.DEGREES, -90);

    @Override
    public void runOpMode() throws InterruptedException
    {
        ComponentControllerBase.setOpMode(this);
        TurretController turret = new TurretController("turret", "pollenServo");
        Transfer transfer = new Transfer("transfer");
        Drivetrain drivetrain = new Drivetrain("frontLeft", "frontRight", "backLeft", "backRight");
        Odometry.createSingleton();

        waitForStart();

        Odometry.singleton.setPosition(startPos);

        drivetrain.move(0,-0.5,0, 500);

        telemetry.addData("pos ", Odometry.getPosition());

        Storage.position = Odometry.getPosition();
        telemetry.addData("stored pos", Storage.position);


        telemetry.update();
        wait(10000);
    }
}
