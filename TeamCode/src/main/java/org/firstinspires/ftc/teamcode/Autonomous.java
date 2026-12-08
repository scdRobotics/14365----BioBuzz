package org.firstinspires.ftc.teamcode;

import com.pedropathing.follower.Follower;
import com.pedropathing.math.Pose;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;

import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
import org.firstinspires.ftc.robotcore.external.navigation.Pose2D;
import org.firstinspires.ftc.teamcode.pedro.Constants;


@com.qualcomm.robotcore.eventloop.opmode.Autonomous
public class Autonomous extends LinearOpMode
{
    public Pose2D startPos = new Pose2D(DistanceUnit.INCH, -11.9931, -61.893, AngleUnit.RADIANS, 0);

    @Override
    public void runOpMode() throws InterruptedException
    {
        ComponentControllerBase.setOpMode(this);
        TurretController turret = new TurretController("turret", "pollenServo");
        Transfer transfer = new Transfer("transfer");
        Drivetrain drivetrain = new Drivetrain("frontLeft", "frontRight", "backLeft", "backRight");
        Odometry.createSingleton();

        waitForStart();

       // turret.turnToGoal();
        turret.setVelocity(-1140);

        for(int i = 0; i < 8; i++) {
            long startTime = System.currentTimeMillis();
            while(System.currentTimeMillis()-startTime <= 3000);
            transfer.setPower(-1);
            while(System.currentTimeMillis()-startTime <= 3350);
            transfer.setPower(0);
        }
        drivetrain.move(0.3,0,0, 500);
        Storage.position = Odometry.getPosition();
    }
}
