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
    public Pose2D startPos = new Pose2D(DistanceUnit.INCH, -62, -13, AngleUnit.RADIANS, 0);

    @Override
    public void runOpMode() throws InterruptedException
    {
        ComponentControllerBase.setOpMode(this);
        TurretController turret = new TurretController("turret", "pollenServo");
        Transfer transfer = new Transfer("transfer");
        Drivetrain drivetrain = new Drivetrain("frontLeft", "frontRight", "backLeft", "backRight");

        waitForStart();

       // turret.turnToGoal();
        turret.setVelocity(-900);

        long startTime = System.currentTimeMillis();
        while(System.currentTimeMillis()-startTime <= 20000)
        {
            while (Math.abs(turret.getVelocity() + 900) <= 20)
            {
                transfer.setPower(-1);
            }
        }
        drivetrain.move(0.3,0,0, 500);
        Storage.position = Odometry.getPosition();
    }
}
