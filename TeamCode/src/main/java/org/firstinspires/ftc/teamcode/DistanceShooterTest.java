package org.firstinspires.ftc.teamcode;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.Gamepad;
import com.qualcomm.robotcore.hardware.PIDFCoefficients;

import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
import org.firstinspires.ftc.robotcore.external.navigation.Pose2D;

@TeleOp
public class DistanceShooterTest extends LinearOpMode
{
    final double f = 18, p = 45;
    final PIDFCoefficients pidfCoefficients = new PIDFCoefficients(p,0,0,f);

    @Override
    public void runOpMode() throws InterruptedException
    {

        ComponentControllerBase.setOpMode(this);
        ComponentControllerBase.Controllers.clear();

        double velocity = 0;
        DcMotorEx turretMotor = hardwareMap.get(DcMotorEx.class, "turret");
        turretMotor.setVelocityPIDFCoefficients(p,0,0,f);

        Odometry.createSingleton();
        Transfer.createSingleton();
        TurretController.createSingleton();

        ComponentControllerBase.Controllers.add(Transfer.singleton);
        ComponentControllerBase.Controllers.add(Odometry.singleton);
        ComponentControllerBase.Controllers.add(TurretController.singleton);

        ComponentControllerBase.initControllers();

        waitForStart();
        while(opModeIsActive())
        {
            if(gamepad2.dpadDownWasPressed()) velocity+=20;
            if(gamepad2.dpadUpWasPressed()) velocity-=20;


            telemetry.addData("velocity", velocity);
            Pose2D distance = new Pose2D(DistanceUnit.INCH, Odometry.getPosition().getX(DistanceUnit.INCH)-TurretController.goalPos.getX(DistanceUnit.INCH), Odometry.getPosition().getY(DistanceUnit.INCH)-TurretController.goalPos.getY(DistanceUnit.INCH), AngleUnit.RADIANS,0);
            double distX = distance.getX(DistanceUnit.INCH);
            double distY = distance.getY(DistanceUnit.INCH);
            distX += TurretController.turretXOffset*Math.cos(Odometry.getPosition().getHeading(AngleUnit.RADIANS))+TurretController.turretYOffset*Math.sin(Odometry.getPosition().getHeading(AngleUnit.RADIANS));
            distY += TurretController.turretYOffset*Math.sin(Odometry.getPosition().getHeading(AngleUnit.RADIANS)) +TurretController.turretYOffset*Math.cos(Odometry.getPosition().getHeading(AngleUnit.RADIANS));

            double distMagnitude = Math.sqrt(distX*distX + distY*distY);
            telemetry.addData("distance", distMagnitude);

            if( gamepad2.right_bumper) TurretController.singleton.setVelocity(calculatePower(distMagnitude)+20);
            else TurretController.singleton.setVelocity(0);
            double target = calculatePower(distMagnitude);

            telemetry.addLine("----------------------------");
            telemetry.addData("target Velocity", target);
            telemetry.addData("velocity", TurretController.singleton.getVelocity());
            telemetry.addLine("----------------------------");


            if( Math.abs(target-TurretController.singleton.getVelocity()) <= 20)
            {
                Transfer.singleton.setPower(-1);
            }
            else Transfer.singleton.setPower(0);


            ComponentControllerBase.tickControllers();
        }
    }
    public double calculatePower(double dist)
    {
        return -(-0.0367288*(dist*dist) + 6.1112*dist + 727.12492) +10;
    }
}
