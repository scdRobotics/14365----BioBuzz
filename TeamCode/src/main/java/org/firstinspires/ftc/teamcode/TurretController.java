package org.firstinspires.ftc.teamcode;

import static com.sun.tools.doclint.Entity.pi;

import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.PIDFCoefficients;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.util.Range;

import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
import org.firstinspires.ftc.robotcore.external.navigation.Pose2D;

public class TurretController extends ComponentControllerBase
{
    final DistanceUnit inch = DistanceUnit.INCH;
    private static final int PowersPercent = 10;
    public static TurretController singleton;

    private final DcMotorEx turretMotor;
    private final Servo turretServo;

    private int powerPercent = 0;

    public static Pose2D goalPos = new Pose2D(DistanceUnit.INCH , -11, 12, AngleUnit.DEGREES, 0);

    private boolean aLastTick = false;

    private boolean bLastTick = false;

    private final double rangeOfMotion = 130.90909090909;

    final double f = 18, p = 45;
    final PIDFCoefficients pidfCoefficients = new PIDFCoefficients(p,0,0,f);

    public TurretController(String motorName, String servoName)
    {
        turretMotor = opMode.hardwareMap.get(DcMotorEx.class, motorName);
        turretServo = opMode.hardwareMap.servo.get(servoName);
        turretServo.resetDeviceConfigurationForOpMode();
        turretMotor.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        turretMotor.setPIDFCoefficients(DcMotor.RunMode.RUN_USING_ENCODER, pidfCoefficients);
    }

    public static void createSingleton()
    {
        TurretController.singleton = new TurretController("turret", "pollenServo");
    }

    public void setPower(double power)
    {
        turretMotor.setPower(power);
    }
    public void setVelocity(double velocity)
    {
        turretMotor.setVelocity(velocity);
    }
    public double getVelocity()
    {
        return turretMotor.getVelocity();
    }

    public void stopTurret()
    {
        turretMotor.setPower(0);
    }
    public void turnToGoal()
    {
        final float turretXOffset = -6;
        final float turretYOffset = 2;

        final double turretDistance = 6.324;

        double thetaRobot = goalPos.getHeading(AngleUnit.RADIANS);

        Pose2D pos = Odometry.getPosition();

        double xPos = pos.getX(inch) + turretXOffset*Math.cos(pos.getHeading(AngleUnit.RADIANS)+turretYOffset*Math.sin(pos.getHeading(AngleUnit.RADIANS)));
        double yPos = pos.getY(inch) + turretXOffset*Math.sin(pos.getHeading(AngleUnit.RADIANS)+turretYOffset*Math.cos(pos.getHeading(AngleUnit.RADIANS)));

        double turretAngle = Math.atan2(goalPos.getY(inch)-yPos, goalPos.getX(inch)-xPos);
        double angle = pos.getHeading(AngleUnit.RADIANS)+ (Math.PI/2);

        double servoAngle = turretAngle-angle;

        servoAngle = Math.atan2(Math.sin(servoAngle), Math.cos(servoAngle)); //normalize to range
        servoAngle = 0.5+(servoAngle*2.75)/(2*Math.PI);

        opMode.telemetry.addData("velocity", turretMotor.getVelocity());

        if(servoAngle <= 0.251) servoAngle = 0.251;
        else if(servoAngle >= 0.749) servoAngle = 0.749;

        turretServo.setPosition(servoAngle);
    }

    public static final float turretXOffset = -6;
    public static final float turretYOffset = 2;

    float helpMe = 0;
    @Override
    public void tick()
    {

        boolean aPressed = opMode.gamepad2.a;
        boolean bPressed = opMode.gamepad2.b;

        turnToGoal();

        /*final float turretXOffset = -6;
        final float turretYOffset = 2;

        final double turretDistance = 6.324;

        double thetaRobot = goalPos.getHeading(AngleUnit.RADIANS);

        Pose2D pos = Odometry.getPosition();

        double xPos = pos.getX(inch) + turretXOffset*Math.cos(pos.getHeading(AngleUnit.RADIANS)+turretYOffset*Math.sin(pos.getHeading(AngleUnit.RADIANS)));
        double yPos = pos.getY(inch) + turretXOffset*Math.sin(pos.getHeading(AngleUnit.RADIANS)+turretYOffset*Math.cos(pos.getHeading(AngleUnit.RADIANS)));

        double turretAngle = Math.atan2(goalPos.getY(inch)-yPos, goalPos.getX(inch)-xPos);
        double angle = pos.getHeading(AngleUnit.RADIANS)+ (Math.PI/2);

        double servoAngle = turretAngle-angle;

        servoAngle = Math.atan2(Math.sin(servoAngle), Math.cos(servoAngle)); //normalize to range
        servoAngle = 0.5+(servoAngle*2.75)/(2*Math.PI);

        opMode.telemetry.addData("velocity", turretMotor.getVelocity());

        turretServo.setPosition(servoAngle);*/

        if(opMode.gamepad1.y) helpMe += 0.01f;
        if(opMode.gamepad1.x) helpMe -= 0.01f;



        opMode.telemetry.addData("servoPos", turretServo.getPosition());
    }
}
