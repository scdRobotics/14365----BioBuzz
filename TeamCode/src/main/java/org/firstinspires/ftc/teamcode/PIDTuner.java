package org.firstinspires.ftc.teamcode;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.PIDFCoefficients;

@TeleOp
public class PIDTuner extends OpMode {
    public DcMotorEx flywheelMotor;
    //DcMotor transfer = hardwareMap.dcMotor.get("transfer");
    public double highVelocity = 1100;
    public double lowVelocity = 300;

    double curTargetVelocity = highVelocity;

    double f = 20, p = 25;

    double[] stepSizes = {10.0,1.0,0.1,0.001,0.0001};

    int stepIndex = 1;

    public void init()
    {
        flywheelMotor = hardwareMap.get(DcMotorEx.class, "turret");
        flywheelMotor.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        flywheelMotor.setDirection(DcMotorSimple.Direction.REVERSE);

        PIDFCoefficients pidfCoefficients = new PIDFCoefficients(p,0,0,f);
        flywheelMotor.setPIDFCoefficients(DcMotor.RunMode.RUN_USING_ENCODER, pidfCoefficients);
    }

    public void loop()
    {
        if(gamepad1.yWasPressed())
        {
            if(curTargetVelocity == highVelocity)
            {
                curTargetVelocity = lowVelocity;
            }
            else curTargetVelocity = highVelocity;
        }
        if(gamepad1.bWasPressed())
        {
            stepIndex = (stepIndex+1) % stepSizes.length;
        }
        if(gamepad1.dpadLeftWasPressed())
        {
            f -= stepSizes[stepIndex];
        }
        if(gamepad1.dpadRightWasPressed())
        {
            f += stepSizes[stepIndex];
        }
        if(gamepad1.dpadUpWasPressed())
        {
            p+=stepSizes[stepIndex];
        }
        if(gamepad1.dpadDownWasPressed())
        {
            p-=stepSizes[stepIndex];
        }

        /*if(gamepad1.left_trigger > 0.1) transfer.setPower(gamepad1.left_trigger);
        else transfer.setPower(0);*/


        PIDFCoefficients pidfCoefficients = new PIDFCoefficients(p,0,0,f);
        flywheelMotor.setPIDFCoefficients(DcMotor.RunMode.RUN_USING_ENCODER, pidfCoefficients);

        flywheelMotor.setVelocity(curTargetVelocity);

        double curVelocity = flywheelMotor.getVelocity();
        double error = curTargetVelocity - curVelocity;

        telemetry.addData("Target velocity", curTargetVelocity);
        telemetry.addData("Current Velocity", curVelocity);
        telemetry.addData("Error", "%.2f", error);
        telemetry.addLine("------------------------------");
        telemetry.addData("Tuning P", "%.4f (D-Pad U/D)", p);
        telemetry.addData("Tuning F", "%.4f (D-Pad L/R)", f);
        telemetry.addData("step size", "%.4f (B button)", stepSizes[stepIndex]);

        telemetry.update();

    }
}
