package org.firstinspires.ftc.teamcode;

import com.qualcomm.robotcore.hardware.DcMotor;

public class Transfer extends ComponentControllerBase {
    public static Transfer singleton;
    DcMotor transfer;
    private Transfer(String motorName)
    {
        this.transfer = opMode.hardwareMap.dcMotor.get(motorName);
    }
    final double transferMaxPower = 1;

    public void setPower(double power)
    {
        transfer.setPower(power);
    }
    public double getPower()
    {
        return transfer.getPower();
    }
    @Override
    public void tick()
    {/*
        double upPower = Math.min(opMode.gamepad2.right_trigger, transferMaxPower);
        double downPower = Math.min(opMode.gamepad2.left_trigger, transferMaxPower);

        double totPower = upPower-downPower;
        transfer.setPower(totPower);*/
    }
    public static void createSingleton()
    {
        singleton = new Transfer("transfer");
    }
}
