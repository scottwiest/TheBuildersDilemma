package org.firstinspires.ftc.teamcode;

import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

@TeleOp(name = "TeleOp1DriverPov", group = "B")
public class TeleOp1DriverPov extends BaseTeleOp {
    public TeleOp1DriverPov() {
        super(DriverCount.ONE_DRIVER, DriveMode.ROBOT_POV);
    }
}
