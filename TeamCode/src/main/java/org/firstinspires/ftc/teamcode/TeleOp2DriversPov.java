package org.firstinspires.ftc.teamcode;

import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

@TeleOp(name = "TeleOp2DriverPov", group = "B")
public class TeleOp2DriversPov extends BaseTeleOp {
    public TeleOp2DriversPov() {
        super(DriverCount.TWO_DRIVERS, DriveMode.ROBOT_POV);
    }
}
