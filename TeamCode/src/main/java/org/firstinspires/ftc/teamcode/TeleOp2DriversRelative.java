package org.firstinspires.ftc.teamcode;

import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

@TeleOp(name = "TeleOp2DriverRelative", group = "A")
public class TeleOp2DriversRelative extends BaseTeleOp {
    public TeleOp2DriversRelative() {
        super(DriverCount.TWO_DRIVERS, DriveMode.FIELD_RELATIVE);
    }
}
