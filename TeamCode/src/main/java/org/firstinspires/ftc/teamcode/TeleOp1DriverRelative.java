package org.firstinspires.ftc.teamcode;

import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

@TeleOp(name = "TeleOp1DriverRelative", group = "A")
public class TeleOp1DriverRelative extends BaseTeleOp {
    public TeleOp1DriverRelative() {
        super(DriverCount.ONE_DRIVER, DriveMode.FIELD_RELATIVE);
    }
}
