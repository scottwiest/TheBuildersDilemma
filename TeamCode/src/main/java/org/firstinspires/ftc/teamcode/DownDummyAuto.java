package org.firstinspires.ftc.teamcode;

import com.acmerobotics.dashboard.config.Config;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;

@Config
@Autonomous(name = "DownDummyAuto")
public class DownDummyAuto extends DownBaseAuto {
    public DownDummyAuto() {
        super(LaunchMode.DUMMY);
    }
}