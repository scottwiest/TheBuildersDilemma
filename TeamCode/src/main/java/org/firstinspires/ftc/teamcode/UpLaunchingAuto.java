package org.firstinspires.ftc.teamcode;

import com.acmerobotics.dashboard.config.Config;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;

@Config
@Autonomous(name = "UpLaunchingAuto")
public class UpLaunchingAuto extends LinearOpMode {
    // Live-tunable in FTC Dashboard (launcher/intake powers & gate positions live under Robot)
    public static double DRIVE_POWER = 0.65;
    public static double STRAFE_POWER = 0.5;
    public static double FORWARD_INCHES = 10.0;
    public static double STRAFE_INCHES = -25;
    public static double PARKING_STRAFE_INCHES = -17;
    public static double PARKING_FORWARD_INCHES = 70;
    public static double DRIVE_TIMEOUT_S = 5.0;
    public static double STRAFE_TIMEOUT_S = 5.0;
    public static double ADJUST_LAUNCHER_INCHES = 3.0;

    private final Robot robot = new Robot(this);

    @Override
    public void runOpMode() {

        robot.init(hardwareMap);

        waitForStart();

        robot.runDriveInstructions(DRIVE_POWER, FORWARD_INCHES, FORWARD_INCHES, DRIVE_TIMEOUT_S);
        robot.runDriveInstructions(DRIVE_POWER, ADJUST_LAUNCHER_INCHES, -ADJUST_LAUNCHER_INCHES, DRIVE_TIMEOUT_S);

        robot.autoPollenLaunching();

        robot.runDriveInstructions(DRIVE_POWER, -ADJUST_LAUNCHER_INCHES, ADJUST_LAUNCHER_INCHES, DRIVE_TIMEOUT_S);

        //Move into parking zone
        robot.runStrafeInstructions(STRAFE_POWER, STRAFE_INCHES, STRAFE_TIMEOUT_S);
        robot.runDriveInstructions(DRIVE_POWER, PARKING_FORWARD_INCHES, PARKING_FORWARD_INCHES, DRIVE_TIMEOUT_S);
        robot.runStrafeInstructions(STRAFE_POWER, PARKING_STRAFE_INCHES, STRAFE_TIMEOUT_S);
    }
}