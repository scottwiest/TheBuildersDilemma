package org.firstinspires.ftc.teamcode;

import com.acmerobotics.dashboard.config.Config;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;

@Config
public abstract class DownBaseAuto extends LinearOpMode {

    public enum LaunchMode {
        LAUNCH_POLLEN,
        DUMMY
    }
    public static double DRIVE_POWER = 0.65;
    public static double STRAFE_POWER = 0.5;
    public static double DRIVE_FORWARD_INCHES = 14.0;
    public static double STRAFE_INCHES = 30.0;
    public static double DRIVE_TIMEOUT_S = 5.0;
    public static double STRAFE_TIMEOUT_S = 5.0;
    public static double POLLEN_ALIGN_INCHES = 8.0;
    public static long LAUNCHER_WAIT_MS = 10_000L;

    private final LaunchMode launchMode;
    private final Robot robot = new Robot(this);

    protected DownBaseAuto(LaunchMode launchMode) {
        this.launchMode = launchMode;
    }

    @Override
    public void runOpMode() {

        robot.init(hardwareMap);

        waitForStart();

        robot.runDriveInstructions(DRIVE_POWER, DRIVE_FORWARD_INCHES, DRIVE_FORWARD_INCHES, DRIVE_TIMEOUT_S);
        robot.runStrafeInstructions(DRIVE_POWER, POLLEN_ALIGN_INCHES, DRIVE_TIMEOUT_S);

        if (launchMode == LaunchMode.LAUNCH_POLLEN) {
            sleep(LAUNCHER_WAIT_MS);
            robot.autoPollenLaunching();
        }

        robot.runStrafeInstructions(STRAFE_POWER, STRAFE_INCHES, STRAFE_TIMEOUT_S);
    }
}
