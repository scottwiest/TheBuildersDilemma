package org.firstinspires.ftc.teamcode;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

@TeleOp(name = "TeleOp2DriverRelative", group = "A")
public class TeleOp2DriversRelative extends LinearOpMode {

    private final Robot robot = new Robot(this);

    @Override
    public void runOpMode() {
        // Initialize the robot hardware using the OpMode's hardwareMap
        robot.init(hardwareMap);

        robot.setRunUsingEncoder();

        waitForStart();

        while (opModeIsActive()) {
            // Read gamepad inputs
            // POV Mode uses left joystick to go forward & strafe, and right joystick to rotate.
            double forward = -gamepad2.left_stick_y;  // Note: pushing stick forward gives negative value
            double right = gamepad2.left_stick_x;
            double rotate = gamepad2.right_stick_x;

            robot.setRelativeDrive(gamepad2, forward, right, rotate);

            // Pollen Launcher & Gate Control:
            // Left bumper starts launcher; X stops launcher;
            // Left trigger opens gate while held (only when velocity is within target range).
            if (gamepad1.leftBumperWasPressed()) {
                robot.startPollenLauncher(Robot.POLLEN_LAUNCHER_POWER);
            }
            if (gamepad1.xWasPressed()) {
                robot.stopPollenLauncher();
            }

            // Nectar Launcher & Gate Control:
            // Right bumper starts launcher; B stops launcher;
            // Right trigger opens gate while held (only when velocity is within target range).
            if (gamepad1.rightBumperWasPressed()) {
                robot.startNectarLauncher(Robot.NECTAR_LAUNCHER_POWER);
            }
            if (gamepad1.bWasPressed()) {
                robot.stopNectarLauncher();
            }

            robot.updateLaunchers(gamepad1.left_trigger_pressed, gamepad1.right_trigger_pressed);

            if (gamepad1.yWasPressed()) {
                robot.setTransferIntake(Robot.INTAKE_POWER);
            }
            if (gamepad1.yWasReleased()) {
                robot.setTransferIntake(0);
            }
            if (gamepad1.aWasPressed()) {
                robot.setTransferIntake(Robot.INTAKE_REVERSE_POWER);
            }
            if (gamepad1.aWasReleased()) {
                robot.setTransferIntake(0);
            }
        }
    }
}
