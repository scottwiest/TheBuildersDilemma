package org.firstinspires.ftc.teamcode;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.hardware.Gamepad;

public abstract class BaseTeleOp extends LinearOpMode {

    public enum DriverCount {
        ONE_DRIVER,
        TWO_DRIVERS
    }

    private final DriverCount driverCount;
    private final Robot robot = new Robot(this);

    protected BaseTeleOp(DriverCount driverCount) {
        this.driverCount = driverCount;
    }

    @Override
    public void runOpMode() {
        double offset = 0;
        robot.init(hardwareMap);

        waitForStart();

        Gamepad driverGamepad = (driverCount == DriverCount.TWO_DRIVERS) ? gamepad2 : gamepad1;

        while (opModeIsActive()) {
            // Left stick drives/strafes (pushing forward gives negative Y); right stick rotates.
            double forward = -driverGamepad.left_stick_y;
            double right = driverGamepad.left_stick_x;
            double rotate = driverGamepad.right_stick_x;

            robot.setRelativeDrive(driverGamepad, forward, right, rotate);

            if (driverCount == DriverCount.TWO_DRIVERS) {
                if (gamepad1.dpadUpWasPressed()) {
                    offset += 0.01;
                }
                if (gamepad1.dpadDownWasPressed()) {
                    offset -= 0.01;
                }
            }

            // Pollen Launcher & Gate Control:
            // Left bumper starts launcher; X stops launcher;
            // Left trigger opens gate while held (only when velocity is within target range).
            if (gamepad1.leftBumperWasPressed()) {
                robot.startPollenLauncher(Robot.POLLEN_LAUNCHER_POWER + offset);
            }
            if (gamepad1.xWasPressed()) {
                robot.stopPollenLauncher();
            }

            // Nectar Launcher & Gate Control:
            // Right bumper starts launcher; B stops launcher;
            // Right trigger opens gate while held (only when velocity is within target range).
            if (gamepad1.rightBumperWasPressed()) {
                robot.startNectarLauncher(Robot.NECTAR_LAUNCHER_POWER + offset);
            }
            if (gamepad1.bWasPressed()) {
                robot.stopNectarLauncher();
            }

            robot.updateLaunchers(
                    gamepad1.left_trigger_pressed,
                    gamepad1.right_trigger_pressed,
                    offset
            );

            robot.logLauncherVelocity(offset);

            // Transfer Intake Control: Y = forward, A = reverse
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
