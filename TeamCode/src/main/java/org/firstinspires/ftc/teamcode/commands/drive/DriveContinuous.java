package org.firstinspires.ftc.teamcode.commands.drive;

import com.acmerobotics.dashboard.telemetry.MultipleTelemetry;
import com.seattlesolvers.solverslib.command.CommandBase;
import com.seattlesolvers.solverslib.gamepad.GamepadEx;

import com.acmerobotics.dashboard.config.Config;
import org.firstinspires.ftc.teamcode.RilLib.Math.SlewRateLimiter;
import org.firstinspires.ftc.teamcode.RobotState;
import org.firstinspires.ftc.teamcode.subsystems.DrivetrainSubsystem;
import org.firstinspires.ftc.teamcode.util.TimeTracker;

@Config
public class DriveContinuous extends CommandBase {
        // Absolute Pedro field heading that pushing the stick forward should travel toward.
        // 0 = +X, 90 = +Y, 180 = -X, -90 = -Y. Does not reset localization.
        public static double BLUE_FORWARD_HEADING_DEGREES = 180.0;
        public static double RED_FORWARD_HEADING_DEGREES = 0.0;

        private final DrivetrainSubsystem drivetrain;
        private final GamepadEx driver;
        private final MultipleTelemetry multipleTelemetry;
        private final double speed;

        private final int speedPow = 3;

        private final SlewRateLimiter xLimiter;
        private final SlewRateLimiter yLimiter;
        private final SlewRateLimiter rotLimiter;


        public DriveContinuous (DrivetrainSubsystem drivetrain, GamepadEx driver, MultipleTelemetry multipleTelemetry, double speed) {
            this.drivetrain = drivetrain;
            this.driver = driver;
            this.multipleTelemetry = multipleTelemetry;
            this.speed = speed;

            xLimiter = new SlewRateLimiter(10, TimeTracker.getTime());
            yLimiter = new SlewRateLimiter(10, TimeTracker.getTime());
            rotLimiter = new SlewRateLimiter(10, TimeTracker.getTime());


            addRequirements(drivetrain);
        }

        /**
         * Reads joystick input every cycle and applies it as a drive power.
         */
        @Override
        public void execute() {
            double time = TimeTracker.getTime();

            double leftY = driver.getLeftY();
            double leftX = -driver.getLeftX();
            double rightX = -driver.getRightX();

            // Apply power curve control before rate limiting
            double xInput = Math.signum(leftY) * Math.pow(Math.abs(leftY), speedPow);
            double yInput = Math.signum(leftX) * Math.pow(Math.abs(leftX), speedPow);
            double rotInput = Math.signum(rightX) * Math.pow(Math.abs(rightX), speedPow);

            // Apply slew rate limiting and speed scaling
            double xSpeed = xLimiter.calculate(xInput, time) * speed;
            double ySpeed = yLimiter.calculate(yInput, time) * speed;
            double rotSpeed = rotLimiter.calculate(rotInput, time) * speed;

            Boolean blue = RobotState.getInstance().isBlueTeam();
            double forwardHeadingDegrees = blue == null ? 0.0
                    : (blue ? BLUE_FORWARD_HEADING_DEGREES : RED_FORWARD_HEADING_DEGREES);
            if (!Double.isFinite(forwardHeadingDegrees)) forwardHeadingDegrees = 0.0;
            drivetrain.driveFieldCentric(
                    xSpeed,
                    ySpeed,
                    rotSpeed,
                    Math.toRadians(forwardHeadingDegrees)
            );

            multipleTelemetry.addData("Field forward heading (deg)", forwardHeadingDegrees);
            multipleTelemetry.addData("xSpeed", xSpeed);
            multipleTelemetry.addData("ySpeed", ySpeed);
            multipleTelemetry.addData("rotSpeed", rotSpeed);
        }

        /**
         * Stops the drivetrain when the command ends, whether completed or interrupted.
         *
         * @param isInterrupted true if the command was canceled or OpMode ended
         */
        @Override
        public void end(boolean isInterrupted) {
            // Sets the drive powers to 0
            drivetrain.resumeManualDrive();
        }

}
