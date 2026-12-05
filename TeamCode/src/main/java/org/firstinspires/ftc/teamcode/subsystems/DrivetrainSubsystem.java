package org.firstinspires.ftc.teamcode.subsystems;

import static org.firstinspires.ftc.teamcode.config.pedro.Constants.createFollower;

import com.acmerobotics.dashboard.telemetry.MultipleTelemetry;
import com.pedropathing.drivetrain.DrivePowers;
import com.pedropathing.follower.Follower;
import com.pedropathing.follower.ManualDrive;
import com.pedropathing.math.Pose;
import com.pedropathing.paths.Path;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.seattlesolvers.solverslib.command.SubsystemBase;

public class DrivetrainSubsystem extends SubsystemBase {
    public final Follower follower;

    private final MultipleTelemetry multipleTelemetry;

    public DrivetrainSubsystem (HardwareMap hm, MultipleTelemetry multipleTelemetry) {
        this.multipleTelemetry = multipleTelemetry;

        follower = createFollower(hm);
        follower.localizer.reset();
        follower.setPose(new Pose(0, 0, 0));
    }

    public void drive(double forward, double strafe, double turn) {
        follower.manual(forward, strafe, turn);
    }

    public void driveFieldCentric(
            double forward,
            double strafe,
            double turn,
            double forwardHeadingRadians) {

        // Robot heading relative to the absolute field direction selected as driver-forward.
        double heading = follower.pose().heading() - forwardHeadingRadians;

        DrivePowers powers = ManualDrive.fieldCentric(
                forward,
                strafe,
                turn,
                heading
        );

        follower.manual(powers);
    }

    // Return control to manual driving
    public void resumeManualDrive() {
        follower.manual(0, 0, 0);
    }

    public void followPath (Path path) {
        follower.follow(path);
    }

    public boolean isBusy() {
        return follower.isBusy();
    }

    public Pose getPose() {
        return follower.pose();
    }

    public void stop() {
        follower.stop();
    }

    public void sendTelemetry() {
        multipleTelemetry.addData("Pose", follower.localizer.pose());
        multipleTelemetry.addData("Velocity", follower.localizer.velocity());
        multipleTelemetry.addData("Drive state", follower.localizer.state());
    }

    @Override
    public void periodic() {
        follower.update();

        sendTelemetry();
    }
}
