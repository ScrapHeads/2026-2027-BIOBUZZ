package org.firstinspires.ftc.teamcode.opmodes.teleop;

import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import org.firstinspires.ftc.teamcode.pathing.paths.RedPath;

@TeleOp(name = "PracticeRedTeleOp", group = "ScrapHeads")
public class PracticeRedTeleOp extends BaseTeleOp {

    private RedPath pathSet;

    @Override
    protected Boolean getAllianceTeam() {
        return false; // Red Alliance
    }

    @Override
    public void initialize() {
        super.initialize();
        robot.drivetrain.follower.localizer.setPose(pathSet.startToLaunchPoint1);
    }
}
