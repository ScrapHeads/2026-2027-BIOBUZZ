package org.firstinspires.ftc.teamcode.opmodes.auto;

import com.pedropathing.follower.Follower;
import com.pedropathing.math.Pose;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.seattlesolvers.solverslib.command.ConditionalCommand;
import com.seattlesolvers.solverslib.command.InstantCommand;
import com.seattlesolvers.solverslib.command.ParallelCommandGroup;
import com.seattlesolvers.solverslib.command.SequentialCommandGroup;
import com.seattlesolvers.solverslib.command.WaitCommand;
import com.seattlesolvers.solverslib.pedroCommand.FollowPathCommand;

import org.firstinspires.ftc.teamcode.RobotState;
import org.firstinspires.ftc.teamcode.commands.flowerRamp.setFlowerRampPosCommand;
import org.firstinspires.ftc.teamcode.commands.flywheel.SetRPMFlywheelCommand;
import org.firstinspires.ftc.teamcode.commands.intake.SetPowerIntakeCommand;
import org.firstinspires.ftc.teamcode.commands.intakeBlocker.setIntakeBlockerPosBothCommand;
import org.firstinspires.ftc.teamcode.commands.transfer.SetPowerTransferCommand;
import org.firstinspires.ftc.teamcode.pathing.paths.RedPath;
import org.firstinspires.ftc.teamcode.subsystems.FlowerRampSubsystem;
import org.firstinspires.ftc.teamcode.subsystems.IntakeBlockerSubsystem;
import org.firstinspires.ftc.teamcode.subsystems.IntakeSubsystem;
import org.firstinspires.ftc.teamcode.subsystems.TransferSubsystem;

@Autonomous
public class AutoRed extends BaseAuto {

    // Example branch inputs. Replace the suppliers below with live decisions when available.
    private static final boolean USE_NO_TIP_GARDEN_ROUTE = false;
    private static final boolean COLLECT_BACK_ROW = false;

    private RedPath pathSet;

    @Override
    protected boolean isBlueTeam() {
        return false;
    }

    @Override
    protected void initPaths() {
        pathSet = new RedPath();
    }

    @Override
    protected Pose getStartingPose() {
        return pathSet.startToLaunchPoint1;
    }

    @Override
    public void preRun() {
        Follower follower = robot.drivetrain.follower;
        new SequentialCommandGroup(
                new ParallelCommandGroup(
                        new SetRPMFlywheelCommand(robot.flyWheel, 2200),
                        new setIntakeBlockerPosBothCommand(robot.intakeBlocker,
                                IntakeBlockerSubsystem.LEFT_OPEN, IntakeBlockerSubsystem.RIGHT_OPEN)
                ),
                new FollowPathCommand(follower, pathSet.startToLaunch(), .3),
                new setIntakeBlockerPosBothCommand(robot.intakeBlocker,
                        IntakeBlockerSubsystem.LEFT_LOCK, IntakeBlockerSubsystem.RIGHT_LOCK),
                new WaitCommand(1500),
                launchSequence(),

                // This segment reaches the first fork; its name is not a boolean condition.
                new FollowPathCommand(follower, pathSet.checkIsTipped()),
                new WaitCommand(500),

                // Both alternatives start at goToFlowerPoint1 and end at goToFlowerPoint2.
                // ConditionalCommand takes (whenTrue, whenFalse, condition).
                new ConditionalCommand(
                        new SequentialCommandGroup(
                                new ParallelCommandGroup(
                                        new FollowPathCommand(follower, pathSet.noTipGardenPickUp(), .4),
                                        new SetPowerIntakeCommand(robot.intake, IntakeSubsystem.INTAKE_POWER),
                                        new SetPowerTransferCommand(robot.transfer, TransferSubsystem.TRANSFER_IN_POWER)
                                ),
                                new WaitCommand(500),
                                new ParallelCommandGroup(
                                        new FollowPathCommand(follower, pathSet.backToMain(), .4),
                                        new SetPowerIntakeCommand(robot.intake, 0),
                                        new SetPowerTransferCommand(robot.transfer, 0)
                                )
                        ),
                        new FollowPathCommand(follower, pathSet.goToFlower()),
                        () -> RobotState.getInstance().getCurrentHive() == RobotState.Hive.SOUTH
                ),

                // Shared continuation after the first fork rejoins.
                new ParallelCommandGroup(
                        new FollowPathCommand(follower, pathSet.pickUpFromLeftFlower(), .4),
                        new setFlowerRampPosCommand(robot.ramp, FlowerRampSubsystem.DOWN_POS),
                        new SetPowerIntakeCommand(robot.intake, IntakeSubsystem.INTAKE_POWER),
                        new SetPowerTransferCommand(robot.transfer, TransferSubsystem.TRANSFER_IN_POWER)
                ),
                new WaitCommand(1150),
                new ParallelCommandGroup(
                        new FollowPathCommand(follower, pathSet.checkIsTippedFar(), .4),
                        new setFlowerRampPosCommand(robot.ramp, FlowerRampSubsystem.UP_POS),
                        new SetPowerIntakeCommand(robot.intake, 0),
                        new SetPowerTransferCommand(robot.transfer, 0)
                ),

                // Second fork: both alternatives start at pickUpFormBackRowPoint1.
                new ConditionalCommand(
                        new SequentialCommandGroup(
                                new ParallelCommandGroup(
                                        new FollowPathCommand(follower, pathSet.pickUpFormBackRow(), .3),
                                        new setFlowerRampPosCommand(robot.ramp, FlowerRampSubsystem.DOWN_POS),
                                        new SetPowerIntakeCommand(robot.intake, IntakeSubsystem.INTAKE_POWER),
                                        new SetPowerTransferCommand(robot.transfer, TransferSubsystem.TRANSFER_IN_POWER)
                                ),
                                new WaitCommand(1150),
                                new ParallelCommandGroup(
                                        new FollowPathCommand(follower, pathSet.park(), .35),
                                        new setFlowerRampPosCommand(robot.ramp, FlowerRampSubsystem.UP_POS),
                                        new SetPowerIntakeCommand(robot.intake, 0),
                                        new SetPowerTransferCommand(robot.transfer, 0)
                                )
                        ),
                        new FollowPathCommand(follower, pathSet.parkNoTipOrTime(), .35),
                        () -> RobotState.getInstance().getCurrentHive() == RobotState.Hive.SOUTH
                )
        ).schedule();
    }
}
