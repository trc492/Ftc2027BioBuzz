/*
 * Copyright (c) 2026 Titan Robotics Club (http://www.titanrobotics.com)
 *
 * Permission is hereby granted, free of charge, to any person obtaining a copy
 * of this software and associated documentation files (the "Software"), to deal
 * in the Software without restriction, including without limitation the rights
 * to use, copy, modify, merge, publish, distribute, sublicense, and/or sell
 * copies of the Software, and to permit persons to whom the Software is
 * furnished to do so, subject to the following conditions:
 *
 * The above copyright notice and this permission notice shall be included in all
 * copies or substantial portions of the Software.
 *
 * THE SOFTWARE IS PROVIDED "AS IS", WITHOUT WARRANTY OF ANY KIND, EXPRESS OR
 * IMPLIED, INCLUDING BUT NOT LIMITED TO THE WARRANTIES OF MERCHANTABILITY,
 * FITNESS FOR A PARTICULAR PURPOSE AND NONINFRINGEMENT. IN NO EVENT SHALL THE
 * AUTHORS OR COPYRIGHT HOLDERS BE LIABLE FOR ANY CLAIM, DAMAGES OR OTHER
 * LIABILITY, WHETHER IN AN ACTION OF CONTRACT, TORT OR OTHERWISE, ARISING FROM,
 * OUT OF OR IN CONNECTION WITH THE SOFTWARE OR THE USE OR OTHER DEALINGS IN THE
 * SOFTWARE.
 */

package teamcode.autocommands;

import java.util.Arrays;

import teamcode.Dashboard;
import teamcode.FtcAuto;
import teamcode.FtcAuto.AutoChoices;
import teamcode.Robot;
import teamcode.RobotParams;
import teamcode.subsystems.Intake;
import trclib.pathdrive.TrcPose2D;
import trclib.robotcore.TrcEvent;
import trclib.robotcore.TrcRobot;
import trclib.robotcore.TrcStateMachine;
import trclib.timer.TrcTimer;

/**
 * This class implements the autonomous strategy for the Right start position.
 */
public class CmdBioBuzzRightAuto implements TrcRobot.RobotCommand
{
    private static final String moduleName = CmdBioBuzzRightAuto.class.getSimpleName();

    private enum State
    {
        START,
        SCORE_PRELOAD,
        PICKUP_GARDEN,
        GOTO_LOOK_BACK,
        CHECK_IF_PRELOAD_TIPPED,
        SHOOT_MISSED_PRELOAD,
        DRIVE_TO_LEFT_SIDE,
        SCORE_GARDEN_POLLEN,
        PICKUP_LEFT_SIDE_FLOWER,
        DRIVE_TO_FLOWER_SCORE_POS,
        SCORE_LEFT_FLOWER,
        PICKUP_MIDDLE_FLOWER,
        CHECK_TIME_PERMITS,
        DRIVE_TO_RIGHT_SCORE_POS,
        SCORE_MIDDLE_FLOWER,
        DRIVE_TO_PARK_SIDE,
        GO_TO_PARK,
        DONE
    }   //enum State

    private final Robot robot;
    private final AutoChoices autoChoices;
    private final TrcTimer timer;
    private final TrcEvent event;
    private final TrcStateMachine<State> sm;
    private boolean shooterIsEmpty = false;

    /**
     * Constructor: Create an instance of the object.
     *
     * @param robot specifies the robot object for providing access to various global objects.
     * @param autoChoices specifies the autoChoices object.
     */
    public CmdBioBuzzRightAuto(Robot robot, AutoChoices autoChoices)
    {
        this.robot = robot;
        this.autoChoices = autoChoices;

        timer = new TrcTimer(moduleName);
        event = new TrcEvent(moduleName);
        sm = new TrcStateMachine<>(moduleName);
    }   //CmdBioBuzzRightAuto

    //
    // Implements the TrcRobot.RobotCommand interface.
    //

    /**
     * This method starts the RobotCommand. It is called to set the state to start from the beginning. Typically,
     * you will reset the state machine to the initial state and reset any timers used by the command.
     */
    @Override
    public void start()
    {
        shooterIsEmpty = false;
        sm.start(State.START);
    }   //start

    /**
     * This method cancels the command if it is active.
     */
    @Override
    public void cancel()
    {
        timer.cancel();
        sm.stop();
    }   //cancel

    /**
     * This method checks if the current RobotCommand  is running.
     *
     * @return true if the command is running, false otherwise.
     */
    @Override
    public boolean isActive()
    {
        return sm.isEnabled();
    }   //isActive

    /**
     * This method must be called periodically by the caller to drive the command sequence forward.
     *
     * @param elapsedTime specifies the elapsed time in seconds since the start of the robot mode.
     * @return true if the command sequence is completed, false otherwise.
     */
    @Override
    public boolean cmdPeriodic(double elapsedTime)
    {
        State state = sm.checkReadyAndGetState();

        if (state == null)
        {
            robot.dashboard.displayPrintf(15, "State: disabled or waiting (nextState=" + sm.getNextState() + ")...");
        }
        else
        {
            State nextState;
            robot.dashboard.displayPrintf(15, "State: " + state);
            robot.globalTracer.tracePreStateInfo(sm.toString(), state);
            switch (state)
            {
                case START:
                    if (robot.intakeSubsystem != null)
                    {
                        robot.intakeSubsystem.subsystemAction(Intake.Action.DeployIntake, null);
                    }
                    // TODO (CodeReview): Is there a reason to have start delay?
                    // Do delay if necessary.
                    if (autoChoices.startDelay > 0.0)
                    {
                        robot.globalTracer.traceInfo(moduleName, "***** Do delay " + autoChoices.startDelay + "s.");
                        timer.set(autoChoices.startDelay, event);
                        sm.waitForEvents(State.SCORE_PRELOAD, event);
                    }
                    else
                    {
                        sm.setState(State.SCORE_PRELOAD);
                    }
                    break;

                case SCORE_PRELOAD:
                    if (robot.intake != null)
                    {
                        // Intake only, auto shoot runs the transfer once the shooter is ready.
                        robot.intake.setPower(Intake.Params.INTAKE_POWER);
                    }
                    if (robot.autoShootTask != null)
                    {
                        // No need for TipVision when scoring the preload, just shoot.
                        robot.autoShootTask.autoShoot(
                            null, event, RobotParams.Game.AUTO_BALLS_TO_SHOOT, RobotParams.Game.AUTO_SHOOT_TIMEOUT,
                            false);
                        // Shooter will be empty after we shoot.
                        shooterIsEmpty = true;
                        sm.waitForEvents(State.PICKUP_GARDEN, event);
                    }
                    else
                    {
                        sm.setState(State.PICKUP_GARDEN);
                    }
                    break;

                case PICKUP_GARDEN:
                    if (robot.intake != null)
                    {
                        robot.setIntakeOn(true);
                    }
                    robot.robotBase.purePursuitDrive.setMoveOutputLimit(0.3);
                    robot.robotBase.purePursuitDrive.start(
                        event, 0.0, false, null,
                        robot.adjustPoseByAlliance(
                            Dashboard.DashboardParams.alliance, RobotParams.Game.BLUE_GARDEN_PICKUP));
                    sm.waitForEvents(State.GOTO_LOOK_BACK, event);
                    break;

                case GOTO_LOOK_BACK:
                    // Finished picking up from garden, shooter is now not empty.
                    shooterIsEmpty = false;
                    robot.robotBase.purePursuitDrive.setMoveOutputLimit(1.0);
                    if (robot.intake != null)
                    {
                        robot.setIntakeOn(false);
                    }
                    // HiveTippedTrigger is always enabled by Robot.subsystemsInit when vision is available, so just go.
                    if (autoChoices.useTipVision && robot.vision != null && robot.vision.aprilTagWebcamVision != null)
                    {
                        robot.robotBase.purePursuitDrive.start(
                            event, 0.0, false, null,
                            robot.adjustPoseByAlliance(
                                Dashboard.DashboardParams.alliance, RobotParams.Game.BLUE_LOOK_BACK));
                        sm.waitForEvents(State.CHECK_IF_PRELOAD_TIPPED, event);
                    }
                    else
                    {
                        sm.setState(State.DRIVE_TO_LEFT_SIDE);
                    }
                    break;

                case CHECK_IF_PRELOAD_TIPPED:
                    // Hive up means it is ready to be shot at, so our preload did not score.
                    sm.setState(robot.vision.isTargetHiveUp()? State.SHOOT_MISSED_PRELOAD: State.DRIVE_TO_LEFT_SIDE);
                    break;

                case SHOOT_MISSED_PRELOAD:
                    if (robot.autoShootTask != null)
                    {
                        robot.autoShootTask.autoShoot(
                            null, event, RobotParams.Game.AUTO_BALLS_TO_SHOOT, RobotParams.Game.AUTO_SHOOT_TIMEOUT,
                            false);
                        // After we shot the garden pollens, shooter will be empty.
                        shooterIsEmpty = true;
                        sm.waitForEvents(State.DRIVE_TO_LEFT_SIDE, event);
                    }
                    else
                    {
                        sm.setState(State.DRIVE_TO_LEFT_SIDE);
                    }
                    break;

                case DRIVE_TO_LEFT_SIDE:
                    TrcPose2D[] lanePath =
                        autoChoices.driveLane == FtcAuto.DriveLane.Side?
                            RobotParams.Game.BLUE_SIDE_DRIVE_TO_LEFT_SIDE_PATH:
                            RobotParams.Game.BLUE_HIVE_DRIVE_TO_LEFT_SIDE_PATH;
                    if (!shooterIsEmpty)
                    {
                        // Still holding pollen: lane and score position are one continuous path.
                        TrcPose2D scorePos =
                            autoChoices.scorePos == FtcAuto.ScorePos.Close?
                                RobotParams.Game.BLUE_LEFT_CLOSE_SCORE_POS: RobotParams.Game.BLUE_LEFT_FAR_SCORE_POS;
                        TrcPose2D[] path = Arrays.copyOf(lanePath, lanePath.length + 1);
                        path[lanePath.length] = scorePos;
                        robot.robotBase.purePursuitDrive.start(
                            event, 0.0, false, null,
                            robot.adjustPathByAlliance(Dashboard.DashboardParams.alliance, false, false, path));
                        sm.waitForEvents(State.SCORE_GARDEN_POLLEN, event);
                    }
                    else
                    {
                        // Shooter is empty: just drive the lane, then go pick up a flower.
                        robot.robotBase.purePursuitDrive.start(
                            event, 0.0, false, null,
                            robot.adjustPathByAlliance(Dashboard.DashboardParams.alliance, false, false, lanePath));
                        sm.waitForEvents(
                            autoChoices.partnerCanScore? State.PICKUP_MIDDLE_FLOWER:
                                                         State.PICKUP_LEFT_SIDE_FLOWER,
                            event);
                    }
                    break;

                case SCORE_GARDEN_POLLEN:
                    // Partner can shoot: pick up the middle flower and continue on to the right side.
                    // Partner can't shoot: pick up the left side flower to score a second set of pollen.
                    nextState = autoChoices.partnerCanScore? State.PICKUP_MIDDLE_FLOWER: State.PICKUP_LEFT_SIDE_FLOWER;
                    if (robot.autoShootTask != null)
                    {
                        robot.autoShootTask.autoShoot(
                            null, event, RobotParams.Game.AUTO_BALLS_TO_SHOOT, RobotParams.Game.AUTO_SHOOT_TIMEOUT,
                            autoChoices.useTipVision);
                        shooterIsEmpty = true;
                        sm.waitForEvents(nextState, event);
                    }
                    else
                    {
                        sm.setState(nextState);
                    }
                    break;

                case PICKUP_LEFT_SIDE_FLOWER:
                    if (robot.intake != null)
                    {
                        robot.setIntakeOn(true);
                    }
                    robot.robotBase.purePursuitDrive.start(
                        event, 0.0, false, null,
                        robot.adjustPoseByAlliance(
                            Dashboard.DashboardParams.alliance, RobotParams.Game.BLUE_LEFT_FLOWER_APPROACH),
                        robot.adjustPoseByAlliance(
                            Dashboard.DashboardParams.alliance, RobotParams.Game.BLUE_LEFT_FLOWER_PICKUP));
                    sm.waitForEvents(State.DRIVE_TO_FLOWER_SCORE_POS, event);
                    break;

                case DRIVE_TO_FLOWER_SCORE_POS:
                    shooterIsEmpty = false;
                    if (robot.intake != null)
                    {
                        robot.setIntakeOn(false);
                    }
                    TrcPose2D flowerScorePos =
                        autoChoices.scorePos == FtcAuto.ScorePos.Close ? RobotParams.Game.BLUE_LEFT_CLOSE_SCORE_POS :
                        // autoChoices.scorePos == FtcAuto.ScorePos.Middle ? RobotParams.Game.BLUE_LEFT_MIDDLE_SCORE_POS :
                            RobotParams.Game.BLUE_LEFT_FAR_SCORE_POS;
                    robot.robotBase.purePursuitDrive.start(
                        event, 0.0, false, null,
                        robot.adjustPoseByAlliance(Dashboard.DashboardParams.alliance, flowerScorePos));
                    sm.waitForEvents(State.SCORE_LEFT_FLOWER, event);
                    break;

                case PICKUP_MIDDLE_FLOWER:
                    if (robot.intake != null)
                    {
                        robot.setIntakeOn(true);
                    }
                    robot.robotBase.purePursuitDrive.start(
                        event, 0.0, false, null,
                        robot.adjustPoseByAlliance(
                            Dashboard.DashboardParams.alliance, RobotParams.Game.BLUE_MIDDLE_FLOWER_APPROACH),
                        robot.adjustPoseByAlliance(
                            Dashboard.DashboardParams.alliance, RobotParams.Game.BLUE_MIDDLE_FLOWER_PICKUP));
                    sm.waitForEvents(State.CHECK_TIME_PERMITS, event);
                    break;

                case CHECK_TIME_PERMITS:
                    shooterIsEmpty = false;
                    if (robot.intake != null)
                    {
                        robot.setIntakeOn(false);
                    }
                    sm.setState(
                        RobotParams.Game.AUTO_PERIOD - elapsedTime > RobotParams.Game.MIN_TIME_TO_PARK?
                            State.DRIVE_TO_RIGHT_SCORE_POS: State.GO_TO_PARK);
                    break;

                case DRIVE_TO_RIGHT_SCORE_POS:
                    TrcPose2D rightScorePos =
                        autoChoices.scorePos == FtcAuto.ScorePos.Close ? RobotParams.Game.BLUE_RIGHT_CLOSE_SCORE_POS :
                        // autoChoices.scorePos == FtcAuto.ScorePos.Middle ? RobotParams.Game.BLUE_RIGHT_MIDDLE_SCORE_POS :
                            RobotParams.Game.BLUE_RIGHT_FAR_SCORE_POS;
                    robot.robotBase.purePursuitDrive.start(
                        event, 0.0, false, null,
                        robot.adjustPoseByAlliance(Dashboard.DashboardParams.alliance, rightScorePos));
                    sm.waitForEvents(State.SCORE_MIDDLE_FLOWER, event);
                    break;

                case SCORE_LEFT_FLOWER:
                    if (robot.autoShootTask != null)
                    {
                        robot.autoShootTask.autoShoot(
                            null, event, RobotParams.Game.AUTO_BALLS_TO_SHOOT, RobotParams.Game.AUTO_SHOOT_TIMEOUT,
                            autoChoices.useTipVision);
                        shooterIsEmpty = true;
                        sm.waitForEvents(State.GO_TO_PARK, event);
                    }
                    else
                    {
                        sm.setState(State.GO_TO_PARK);
                    }
                    break;

                case SCORE_MIDDLE_FLOWER:
                    if (robot.autoShootTask != null)
                    {
                        robot.autoShootTask.autoShoot(
                            null, event, RobotParams.Game.AUTO_BALLS_TO_SHOOT, RobotParams.Game.AUTO_SHOOT_TIMEOUT,
                            autoChoices.useTipVision);
                        shooterIsEmpty = true;
                        sm.waitForEvents(State.DRIVE_TO_PARK_SIDE, event);
                    }
                    else
                    {
                        sm.setState(State.DRIVE_TO_PARK_SIDE);
                    }
                    break;

                case DRIVE_TO_PARK_SIDE:
                    TrcPose2D[] parkLanePath =
                        autoChoices.driveLane == FtcAuto.DriveLane.Side?
                            RobotParams.Game.BLUE_SIDE_DRIVE_TO_LEFT_SIDE_PATH:
                            RobotParams.Game.BLUE_HIVE_DRIVE_TO_LEFT_SIDE_PATH;
                    TrcPose2D parkSidePose =
                        autoChoices.parkPos == FtcAuto.ParkPos.Left?
                            RobotParams.Game.BLUE_LEFT_PARK_POS: RobotParams.Game.BLUE_RIGHT_PARK_POS;
                    // Lane and destination are one continuous path so we don't stop at the end of the lane.
                    TrcPose2D[] parkPath = Arrays.copyOf(parkLanePath, parkLanePath.length + 1);
                    parkPath[parkLanePath.length] = parkSidePose;
                    robot.robotBase.purePursuitDrive.start(
                        event, 0.0, false, null,
                        robot.adjustPathByAlliance(
                            Dashboard.DashboardParams.alliance, false, false, parkPath));
                    sm.waitForEvents(State.DONE, event);
                    break;

                case GO_TO_PARK:
                    TrcPose2D parkPose =
                        autoChoices.parkPos == FtcAuto.ParkPos.Left ?
                            RobotParams.Game.BLUE_LEFT_PARK_POS : RobotParams.Game.BLUE_RIGHT_PARK_POS;
                    robot.robotBase.purePursuitDrive.start(
                        event, 0.0, false, null,
                        robot.adjustPoseByAlliance(Dashboard.DashboardParams.alliance, parkPose));
                    sm.waitForEvents(State.DONE, event);
                    break;

                case DONE:
                default:
                    // We are done.
                    cancel();
                    break;
            }
            robot.globalTracer.tracePostStateInfo(
                sm.toString(), state, robot.robotBase.driveBase, robot.robotBase.pidDrive,
                robot.robotBase.purePursuitDrive, null);
        }

        return !sm.isEnabled();
    }   //cmdPeriodic

}   //class CmdBioBuzzRightAuto
