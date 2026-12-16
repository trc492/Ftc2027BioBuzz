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
import trclib.pathdrive.TrcPose2D;
import trclib.robotcore.TrcCommand;
import trclib.robotcore.TrcEvent;
import trclib.robotcore.TrcStateMachine;
import trclib.timer.TrcTimer;

/**
 * This class implements the autonomous strategy for the Left start position.
 */
public class CmdBioBuzzLeftAuto extends TrcCommand
{
    private static final String moduleName = CmdBioBuzzLeftAuto.class.getSimpleName();

    private enum State
    {
        START,
        SCORE_PRELOAD,
        PICKUP_LEFT_FLOWER,
        DRIVE_TO_LEFT_FLOWER_SCORE_POS,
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

    /**
     * Constructor: Create an instance of the object.
     *
     * @param robot specifies the robot object for providing access to various global objects.
     * @param autoChoices specifies the autoChoices object.
     */
    public CmdBioBuzzLeftAuto(Robot robot, AutoChoices autoChoices)
    {
        super(moduleName);
        this.robot = robot;
        this.autoChoices = autoChoices;

        timer = new TrcTimer(moduleName);
        event = new TrcEvent(moduleName);
        sm = new TrcStateMachine<>(moduleName);
    }   //CmdBioBuzzLeftAuto

    //
    // Implements the TrcCommand abstract methods.
    //

    /**
     * This method is called by start to set up the command to run from the beginning.
     */
    @Override
    protected void startCommand()
    {
        sm.start(State.START);
    }   //startCommand

    /**
     * This method is called when the command is completed or canceled to stop it.
     *
     * @param completed specifies true if the command completed, false if it was canceled.
     */
    @Override
    protected void stopCommand(boolean completed)
    {
        timer.cancel();
        sm.stop();
    }   //stopCommand

    /**
     * This method is called periodically on the main robot thread to run the command sequence.
     *
     * @param elapsedTime specifies the elapsed time in seconds since the start of the robot mode.
     * @return true if the command sequence is completed, false otherwise.
     */
    @Override
    protected boolean runCmdTask(double elapsedTime)
    {
        State state = sm.checkReadyAndGetState();

        if (state == null)
        {
            robot.dashboard.displayPrintf(15, "State: disabled or waiting (nextState=" + sm.getNextState() + ")...");
        }
        else
        {
            robot.dashboard.displayPrintf(15, "State: " + state);
            robot.globalTracer.tracePreStateInfo(sm.toString(), state);
            switch (state)
            {
                case START:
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
                    if (robot.autoShootTask != null)
                    {
                        // No need for TipVision when scoring the preload, just shoot.
                        robot.autoShootTask.autoShoot(
                            null, event, RobotParams.Game.AUTO_BALLS_TO_SHOOT, RobotParams.Game.AUTO_SHOOT_TIMEOUT,
                            false);
                        sm.waitForEvents(State.PICKUP_LEFT_FLOWER, event);
                    }
                    else
                    {
                        sm.setState(State.PICKUP_LEFT_FLOWER);
                    }
                    break;

                case PICKUP_LEFT_FLOWER:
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
                    sm.waitForEvents(State.DRIVE_TO_LEFT_FLOWER_SCORE_POS, event);
                    break;

                case DRIVE_TO_LEFT_FLOWER_SCORE_POS:
                    if (robot.intake != null)
                    {
                        robot.setIntakeOn(false);
                    }
                    TrcPose2D leftFlowerScorePos =
                        autoChoices.scorePos == FtcAuto.ScorePos.Close ? RobotParams.Game.BLUE_LEFT_CLOSE_SCORE_POS :
                            // autoChoices.scorePos == FtcAuto.ScorePos.Middle ? RobotParams.Game.BLUE_LEFT_MIDDLE_SCORE_POS :
                            RobotParams.Game.BLUE_LEFT_FAR_SCORE_POS;
                    robot.robotBase.purePursuitDrive.start(
                            event, 0.0, false, null,
                            robot.adjustPoseByAlliance(Dashboard.DashboardParams.alliance, leftFlowerScorePos));
                    sm.waitForEvents(State.SCORE_LEFT_FLOWER, event);
                    break;

                case SCORE_LEFT_FLOWER:
                    if (robot.autoShootTask != null)
                    {
                        robot.autoShootTask.autoShoot(
                            null, event, RobotParams.Game.AUTO_BALLS_TO_SHOOT, RobotParams.Game.AUTO_SHOOT_TIMEOUT,
                            autoChoices.useTipVision);
                        sm.waitForEvents(State.PICKUP_MIDDLE_FLOWER, event);
                    }
                    else
                    {
                        sm.setState(State.PICKUP_MIDDLE_FLOWER);
                    }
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

                case SCORE_MIDDLE_FLOWER:
                    if (robot.autoShootTask != null)
                    {
                        robot.autoShootTask.autoShoot(
                            null, event, RobotParams.Game.AUTO_BALLS_TO_SHOOT, RobotParams.Game.AUTO_SHOOT_TIMEOUT,
                            autoChoices.useTipVision);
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
                    sm.stop();
                    break;
            }
            robot.globalTracer.tracePostStateInfo(
                sm.toString(), state, robot.robotBase.driveBase, robot.robotBase.pidDrive,
                robot.robotBase.purePursuitDrive, null);
        }

        return !sm.isEnabled();
    }   //runCmdTask

}   //class CmdBioBuzzLeftAuto
