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
 * This class implements the Turing autonomous strategy for the Left start position. It shoots the preload after
 * waiting for the hive to tip and then parks.
 */
public class CmdTuringLeftAuto implements TrcRobot.RobotCommand
{
    private static final String moduleName = CmdTuringLeftAuto.class.getSimpleName();
    // Shoot one tile sideways from the start position, closer to the hive (Blue alliance).
    private static final TrcPose2D SHOOT_POS = new TrcPose2D(
        RobotParams.Game.STARTPOSE_BLUE_LEFT.x - RobotParams.Field.fullTileInches,
        RobotParams.Game.STARTPOSE_BLUE_LEFT.y, RobotParams.Game.STARTPOSE_BLUE_LEFT.angle);

    private enum State
    {
        START,
        DRIVE_TO_SHOOT_POS,
        SCORE_PRELOAD,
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
     * Constructor: Creates an instance of the object.
     *
     * @param robot specifies the robot object for providing access to various global objects.
     * @param autoChoices specifies the autoChoices object.
     */
    public CmdTuringLeftAuto(Robot robot, AutoChoices autoChoices)
    {
        this.robot = robot;
        this.autoChoices = autoChoices;

        timer = new TrcTimer(moduleName);
        event = new TrcEvent(moduleName);
        sm = new TrcStateMachine<>(moduleName);
    }   //CmdTuringLeftAuto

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
            robot.dashboard.displayPrintf(15, "State: " + state);
            robot.globalTracer.tracePreStateInfo(sm.toString(), state);
            switch (state)
            {
                case START:
                    if (robot.intakeSubsystem != null)
                    {
                        robot.intakeSubsystem.subsystemAction(Intake.Action.DeployIntake, null);
                    }
                    if (autoChoices.startDelay > 0.0)
                    {
                        robot.globalTracer.traceInfo(moduleName, "***** Do delay " + autoChoices.startDelay + "s.");
                        timer.set(autoChoices.startDelay, event);
                        sm.waitForEvents(State.DRIVE_TO_SHOOT_POS, event);
                    }
                    else
                    {
                        sm.setState(State.DRIVE_TO_SHOOT_POS);
                    }
                    break;

                case DRIVE_TO_SHOOT_POS:
                    robot.robotBase.purePursuitDrive.start(
                        event, 0.0, false, null,
                        robot.adjustPoseByAlliance(Dashboard.DashboardParams.alliance, SHOOT_POS));
                    sm.waitForEvents(State.SCORE_PRELOAD, event);
                    break;

                case SCORE_PRELOAD:
                    // The shoot timeout covers waiting for the hive to tip, then we go park.
                    if (robot.autoShootTask != null)
                    {
                        robot.autoShootTask.autoShoot(
                            null, event, RobotParams.Game.AUTO_BALLS_TO_SHOOT, 12.0, true);
                        sm.waitForEvents(State.DRIVE_TO_PARK_SIDE, 12.0, event);
                    }
                    else
                    {
                        sm.setState(State.DRIVE_TO_PARK_SIDE);
                    }
                    break;

                case DRIVE_TO_PARK_SIDE:
                    // TODO (CodeReview): Combine this with GO_TO_PARK.
                    // In case the state timed out before auto shoot finished.
                    if (robot.autoShootTask != null)
                    {
                        robot.autoShootTask.cancel();
                    }
                    // Drive out toward the hive first, to the park x position, so we don't run into the flower.
                    double parkX =
                        autoChoices.parkPos == FtcAuto.ParkPos.Left?
                            RobotParams.Game.BLUE_LEFT_PARK_POS.x: RobotParams.Game.BLUE_RIGHT_PARK_POS.x;
                    TrcPose2D parkViaPose = new TrcPose2D(
                        parkX, RobotParams.Game.STARTPOSE_BLUE_LEFT.y, RobotParams.Game.STARTPOSE_BLUE_LEFT.angle);
                    robot.robotBase.purePursuitDrive.start(
                        event, 0.0, false, null,
                        robot.adjustPoseByAlliance(Dashboard.DashboardParams.alliance, parkViaPose));
                    sm.waitForEvents(State.GO_TO_PARK, event);
                    break;

                case GO_TO_PARK:
                    TrcPose2D parkPose =
                        autoChoices.parkPos == FtcAuto.ParkPos.Left?
                            RobotParams.Game.BLUE_LEFT_PARK_POS: RobotParams.Game.BLUE_RIGHT_PARK_POS;
                    robot.robotBase.purePursuitDrive.start(
                        event, 0.0, false, null,
                        robot.adjustPoseByAlliance(Dashboard.DashboardParams.alliance, parkPose));
                    sm.waitForEvents(State.DONE, event);
                    break;

                case DONE:
                default:
                    // We are done, cancel everything.
                    robot.cancelAll();
                    cancel();
                    break;
            }
            robot.globalTracer.tracePostStateInfo(
                sm.toString(), state, robot.robotBase.driveBase, robot.robotBase.pidDrive,
                robot.robotBase.purePursuitDrive, null);
        }

        return !sm.isEnabled();
    }   //cmdPeriodic

}   //class CmdTuringLeftAuto
