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
 * This class implements the Pasteur autonomous strategy for the Left start position. It stays at the start position
 * and calls auto shoot with tip vision, so it waits for the hive to tip and then scores the 4 balls, and then parks.
 * It drives out toward the hive first so it doesn't clip the flower on the way to park.
 * If the Preload + Flower + Park type is chosen, it instead shoots the preload at the start position (without waiting
 * for the hive to tip), picks up the left flower, returns to the far score position (next to the start position),
 * shoots the flower pollen, and then parks.
 */
public class CmdPasteurLeftAuto implements TrcRobot.RobotCommand
{
    private static final String moduleName = CmdPasteurLeftAuto.class.getSimpleName();
    // Max time to wait for the shooter and the hive to tip before giving up and parking (in seconds).
    private static final double SHOOT_TIMEOUT = 20.0;
    // Time for the intake to pick up the pollen after reaching the flower (in seconds).
    private static final double FLOWER_INTAKE_DELAY = 1.0;

    private enum State
    {
        START,
        SCORE_PRELOAD,
        PICKUP_LEFT_FLOWER,
        WAIT_LEFT_FLOWER_INTAKE,
        RETURN_TO_SCORE_POS,
        SCORE_LEFT_FLOWER,
        GO_TO_PARK,
        DONE
    }   //enum State

    private final Robot robot;
    private final AutoChoices autoChoices;
    private final TrcTimer timer;
    private final TrcEvent event;
    private final TrcStateMachine<State> sm;
    private final boolean leftFlowerAuto;

    /**
     * Constructor: Creates an instance of the object.
     *
     * @param robot specifies the robot object for providing access to various global objects.
     * @param autoChoices specifies the autoChoices object.
     */
    public CmdPasteurLeftAuto(Robot robot, AutoChoices autoChoices)
    {
        this.robot = robot;
        this.autoChoices = autoChoices;
        leftFlowerAuto = autoChoices.pasteurLeftAutoType == FtcAuto.PasteurLeftAutoType.PreloadFlowerPark;
        timer = new TrcTimer(moduleName);
        event = new TrcEvent(moduleName);
        sm = new TrcStateMachine<>(moduleName);
    }   //CmdPasteurLeftAuto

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

                case PICKUP_LEFT_FLOWER:
                    robot.globalTracer.traceInfo(moduleName, "***** Preload + Flower + Park: pick up the left flower.");
                    if (robot.intake != null)
                    {
                        robot.setIntakeOn(true);
                        robot.intakeSubsystem.extendFlowerIntake();
                    }
                    robot.robotBase.purePursuitDrive.start(
                        event, 0.0, false, null,
                        robot.adjustPoseByAlliance(
                            Dashboard.DashboardParams.alliance, RobotParams.Game.BLUE_LEFT_FLOWER_APPROACH),
                        robot.adjustPoseByAlliance(
                            Dashboard.DashboardParams.alliance, RobotParams.Game.BLUE_LEFT_FLOWER_PICKUP));
                    sm.waitForEvents(State.WAIT_LEFT_FLOWER_INTAKE, event);
                    break;

                case WAIT_LEFT_FLOWER_INTAKE:
                    // Give the intake time to pick up the pollen before leaving the flower.
                    timer.set(FLOWER_INTAKE_DELAY, event);
                    sm.waitForEvents(State.RETURN_TO_SCORE_POS, event);
                    break;

                case RETURN_TO_SCORE_POS:
                    if (robot.intake != null)
                    {
                        robot.setIntakeOn(false);
                        robot.intakeSubsystem.retractFlowerIntake();
                    }
                    // Far score position is beside the start position, close to the flower.
                    robot.robotBase.purePursuitDrive.start(
                        event, 0.0, false, null,
                        robot.adjustPoseByAlliance(
                            Dashboard.DashboardParams.alliance, RobotParams.Game.BLUE_LEFT_FAR_SCORE_POS));
                    sm.waitForEvents(State.SCORE_LEFT_FLOWER, event);
                    break;

                case SCORE_LEFT_FLOWER:
                    if (robot.intake != null)
                    {
                        robot.intake.setPower(Intake.Params.INTAKE_POWER);
                    }
                    if (robot.autoShootTask != null)
                    {
                        robot.autoShootTask.autoShoot(
                            null, event, RobotParams.Game.AUTO_BALLS_TO_SHOOT, RobotParams.Game.AUTO_SHOOT_TIMEOUT,
                            false);
                        sm.waitForEvents(State.GO_TO_PARK, event);
                    }
                    else
                    {
                        sm.setState(State.GO_TO_PARK);
                    }
                    break;

                case SCORE_PRELOAD:
                    // Stay at the start position. Auto shoot with tip vision waits for the hive to tip up, then
                    // shoots the 4 balls.
                    if (robot.intake != null)
                    {
                        // Intake only, auto shoot runs the transfer once the shooter is ready.
                        robot.intake.setPower(Intake.Params.INTAKE_POWER);
                    }
                    if (leftFlowerAuto)
                    {
                        // Shoot the preload right away (no tip vision wait), then go get the flower.
                        if (robot.autoShootTask != null)
                        {
                            robot.autoShootTask.autoShoot(
                                null, event, RobotParams.Game.AUTO_BALLS_TO_SHOOT, RobotParams.Game.AUTO_SHOOT_TIMEOUT,
                                false);
                            sm.waitForEvents(State.PICKUP_LEFT_FLOWER, event);
                        }
                        else
                        {
                            sm.setState(State.PICKUP_LEFT_FLOWER);
                        }
                    }
                    else if (robot.autoShootTask != null)
                    {
                        robot.autoShootTask.autoShoot(
                            null, event, RobotParams.Game.AUTO_BALLS_TO_SHOOT, SHOOT_TIMEOUT, true);
                        sm.waitForEvents(State.GO_TO_PARK, SHOOT_TIMEOUT, event);
                    }
                    else
                    {
                        sm.setState(State.GO_TO_PARK);
                    }
                    break;

                case GO_TO_PARK:
                    // In case the state timed out before auto shoot finished.
                    robot.globalTracer.traceInfo(
                        moduleName, "***** Done shooting: eventSignaled=%b (false means timed out), pose=%s.",
                        event.isSignaled(), robot.robotBase.driveBase.getFieldPosition());
                    if (robot.autoShootTask != null)
                    {
                        robot.autoShootTask.cancel();
                    }
                    if (robot.intake != null)
                    {
                        robot.setIntakeOn(false);
                    }
                    // Drive out toward the hive first, to the park x position, so we don't run into the flower.
                    TrcPose2D parkPos =
                        autoChoices.parkPos == FtcAuto.ParkPos.Left?
                            RobotParams.Game.BLUE_LEFT_PARK_POS: RobotParams.Game.BLUE_RIGHT_PARK_POS;
                    TrcPose2D parkViaPose = new TrcPose2D(
                        parkPos.x, RobotParams.Game.STARTPOSE_BLUE_LEFT.y,
                        leftFlowerAuto?
                            RobotParams.Game.BLUE_LEFT_FAR_SCORE_POS.angle: RobotParams.Game.STARTPOSE_BLUE_LEFT.angle);
                    // Keep the heading we have (start heading, or the score heading for the flower auto), don't turn
                    // around to park.
                    TrcPose2D parkPose = new TrcPose2D(parkPos.x, parkPos.y, parkViaPose.angle);
                    TrcPose2D[] parkPath = new TrcPose2D[] {parkViaPose, parkPose};
                    robot.robotBase.purePursuitDrive.start(
                        event, 0.0, false, null,
                        robot.adjustPathByAlliance(Dashboard.DashboardParams.alliance, false, false, parkPath));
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

}   //class CmdPasteurLeftAuto
