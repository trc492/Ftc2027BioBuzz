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
import trclib.pathdrive.TrcPurePursuitDrive;
import trclib.robotcore.TrcEvent;
import trclib.robotcore.TrcRobot;
import trclib.robotcore.TrcStateMachine;
import trclib.timer.TrcTimer;

/**
 * This class implements the Turing autonomous strategy for the Right start position. It shoots the preload, picks up
 * the balls from the garden and then parks.
 */
public class CmdTuringRightAuto implements TrcRobot.RobotCommand
{
    private static final String moduleName = CmdTuringRightAuto.class.getSimpleName();
    // Shoot one tile sideways from the start position, closer to the hive (Blue alliance).
    private static final TrcPose2D SHOOT_POS = new TrcPose2D(
        RobotParams.Game.STARTPOSE_BLUE_RIGHT.x + RobotParams.Field.fullTileInches - 6.0,
        RobotParams.Game.STARTPOSE_BLUE_RIGHT.y, RobotParams.Game.STARTPOSE_BLUE_RIGHT.angle);
    // Garden pickup position (Blue alliance). Adjust x/y here if it needs tuning.
    private static final TrcPose2D GARDEN_PICKUP_POS = new TrcPose2D(
        RobotParams.Game.BLUE_GARDEN_PICKUP.x, RobotParams.Game.BLUE_GARDEN_PICKUP.y,
        RobotParams.Game.BLUE_GARDEN_PICKUP.angle);
    // Side lane point between the garden and the park position (Blue alliance), clear of the flower.
    private static final TrcPose2D PARK_VIA_POS = new TrcPose2D(-5.0, 42.0, 0.0);
    // Straight out from the shoot position, 6 inches further from the wall than the side lane point so we don't clip
    // the hive corner or the flower when leaving it.
    private static final TrcPose2D LOOK_BACK_EXIT_POS =
        new TrcPose2D(SHOOT_POS.x, PARK_VIA_POS.y - 6.0, PARK_VIA_POS.angle);
    // Time for the turret to aim and vision to see the hive after returning to the shoot position (in seconds).
    private static final double LOOK_BACK_SETTLE_TIME = 1.0;

    private enum State
    {
        START,
        DRIVE_TO_SHOOT_POS,
        SCORE_PRELOAD,
        RETURN_TO_START,
        PICKUP_GARDEN,
        DRIVE_BACK_TO_SHOOT_POS,
        WAIT_FOR_VISION,
        CHECK_IF_TIPPED,
        SHOOT_MISSED,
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
    public CmdTuringRightAuto(Robot robot, AutoChoices autoChoices)
    {
        this.robot = robot;
        this.autoChoices = autoChoices;

        timer = new TrcTimer(moduleName);
        event = new TrcEvent(moduleName);
        sm = new TrcStateMachine<>(moduleName);
    }   //CmdTuringRightAuto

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
                    if (robot.intake != null)
                    {
                        // Intake only, auto shoot runs the transfer once the shooter is ready.
                        robot.intake.setPower(Intake.Params.INTAKE_POWER);
                    }
                    if (robot.autoShootTask != null)
                    {
                        robot.autoShootTask.autoShoot(
                            null, event, RobotParams.Game.AUTO_BALLS_TO_SHOOT, 6.0, false);
                        sm.waitForEvents(State.RETURN_TO_START, event);
                    }
                    else
                    {
                        sm.setState(State.RETURN_TO_START);
                    }
                    break;

                case RETURN_TO_START:
                    robot.robotBase.purePursuitDrive.start(
                        event, 0.0, false, null,
                        robot.adjustPoseByAlliance(
                            Dashboard.DashboardParams.alliance, RobotParams.Game.STARTPOSE_BLUE_RIGHT));
                    sm.waitForEvents(State.PICKUP_GARDEN, event);
                    break;

                case PICKUP_GARDEN:
                    if (robot.intake != null)
                    {
                        robot.setIntakeOn(true);
                    }
                    robot.robotBase.purePursuitDrive.setMoveOutputLimit(0.2);
                    robot.robotBase.purePursuitDrive.start(
                        event, 0.0, false, null,
                        robot.adjustPoseByAlliance(Dashboard.DashboardParams.alliance, GARDEN_PICKUP_POS));
                    sm.waitForEvents(
                        autoChoices.lookBack? State.DRIVE_BACK_TO_SHOOT_POS: State.GO_TO_PARK, event);
                    break;

                case DRIVE_BACK_TO_SHOOT_POS:
                    // Stop the transfer (intake stays on), auto shoot runs it once the shooter is ready.
                    if (robot.shooterSubsystem != null)
                    {
                        robot.shooterSubsystem.stopTransfer(null);
                    }
                    robot.robotBase.purePursuitDrive.setMoveOutputLimit(1.0);
                    robot.robotBase.purePursuitDrive.start(
                        event, 0.0, false, null,
                        robot.adjustPoseByAlliance(Dashboard.DashboardParams.alliance, SHOOT_POS));
                    sm.waitForEvents(State.SHOOT_MISSED, event);
                    break;

//                case WAIT_FOR_VISION:
//                    // TODO (CodeReview): turn this time, 1 sec is too long.
//                    timer.set(LOOK_BACK_SETTLE_TIME, event);
//                    sm.waitForEvents(State.CHECK_IF_TIPPED, event);
//                    break;
//
//                case CHECK_IF_TIPPED:
//                    if (robot.intake != null)
//                    {
//                        robot.intake.cancel();
//                    }
//                    // Hive up means it is ready to be shot at, so our balls did not tip it.
//                    sm.setState(
//                        robot.vision != null && robot.vision.isTargetHiveUp()? State.SHOOT_MISSED: State.GO_TO_PARK);
//                    break;

                case SHOOT_MISSED:
                    // Intake must be on when shooting because it feeds the balls to the shooter. Don't start the
                    // transfer here, auto shoot runs it once the shooter is ready.
                    if (robot.intake != null)
                    {
                        robot.intake.setPower(Intake.Params.INTAKE_POWER);
                    }
                    if (robot.autoShootTask != null)
                    {
                        robot.autoShootTask.autoShoot(
                            null, event, RobotParams.Game.AUTO_BALLS_TO_SHOOT, 6.0, false);
                        sm.waitForEvents(State.GO_TO_PARK, event);
                    }
                    else
                    {
                        sm.setState(State.GO_TO_PARK);
                    }
                    break;

                case GO_TO_PARK:
                    // Coming straight from the garden pickup (no look back): the transfer is still on, turn it off.
                    if (!autoChoices.lookBack && robot.shooterSubsystem != null)
                    {
                        robot.shooterSubsystem.stopTransfer(null);
                    }
                    robot.robotBase.purePursuitDrive.setMoveOutputLimit(1.0);
                    TrcPose2D parkPos =
                        autoChoices.parkPos == FtcAuto.ParkPos.Left?
                            RobotParams.Game.BLUE_LEFT_PARK_POS: RobotParams.Game.BLUE_RIGHT_PARK_POS;
                    // Keep the current heading, don't turn around to park.
                    TrcPose2D parkPose = new TrcPose2D(parkPos.x, parkPos.y, PARK_VIA_POS.angle);
                    // Go through an intermediate point so we don't run into the hive or the flower on the way to park.
                    TrcPose2D[] parkPath = new TrcPose2D[]
                        {autoChoices.lookBack? LOOK_BACK_EXIT_POS: PARK_VIA_POS, parkPose};
                    robot.robotBase.purePursuitDrive.start(
                        event, 0.0, false,
                        // Keep the intake on until we pass the first waypoint (exit or park via pose).
                        (ctxt, canceled) ->
                        {
                            TrcPurePursuitDrive.WaypointContext wpCtxt = (TrcPurePursuitDrive.WaypointContext) ctxt;
                            if (wpCtxt.index == 1 && robot.intake != null)
                            {
                                robot.setIntakeOn(false);
                            }
                        },
                        robot.adjustPathByAlliance(Dashboard.DashboardParams.alliance, false, false, parkPath));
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

}   //class CmdTuringRightAuto
