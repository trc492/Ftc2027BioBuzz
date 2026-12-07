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
 * This class implements the Pasteur autonomous strategy for the Right start position (a copy of another team's
 * "2 tip" auto). All poses are Blue alliance and are mirrored for Red. We stay on our own hive side of the field
 * (Y = 11.77, the middle of our half of the hive) and every leg is a single continuous drive with as few waypoints
 * as possible. The sequence is:
 * <ul>
 *   <li>Shoot the preload at the start position.</li>
 *   <li>Pick up from the garden and drive back to the tip check position, facing the hive straight on.</li>
 *   <li>Check if the preload tipped the hive. If it did not, shoot the garden balls right there.</li>
 *   <li>Go under the hive to the left side and shoot at the score position (close to the hive or near the flower).</li>
 *   <li>Pick up the left flower, return to the score position and shoot.</li>
 *   <li>Pick up the middle flower, come back to the left side score position and shoot.</li>
 *   <li>Park.</li>
 * </ul>
 */
public class CmdPasteurRightWithAllianceAuto implements TrcRobot.RobotCommand
{
    private static final String moduleName = CmdPasteurRightWithAllianceAuto.class.getSimpleName();
    // Tip check position: same spot as the start position but facing the hive (+X) straight on.
    private static final TrcPose2D TIP_CHECK_POS = new TrcPose2D(
        RobotParams.Game.STARTPOS_BLUE_RIGHT_X, RobotParams.Game.STARTPOS_BLUE_Y, 90.0);
    // Time for the intake to pick up the pollen after reaching a flower (in seconds).
    private static final double FLOWER_INTAKE_DELAY = 1.0;
    private static final double MIN_TIME_AFTER_TIP_CHECK = 12.0;
    private static final int UNTIPPED_BALLS_TO_SHOOT = 1;

    private enum State
    {
        START,
        SCORE_PRELOAD,
        PICKUP_GARDEN,
        RETURN_TO_TIP_CHECK_POS,
        CHECK_IF_PRELOAD_TIPPED,
        SHOOT_MISSED_PRELOAD,
        DRIVE_TO_LEFT_SIDE,
        SCORE_GARDEN_POLLEN,
        PICKUP_LEFT_FLOWER,
        WAIT_LEFT_FLOWER_INTAKE,
        DRIVE_TO_LEFT_SCORE_POS,
        CHECK_IF_HIVE_TIPPED,
        SHOOT_UNTIPPED_HIVE,
        DRIVE_TO_RIGHT_SCORE_POS,
        SCORE_LEFT_FLOWER,
        CHECK_TIME_AFTER_LEFT_FLOWER,
        PICKUP_MIDDLE_FLOWER,
        WAIT_MIDDLE_FLOWER_INTAKE,
        CHECK_TIME_PERMITS,
        RETURN_TO_SCORE_POS,
        SCORE_MIDDLE_FLOWER,
        GO_TO_PARK,
        DONE
    }   //enum State

    private final Robot robot;
    private final AutoChoices autoChoices;
    private final TrcTimer timer;
    private final TrcEvent event;
    private final TrcStateMachine<State> sm;
    private boolean shooterIsEmpty = false;
    private boolean scoreOnRightSide = false;
    private boolean onRightSide = false;

    /**
     * Constructor: Creates an instance of the object.
     *
     * @param robot specifies the robot object for providing access to various global objects.
     * @param autoChoices specifies the autoChoices object.
     */
    public CmdPasteurRightWithAllianceAuto(Robot robot, AutoChoices autoChoices)
    {
        this.robot = robot;
        this.autoChoices = autoChoices;

        timer = new TrcTimer(moduleName);
        event = new TrcEvent(moduleName);
        sm = new TrcStateMachine<>(moduleName);
    }   //CmdPasteurRightWithAllianceAuto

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
        scoreOnRightSide = false;
        onRightSide = false;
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

                case SCORE_PRELOAD:
                    // Shoot the 4 preload right at the start position.
                    if (robot.intake != null)
                    {
                        // Intake only, auto shoot runs the transfer once the shooter is ready.
                        robot.intake.setPower(Intake.Params.INTAKE_POWER);
                    }
                    if (robot.autoShootTask != null)
                    {
                        robot.autoShootTask.autoShoot(
                            null, event, RobotParams.Game.AUTO_BALLS_TO_SHOOT, RobotParams.Game.AUTO_SHOOT_TIMEOUT,
                            false);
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
                    sm.waitForEvents(State.RETURN_TO_TIP_CHECK_POS, event);
                    break;

                case RETURN_TO_TIP_CHECK_POS:
                    // Finished picking up from garden, shooter is now not empty.
                    shooterIsEmpty = false;
                    robot.robotBase.purePursuitDrive.setMoveOutputLimit(1.0);
                    if (robot.intake != null)
                    {
                        robot.setIntakeOn(false);
                    }
                    // Straight back along the wall side to the tip check position, ending up facing the hive.
                    robot.robotBase.purePursuitDrive.start(
                        event, 0.0, false, null,
                        robot.adjustPoseByAlliance(Dashboard.DashboardParams.alliance, TIP_CHECK_POS));
                    sm.waitForEvents(
                        robot.vision != null && robot.vision.aprilTagWebcamVision != null?
                            State.CHECK_IF_PRELOAD_TIPPED: State.DRIVE_TO_LEFT_SIDE,
                        event);
                    break;

                case CHECK_IF_PRELOAD_TIPPED:
                    // Hive up means it is ready to be shot at, so our preload did not score.
                    sm.setState(robot.vision.isTargetHiveUp()? State.SHOOT_MISSED_PRELOAD: State.DRIVE_TO_LEFT_SIDE);
                    break;

                case SHOOT_MISSED_PRELOAD:
                    // Shoot the garden balls at the hive we failed to tip, still facing it straight on.
                    if (robot.intake != null)
                    {
                        robot.intake.setPower(Intake.Params.INTAKE_POWER);
                    }
                    if (robot.autoShootTask != null)
                    {
                        robot.autoShootTask.autoShoot(
                            null, event, RobotParams.Game.AUTO_BALLS_TO_SHOOT, RobotParams.Game.AUTO_SHOOT_TIMEOUT,
                            false);
                        shooterIsEmpty = true;
                        sm.waitForEvents(State.DRIVE_TO_LEFT_SIDE, event);
                    }
                    else
                    {
                        sm.setState(State.DRIVE_TO_LEFT_SIDE);
                    }
                    break;

                case DRIVE_TO_LEFT_SIDE:
                    if (!shooterIsEmpty)
                    {
                        TrcPose2D[] path = getCrossingPath(false, getLeftScorePos());
                        robot.robotBase.purePursuitDrive.start(
                            event, 0.0, false, null,
                            robot.adjustPathByAlliance(Dashboard.DashboardParams.alliance, false, false, path));
                        sm.waitForEvents(State.SCORE_GARDEN_POLLEN, event);
                    }
                    else
                    {
                        TrcPose2D[] path = getCrossingPath(
                            false, RobotParams.Game.BLUE_LEFT_FLOWER_APPROACH,
                            RobotParams.Game.BLUE_LEFT_FLOWER_PICKUP);
                        robot.robotBase.purePursuitDrive.start(
                            event, 0.0, false,
                            (ctxt, canceled) ->
                            {
                                TrcPurePursuitDrive.WaypointContext wpCtxt =
                                    (TrcPurePursuitDrive.WaypointContext) ctxt;
                                if (wpCtxt.index >= path.length - 2 && robot.intake != null)
                                {
                                    robot.setIntakeOn(true);
                                    robot.intakeSubsystem.extendFlowerIntake();
                                }
                            },
                            robot.adjustPathByAlliance(Dashboard.DashboardParams.alliance, false, false, path));
                        sm.waitForEvents(State.WAIT_LEFT_FLOWER_INTAKE, event);
                    }
                    break;

                case SCORE_GARDEN_POLLEN:
                    if (robot.intake != null)
                    {
                        robot.intake.setPower(Intake.Params.INTAKE_POWER);
                    }
                    if (robot.autoShootTask != null)
                    {
                        robot.autoShootTask.autoShoot(
                            null, event, RobotParams.Game.AUTO_BALLS_TO_SHOOT, RobotParams.Game.AUTO_SHOOT_TIMEOUT,
                            false);
                        shooterIsEmpty = true;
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
                    sm.waitForEvents(State.DRIVE_TO_LEFT_SCORE_POS, event);
                    break;

                case DRIVE_TO_LEFT_SCORE_POS:
                    shooterIsEmpty = false;
                    if (robot.intake != null)
                    {
                        robot.setIntakeOn(false);
                        robot.intakeSubsystem.retractFlowerIntake();
                    }
                    robot.robotBase.purePursuitDrive.start(
                        event, 0.0, false, null,
                        robot.adjustPoseByAlliance(Dashboard.DashboardParams.alliance, getLeftScorePos()));
                    sm.waitForEvents(State.CHECK_IF_HIVE_TIPPED, event);
                    break;

                case CHECK_IF_HIVE_TIPPED:
                    if (robot.vision == null || robot.vision.aprilTagWebcamVision == null)
                    {
                        sm.setState(State.SCORE_LEFT_FLOWER);
                    }
                    else
                    {
                        scoreOnRightSide = !robot.vision.isTargetHiveUp();
                        sm.setState(scoreOnRightSide? State.DRIVE_TO_RIGHT_SCORE_POS: State.SHOOT_UNTIPPED_HIVE);
                    }
                    break;

                case SHOOT_UNTIPPED_HIVE:
                    if (robot.intake != null)
                    {
                        robot.intake.setPower(Intake.Params.INTAKE_POWER);
                    }
                    if (robot.autoShootTask != null)
                    {
                        robot.autoShootTask.autoShoot(
                            null, event, UNTIPPED_BALLS_TO_SHOOT, RobotParams.Game.AUTO_SHOOT_TIMEOUT, false);
                        sm.waitForEvents(State.CHECK_TIME_AFTER_LEFT_FLOWER, event);
                    }
                    else
                    {
                        sm.setState(State.CHECK_TIME_AFTER_LEFT_FLOWER);
                    }
                    break;

                case DRIVE_TO_RIGHT_SCORE_POS:
                    onRightSide = true;
                    TrcPose2D[] rightPath = getCrossingPath(true, getRightScorePos());
                    robot.robotBase.purePursuitDrive.start(
                        event, 0.0, false, null,
                        robot.adjustPathByAlliance(Dashboard.DashboardParams.alliance, false, false, rightPath));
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
                        shooterIsEmpty = true;
                        sm.waitForEvents(State.CHECK_TIME_AFTER_LEFT_FLOWER, event);
                    }
                    else
                    {
                        sm.setState(State.CHECK_TIME_AFTER_LEFT_FLOWER);
                    }
                    break;

                case CHECK_TIME_AFTER_LEFT_FLOWER:
                    sm.setState(
                        RobotParams.Game.AUTO_PERIOD - elapsedTime > MIN_TIME_AFTER_TIP_CHECK?
                            State.PICKUP_MIDDLE_FLOWER: State.GO_TO_PARK);
                    break;

                case PICKUP_MIDDLE_FLOWER:
                    if (robot.intake != null)
                    {
                        robot.setIntakeOn(true);
                        robot.intakeSubsystem.extendFlowerIntake();
                    }
                    if (onRightSide)
                    {
                        robot.robotBase.purePursuitDrive.start(
                            event, 0.0, false, null,
                            robot.adjustPoseByAlliance(
                                Dashboard.DashboardParams.alliance, RobotParams.Game.BLUE_MIDDLE_FLOWER_PICKUP));
                    }
                    else
                    {
                        robot.robotBase.purePursuitDrive.start(
                            event, 0.0, false, null,
                            robot.adjustPoseByAlliance(
                                Dashboard.DashboardParams.alliance, RobotParams.Game.BLUE_MIDDLE_FLOWER_APPROACH),
                            robot.adjustPoseByAlliance(
                                Dashboard.DashboardParams.alliance, RobotParams.Game.BLUE_MIDDLE_FLOWER_PICKUP));
                    }
                    onRightSide = false;
                    sm.waitForEvents(State.WAIT_MIDDLE_FLOWER_INTAKE, event);
                    break;

                case WAIT_MIDDLE_FLOWER_INTAKE:
                    // Give the intake time to pick up the pollen before leaving the flower.
                    timer.set(FLOWER_INTAKE_DELAY, event);
                    sm.waitForEvents(State.CHECK_TIME_PERMITS, event);
                    break;

                case CHECK_TIME_PERMITS:
                    shooterIsEmpty = false;
                    if (robot.intake != null)
                    {
                        robot.setIntakeOn(false);
                        robot.intakeSubsystem.retractFlowerIntake();
                    }
                    sm.setState(
                        RobotParams.Game.AUTO_PERIOD - elapsedTime > MIN_TIME_AFTER_TIP_CHECK?
                            State.RETURN_TO_SCORE_POS: State.GO_TO_PARK);
                    break;

                case RETURN_TO_SCORE_POS:
                    if (scoreOnRightSide)
                    {
                        onRightSide = true;
                        robot.robotBase.purePursuitDrive.start(
                            event, 0.0, false, null,
                            robot.adjustPoseByAlliance(Dashboard.DashboardParams.alliance, getRightScorePos()));
                    }
                    else
                    {
                        TrcPose2D[] path = getCrossingPath(false, getLeftScorePos());
                        robot.robotBase.purePursuitDrive.start(
                            event, 0.0, false, null,
                            robot.adjustPathByAlliance(Dashboard.DashboardParams.alliance, false, false, path));
                    }
                    sm.waitForEvents(State.SCORE_MIDDLE_FLOWER, event);
                    break;

                case SCORE_MIDDLE_FLOWER:
                    if (robot.intake != null)
                    {
                        robot.intake.setPower(Intake.Params.INTAKE_POWER);
                    }
                    if (robot.autoShootTask != null)
                    {
                        robot.autoShootTask.autoShoot(
                            null, event, RobotParams.Game.AUTO_BALLS_TO_SHOOT, RobotParams.Game.AUTO_SHOOT_TIMEOUT,
                            false);
                        shooterIsEmpty = true;
                        sm.waitForEvents(State.GO_TO_PARK, event);
                    }
                    else
                    {
                        sm.setState(State.GO_TO_PARK);
                    }
                    break;

                case GO_TO_PARK:
                    TrcPose2D parkPose =
                        autoChoices.parkPos == FtcAuto.ParkPos.Left?
                            RobotParams.Game.BLUE_LEFT_PARK_POS: RobotParams.Game.BLUE_RIGHT_PARK_POS;
                    if (onRightSide)
                    {
                        TrcPose2D[] path = getCrossingPath(false, parkPose);
                        robot.robotBase.purePursuitDrive.start(
                            event, 0.0, false, null,
                            robot.adjustPathByAlliance(Dashboard.DashboardParams.alliance, false, false, path));
                    }
                    else
                    {
                        robot.robotBase.purePursuitDrive.start(
                            event, 0.0, false, null,
                            robot.adjustPoseByAlliance(Dashboard.DashboardParams.alliance, parkPose));
                    }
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

    /**
     * This method returns the Blue alliance score position on the left side of the field according to the score
     * position choice: Close is directly in front of the hive, Far is near the left flower (shortest trip
     * to and from the flower pickup).
     *
     * @return left side score position.
     */
    private TrcPose2D getLeftScorePos()
    {
        return autoChoices.scorePos == FtcAuto.ScorePos.Close?
            RobotParams.Game.BLUE_LEFT_CLOSE_SCORE_POS: RobotParams.Game.BLUE_LEFT_FAR_SCORE_POS;
    }   //getLeftScorePos

    /**
     * This method returns the Blue alliance path that crosses the field using the drive lane choice and then goes to
     * the given poses.
     *
     * @param toRightSide specifies true to cross to the right side, false to cross to the left side.
     * @param endPoses specifies the poses to go to after the drive lane.
     * @return crossing path.
     */
    private TrcPose2D[] getCrossingPath(boolean toRightSide, TrcPose2D... endPoses)
    {
        TrcPose2D[] lanePath =
            autoChoices.driveLane == FtcAuto.DriveLane.Side?
                RobotParams.Game.BLUE_SIDE_DRIVE_TO_LEFT_SIDE_PATH:
                RobotParams.Game.BLUE_HIVE_DRIVE_TO_LEFT_SIDE_PATH;
        TrcPose2D[] path = new TrcPose2D[lanePath.length + endPoses.length];

        for (int i = 0; i < lanePath.length; i++)
        {
            path[i] = lanePath[toRightSide? lanePath.length - 1 - i: i];
        }
        System.arraycopy(endPoses, 0, path, lanePath.length, endPoses.length);

        return path;
    }   //getCrossingPath

    /**
     * This method returns the Blue alliance score position on the right side of the field according to the score
     * position choice.
     *
     * @return right side score position.
     */
    private TrcPose2D getRightScorePos()
    {
        return autoChoices.scorePos == FtcAuto.ScorePos.Close?
            RobotParams.Game.BLUE_RIGHT_CLOSE_SCORE_POS: RobotParams.Game.BLUE_RIGHT_FAR_SCORE_POS;
    }   //getRightScorePos
}   //class CmdPasteurRightWithAllianceAuto
