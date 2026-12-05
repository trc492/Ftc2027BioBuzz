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
 *   <li>Pick up from the garden (4 vertical balls, or 4 horizontal balls after turning, per the garden pickup choice)
 *       and drive back to the tip check position, facing the hive straight on.</li>
 *   <li>Check if the preload tipped the hive. If it did not, shoot the garden balls right there.</li>
 *   <li>Go under the hive to the left side and shoot at the score position (close to the hive or near the flower).</li>
 *   <li>Pick up the left flower, return to the score position and shoot.</li>
 *   <li>Pick up the middle flower, come back to the left side score position and shoot.</li>
 *   <li>Park.</li>
 * </ul>
 */
public class CmdPasteurRightAuto implements TrcRobot.RobotCommand
{
    private static final String moduleName = CmdPasteurRightAuto.class.getSimpleName();
    // Y of the lane under our hive. It is the same Y as the start and score positions so the lane is a straight line.
    private static final double LANE_Y = RobotParams.Game.STARTPOS_BLUE_Y;
    // Tip check position: same spot as the start position but facing the hive (+X) straight on.
    private static final TrcPose2D TIP_CHECK_POS = new TrcPose2D(
        RobotParams.Game.STARTPOS_BLUE_RIGHT_X, LANE_Y, 90.0);
    // Waypoint under the middle of the hive so the (big) robot doesn't clip the hive side. Facing the hive (heading 90)
    // our right side is toward the center line (Y = 0), so we shift right until the robot's right edge touches the
    // center line (Y = half the robot width). Tune this Y if it still clips.
    private static final TrcPose2D HIVE_PASS_POS = new TrcPose2D(0.0, 0.5*RobotParams.Robot.robotWidth, 90.0);
    // Only used when continuing to the left flower: it is clear of the hive (hive edge 19.5 plus half the robot
    // length) so the flower approach doesn't cut the hive corner and it is safe to turn the intake on there.
    private static final TrcPose2D HIVE_EXIT_POS = new TrcPose2D(32.0, LANE_Y, 90.0);
    // Middle flower: via point beside the hive on our side where the robot turns to face the flower (heading 0), then
    // an approach point lined up straight in front of the flower pickup (same distance as the left flower approach).
    private static final TrcPose2D MIDDLE_FLOWER_VIA_POS = new TrcPose2D(30.0, 42.0, 0.0);
    private static final TrcPose2D MIDDLE_FLOWER_APPROACH_POS = new TrcPose2D(
        RobotParams.Game.BLUE_MIDDLE_FLOWER_PICKUP.x, RobotParams.Game.BLUE_MIDDLE_FLOWER_PICKUP.y - 12.35, 0.0);
    // Coming back from the middle flower we turn back to face the score position (heading 90) at the same via point.
    private static final TrcPose2D MIDDLE_RETURN_VIA_POS = new TrcPose2D(30.0, 42.0, 90.0);
    // Time for the intake to pick up the pollen after reaching a flower (in seconds).
    private static final double FLOWER_INTAKE_DELAY = 1.0;
    // Time for the intake to pick up the garden balls after reaching the garden (in seconds). Tune on the field.
    private static final double GARDEN_INTAKE_DELAY = 1.0;
    // Drive power limit while driving in to pick up the garden balls (0.0 to 1.0). Tune on the field.
    private static final double GARDEN_PICKUP_POWER = 0.3;

    private enum State
    {
        START,
        SCORE_PRELOAD,
        PICKUP_GARDEN,
        WAIT_GARDEN_INTAKE,
        RETURN_TO_TIP_CHECK_POS,
        CHECK_IF_PRELOAD_TIPPED,
        SHOOT_MISSED_PRELOAD,
        DRIVE_TO_LEFT_SIDE,
        SCORE_GARDEN_POLLEN,
        PICKUP_LEFT_FLOWER,
        WAIT_LEFT_FLOWER_INTAKE,
        DRIVE_TO_LEFT_SCORE_POS,
        SCORE_LEFT_FLOWER,
        PICKUP_MIDDLE_FLOWER,
        WAIT_MIDDLE_FLOWER_INTAKE,
        CHECK_TIME_PERMITS,
        RETURN_TO_LEFT_SCORE_POS,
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

    /**
     * Constructor: Creates an instance of the object.
     *
     * @param robot specifies the robot object for providing access to various global objects.
     * @param autoChoices specifies the autoChoices object.
     */
    public CmdPasteurRightAuto(Robot robot, AutoChoices autoChoices)
    {
        this.robot = robot;
        this.autoChoices = autoChoices;

        timer = new TrcTimer(moduleName);
        event = new TrcEvent(moduleName);
        sm = new TrcStateMachine<>(moduleName);
    }   //CmdPasteurRightAuto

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
                    // Horizontal garden balls: turn to face them straight on (extra turn vs the vertical pickup).
                    TrcPose2D gardenPickupPose =
                        autoChoices.gardenPickupType == FtcAuto.GardenPickupType.Horizontal?
                            RobotParams.Game.BLUE_GARDEN_HORIZONTAL_PICKUP: RobotParams.Game.BLUE_GARDEN_PICKUP;
                    robot.globalTracer.traceInfo(
                        moduleName, "***** Pickup garden (%s balls) at %s.", autoChoices.gardenPickupType,
                        gardenPickupPose);
                    if (robot.intake != null)
                    {
                        robot.setIntakeOn(true);
                    }
                    // One continuous drive: full speed out to the slow down waypoint (for horizontal balls this is
                    // where we turn and line up with the balls), then slow down for the straight drive in.
                    TrcPose2D slowDownPose =
                        autoChoices.gardenPickupType == FtcAuto.GardenPickupType.Horizontal?
                            RobotParams.Game.BLUE_GARDEN_HORIZONTAL_SETUP:
                            RobotParams.Game.BLUE_GARDEN_VERTICAL_SLOWDOWN;
                    robot.robotBase.purePursuitDrive.setMoveOutputLimit(1.0);
                    robot.robotBase.purePursuitDrive.start(
                        event, 0.0, false,
                        (ctxt, canceled) ->
                        {
                            TrcPurePursuitDrive.WaypointContext wpCtxt =
                                (TrcPurePursuitDrive.WaypointContext) ctxt;
                            // Index 0 is the robot's own pose and index 1 is the slow down waypoint. The callback for
                            // index 1 comes when we start the segment from that waypoint to the pickup.
                            if (wpCtxt.index == 1)
                            {
                                robot.globalTracer.traceInfo(
                                    moduleName, "***** Past garden slow down waypoint, slowing to %.1f for pickup.",
                                    GARDEN_PICKUP_POWER);
                                robot.robotBase.purePursuitDrive.setMoveOutputLimit(GARDEN_PICKUP_POWER);
                            }
                        },
                        robot.adjustPoseByAlliance(Dashboard.DashboardParams.alliance, slowDownPose),
                        robot.adjustPoseByAlliance(Dashboard.DashboardParams.alliance, gardenPickupPose));
                    sm.waitForEvents(State.WAIT_GARDEN_INTAKE, event);
                    break;

                case WAIT_GARDEN_INTAKE:
                    // Give the intake time to pick up the garden balls before leaving the garden.
                    timer.set(GARDEN_INTAKE_DELAY, event);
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
                    robot.globalTracer.traceInfo(
                        moduleName, "***** Returning to tip check pos %s (tipVisionAvailable=%b).", TIP_CHECK_POS,
                        robot.vision != null && robot.vision.aprilTagWebcamVision != null);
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
                    robot.globalTracer.traceInfo(
                        moduleName, "***** Arrived for tip check at %s, elapsedTime=%.2f, shooterIsEmpty=%b.",
                        robot.robotBase.driveBase.getFieldPosition(), elapsedTime, shooterIsEmpty);
                    boolean hiveUp = robot.vision.isTargetHiveUp(moduleName);
                    robot.globalTracer.traceInfo(
                        moduleName,
                        "***** Tip check at %s: hiveUp=%b -> %s", robot.robotBase.driveBase.getFieldPosition(),
                        hiveUp, hiveUp? "preload did NOT tip the hive, shoot the garden balls at it":
                                        "preload tipped the hive, move on to the left side");
                    sm.setState(hiveUp? State.SHOOT_MISSED_PRELOAD: State.DRIVE_TO_LEFT_SIDE);
                    break;

                case SHOOT_MISSED_PRELOAD:
                    // Shoot the garden balls at the hive we failed to tip, still facing it straight on.
                    robot.globalTracer.traceInfo(
                        moduleName, "***** Shooting garden balls at the untipped hive from %s.",
                        robot.robotBase.driveBase.getFieldPosition());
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
                    // Always go under the hive to get to the other side, in one continuous drive.
                    if (!shooterIsEmpty)
                    {
                        // Holding pollen: under the middle of the hive to the score position.
                        TrcPose2D[] path = new TrcPose2D[]{HIVE_PASS_POS, getLeftScorePos()};
                        robot.robotBase.purePursuitDrive.start(
                            event, 0.0, false, null,
                            robot.adjustPathByAlliance(Dashboard.DashboardParams.alliance, false, false, path));
                        sm.waitForEvents(State.SCORE_GARDEN_POLLEN, event);
                    }
                    else
                    {
                        // Shooter is empty: under the middle of the hive, flower approach and flower pickup are one
                        // path. Keep the intake off until we are clear of the hive.
                        TrcPose2D[] path = new TrcPose2D[]
                            {
                                HIVE_PASS_POS, HIVE_EXIT_POS, RobotParams.Game.BLUE_LEFT_FLOWER_APPROACH,
                                RobotParams.Game.BLUE_LEFT_FLOWER_PICKUP
                            };
                        robot.robotBase.purePursuitDrive.start(
                            event, 0.0, false,
                            (ctxt, canceled) ->
                            {
                                TrcPurePursuitDrive.WaypointContext wpCtxt =
                                    (TrcPurePursuitDrive.WaypointContext) ctxt;
                                // Index 0 may be the robot's own pose, so wait for index 2 (past the hive exit).
                                if (wpCtxt.index >= 2 && robot.intake != null)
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
                        robot.intakeSubsystem.extendFlowerIntake();
                    }
                    robot.robotBase.purePursuitDrive.start(
                        event, 0.0, false, null,
                        robot.adjustPoseByAlliance(Dashboard.DashboardParams.alliance, MIDDLE_FLOWER_VIA_POS),
                        robot.adjustPoseByAlliance(Dashboard.DashboardParams.alliance, MIDDLE_FLOWER_APPROACH_POS),
                        robot.adjustPoseByAlliance(
                            Dashboard.DashboardParams.alliance, RobotParams.Game.BLUE_MIDDLE_FLOWER_PICKUP));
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
                        RobotParams.Game.AUTO_PERIOD - elapsedTime > RobotParams.Game.MIN_TIME_TO_PARK?
                            State.RETURN_TO_LEFT_SCORE_POS: State.GO_TO_PARK);
                    break;

                case RETURN_TO_LEFT_SCORE_POS:
                    // Back out via the via point (staying on our side of the field, turning back to face +X there) and
                    // shoot the middle flower pollen from the left side score position.
                    robot.robotBase.purePursuitDrive.start(
                        event, 0.0, false, null,
                        robot.adjustPoseByAlliance(Dashboard.DashboardParams.alliance, MIDDLE_RETURN_VIA_POS),
                        robot.adjustPoseByAlliance(Dashboard.DashboardParams.alliance, getLeftScorePos()));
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
                    // We are on the left side already, park directly.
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

}   //class CmdPasteurRightAuto
