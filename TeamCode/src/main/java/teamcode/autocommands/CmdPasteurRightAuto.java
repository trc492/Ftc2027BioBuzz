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
 *   <li>(Disabled) Pick up the middle flower, come back to the left side score position and shoot.</li>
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
    // Testing: set to false to cross to the left side without the hive pass waypoint (a straight drive), to see if the
    // robot stops at that waypoint. The robot may clip the hive without it.
    private static final boolean USE_HIVE_PASS_WAYPOINT = false;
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
    // Far score position: next to the wall. The start x is where the robot touches the wall, so back off this far (in
    // inches) from it. A negative margin aims past the wall. The robot has been ending about 1.5 inches short of the
    // target, so aiming a bit past the wall gets it right up against it without waiting on stall detection. Tune on
    // the field.
    private static final double FAR_SCORE_WALL_MARGIN = -1.0;
    private static final TrcPose2D FAR_SCORE_POS = new TrcPose2D(
        RobotParams.Game.STARTPOS_BLUE_LEFT_X - FAR_SCORE_WALL_MARGIN, RobotParams.Game.BLUE_LEFT_FAR_SCORE_POS.y,
        RobotParams.Game.BLUE_LEFT_FAR_SCORE_POS.angle);
    // Time for the intake to pick up the pollen after reaching a flower (in seconds). Tune on the field.
    private static final double FLOWER_INTAKE_DELAY = 0.5;
    // Turn the intake on while waiting to shoot? Keep this off: the shooter feeds the first ball with the intake off,
    // and a long intake run before the first feed packs the first two balls against the gate so they leave together.
    private static final boolean PRE_SHOOT_INTAKE = false;
    // Left flower approach waypoint: this far (in inches) straight back from the pickup pose. The flower intake is
    // deployed on the way to it, then we drive in to the flower. Tune on the field.
    private static final double LEFT_FLOWER_APPROACH_DISTANCE = 17.0;
    private static final TrcPose2D LEFT_FLOWER_APPROACH_POS = new TrcPose2D(
        RobotParams.Game.BLUE_LEFT_FLOWER_PICKUP.x - LEFT_FLOWER_APPROACH_DISTANCE,
        RobotParams.Game.BLUE_LEFT_FLOWER_PICKUP.y, RobotParams.Game.BLUE_LEFT_FLOWER_PICKUP.angle);
    // Flower pickup goes this far (in inches) forward of the shared pickup pose to get further into the flower. The
    // wall limits the robot center to about 2.7 inches if the robot is 18 inches long. Tune on the field.
    private static final double FLOWER_PICKUP_EXTRA_DISTANCE = 5.0;
    private static final TrcPose2D LEFT_FLOWER_PICKUP_POS = new TrcPose2D(
        RobotParams.Game.BLUE_LEFT_FLOWER_PICKUP.x + FLOWER_PICKUP_EXTRA_DISTANCE,
        RobotParams.Game.BLUE_LEFT_FLOWER_PICKUP.y, RobotParams.Game.BLUE_LEFT_FLOWER_PICKUP.angle);
    // After picking up the flower, back off this far (in inches) straight back from the pickup pose, and this far (in
    // inches) to the robot's right (facing the flower) so the flower intake that doesn't fully retract slides clear of
    // the flower. The poses are mirrored for Red, so the robot's right stays its right on both alliances. Tune on the
    // field.
    private static final double LEFT_FLOWER_BACKOFF_DISTANCE = 14.0;
    private static final double LEFT_FLOWER_BACKOFF_SIDE_DISTANCE = 6.0;
    private static final TrcPose2D LEFT_FLOWER_BACKOFF_POS = new TrcPose2D(
        LEFT_FLOWER_PICKUP_POS.x -
        LEFT_FLOWER_BACKOFF_DISTANCE*Math.sin(Math.toRadians(LEFT_FLOWER_PICKUP_POS.angle)) +
        LEFT_FLOWER_BACKOFF_SIDE_DISTANCE*Math.cos(Math.toRadians(LEFT_FLOWER_PICKUP_POS.angle)),
        LEFT_FLOWER_PICKUP_POS.y -
        LEFT_FLOWER_BACKOFF_DISTANCE*Math.cos(Math.toRadians(LEFT_FLOWER_PICKUP_POS.angle)) -
        LEFT_FLOWER_BACKOFF_SIDE_DISTANCE*Math.sin(Math.toRadians(LEFT_FLOWER_PICKUP_POS.angle)),
        LEFT_FLOWER_PICKUP_POS.angle);
    // Deploy the flower intake once the robot is within this distance (in inches) of the flower approach waypoint. If
    // that never happens (the drive stalls or times out short), it is deployed when the drive in starts. Tune on the
    // field.
    private static final double LEFT_FLOWER_DEPLOY_DISTANCE = 4.0;
    // Drive power limit while backing off the flower. Separate from the drive-in power.
    private static final double LEFT_FLOWER_BACKOFF_POWER = 0.8;
    // Retract the flower intake once the robot is within this distance (in inches) of the back-off pose, so the retract
    // happens as the robot settles at the end of the back-off. If that never happens (the drive stalls short), the
    // retract happens when the drive to the score position starts. Tune on the field.
    private static final double LEFT_FLOWER_RETRACT_DISTANCE = 2.0;
    private static final TrcPose2D MIDDLE_FLOWER_PICKUP_POS = new TrcPose2D(
        RobotParams.Game.BLUE_MIDDLE_FLOWER_PICKUP.x,
        RobotParams.Game.BLUE_MIDDLE_FLOWER_PICKUP.y + FLOWER_PICKUP_EXTRA_DISTANCE,
        RobotParams.Game.BLUE_MIDDLE_FLOWER_PICKUP.angle);
    // Intake jitter after reaching a pickup pose: back off a bit and drive in again so the intake gets another pass at
    // the balls. All tunable on the field. Enabled by RobotParams.Preferences.useRightIntakeJitter, or set
    // JITTER_COUNT to 0.
    private static final int JITTER_COUNT = 1;                  // number of extra attempts after the first (if enabled)
    private static final double JITTER_BACKOFF_DISTANCE = 6.5;  // inches to back off from the pickup pose
    private static final double GARDEN_JITTER_POWER = 0.3;      // drive power limit while jittering at the garden
    private static final double FLOWER_JITTER_POWER = 0.8;      // drive power limit while jittering at a flower
    // Drive power limit for the final drive in to a flower pickup (0.0 to 1.0, 1.0 = no slowdown). Tune on the field.
    private static final double FLOWER_PICKUP_POWER = 1.0;
    // Time for the intake to pick up the garden balls after reaching the garden (in seconds). Tune on the field.
    private static final double GARDEN_INTAKE_DELAY = 0.5;
    // The garden pickup target goes this far (in inches) past the shared garden pickup pose, further into the garden
    // along the pickup heading. The shared pose already has the robot touching the wall, so anything extra is pushing
    // into the wall and the drive ends by stall detection. Tune on the field.
    private static final double GARDEN_PICKUP_EXTRA_DISTANCE = 1.5;
    // Drive power limit while driving in to pick up the garden balls (0.0 to 1.0). Tune on the field.
    private static final double GARDEN_PICKUP_POWER = 0.8;
    // Horizontal garden balls: just drive straight into them at this power (and jitter at the same power).
    private static final double GARDEN_HORIZONTAL_PICKUP_POWER = 1.0;
    private static final double GARDEN_HORIZONTAL_JITTER_POWER = 1.0;

    // Time limits (in seconds) for the drive legs. If a leg times out, the drive is canceled and we carry on with the
    // next step. Based on the leg times of a practice run, with margin. Tune on the field.
    private static final double GARDEN_LEG_TIMEOUT = 6.0;
    private static final double TIP_CHECK_LEG_TIMEOUT = 5.0;
    private static final double CROSS_LEG_TIMEOUT = 6.5;
    private static final double FLOWER_APPROACH_TIMEOUT = 3.0;
    private static final double FLOWER_DRIVE_IN_TIMEOUT = 2.0;
    private static final double FLOWER_LEG_TIMEOUT = 3.0;
    private static final double PARK_TIMEOUT = 4.5;
    // Turret pan angle (in degrees, 0 is robot forward) to lock the turret at for the tip check. The robot faces the
    // hive straight on there, so Vision gets a steady view of the hive without target tracking moving the turret.
    private static final double TIP_CHECK_PAN_ANGLE = 0.0;
    // Max time (in seconds) to wait for pan/tilt to be on-target before shooting the preload. The turret has the
    // furthest to go for this shot. Tune on the field.
    private static final double PRELOAD_AIM_TIMEOUT = 1.15;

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
        DRIVE_IN_TO_LEFT_FLOWER,
        WAIT_LEFT_FLOWER_INTAKE,
        BACK_OFF_FROM_LEFT_FLOWER,
        DRIVE_TO_LEFT_SCORE_POS,
        SCORE_LEFT_FLOWER,
        PICKUP_MIDDLE_FLOWER,
        WAIT_MIDDLE_FLOWER_INTAKE,
        CHECK_TIME_PERMITS,
        RETURN_TO_LEFT_SCORE_POS,
        SCORE_MIDDLE_FLOWER,
        JITTER_BACK,
        JITTER_IN,
        GO_TO_PARK,
        DONE
    }   //enum State

    private final Robot robot;
    private final AutoChoices autoChoices;
    private final TrcTimer timer;
    private final TrcEvent event;
    private final TrcStateMachine<State> sm;
    private int jitterRemaining = 0;
    private TrcPose2D jitterPickupPose = null;
    private State jitterNextState = null;
    private double jitterPower = 1.0;
    private boolean shooterIsEmpty = false;
    private String driveStep = null;
    private TrcPose2D backOffTargetPose = null;
    private boolean retractPending = false;
    private TrcPose2D flowerApproachTargetPose = null;
    private boolean deployPending = false;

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
        retractPending = false;
        deployPending = false;
        driveStep = null;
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
        // While backing off the flower, retract the flower intake as we settle on the back-off pose.
        if (retractPending && robot.robotBase.driveBase.getFieldPosition().distanceTo(backOffTargetPose) <=
            LEFT_FLOWER_RETRACT_DISTANCE)
        {
            robot.globalTracer.traceInfo(
                moduleName, "***** Within %.1f in of the back-off pose at %s, retracting flower intake.",
                LEFT_FLOWER_RETRACT_DISTANCE, robot.robotBase.driveBase.getFieldPosition());
            retractFlowerIntake();
        }

        // While heading to the flower approach waypoint, deploy the flower intake once we are close to it.
        if (deployPending && robot.robotBase.driveBase.getFieldPosition().distanceTo(flowerApproachTargetPose) <=
            LEFT_FLOWER_DEPLOY_DISTANCE)
        {
            robot.globalTracer.traceInfo(
                moduleName, "***** Within %.1f in of the flower approach waypoint at %s, deploying flower intake.",
                LEFT_FLOWER_DEPLOY_DISTANCE, robot.robotBase.driveBase.getFieldPosition());
            deployFlowerIntake();
        }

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
                    if (PRE_SHOOT_INTAKE && robot.intake != null)
                    {
                        // Intake only, auto shoot runs the transfer once the shooter is ready.
                        robot.intake.setPower(Intake.Params.INTAKE_POWER);
                    }
                    if (robot.autoShootTask != null)
                    {
                        robot.autoShootTask.autoShoot(
                            null, event, RobotParams.Game.AUTO_BALLS_TO_SHOOT, RobotParams.Game.AUTO_SHOOT_TIMEOUT,
                            false, 0.0, PRELOAD_AIM_TIMEOUT);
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
                    TrcPose2D gardenBasePose =
                        autoChoices.gardenPickupType == FtcAuto.GardenPickupType.Horizontal?
                            RobotParams.Game.BLUE_GARDEN_HORIZONTAL_PICKUP: RobotParams.Game.BLUE_GARDEN_PICKUP;
                    double gardenHeadingRad = Math.toRadians(gardenBasePose.angle);
                    TrcPose2D gardenPickupPose = new TrcPose2D(
                        gardenBasePose.x + GARDEN_PICKUP_EXTRA_DISTANCE*Math.sin(gardenHeadingRad),
                        gardenBasePose.y + GARDEN_PICKUP_EXTRA_DISTANCE*Math.cos(gardenHeadingRad),
                        gardenBasePose.angle);
                    robot.globalTracer.traceInfo(
                        moduleName, "***** Pickup garden (%s balls) at %s.", autoChoices.gardenPickupType,
                        gardenPickupPose);
                    if (robot.intake != null)
                    {
                        robot.setIntakeOn(true);
                    }
                    boolean horizontalGarden = autoChoices.gardenPickupType == FtcAuto.GardenPickupType.Horizontal;
                    double gardenDrivePower = horizontalGarden? GARDEN_HORIZONTAL_PICKUP_POWER: GARDEN_PICKUP_POWER;
                    double gardenJitterPower = horizontalGarden? GARDEN_HORIZONTAL_JITTER_POWER: GARDEN_JITTER_POWER;
                    // One continuous drive: full speed out to the waypoint (for horizontal balls this is the setup
                    // waypoint where we turn and line up with the balls), then the drive in power for the pickup.
                    TrcPose2D gardenWaypoint =
                        horizontalGarden?
                            RobotParams.Game.BLUE_GARDEN_HORIZONTAL_SETUP:
                            RobotParams.Game.BLUE_GARDEN_VERTICAL_SLOWDOWN;
                    robot.robotBase.purePursuitDrive.setMoveOutputLimit(1.0);
                    robot.robotBase.purePursuitDrive.start(
                        event, 0.0, false,
                        (ctxt, canceled) ->
                        {
                            TrcPurePursuitDrive.WaypointContext wpCtxt =
                                (TrcPurePursuitDrive.WaypointContext) ctxt;
                            // Index 0 is the robot's own pose and index 1 is the garden waypoint. The callback for
                            // index 1 comes when we start the segment from that waypoint to the pickup.
                            if (wpCtxt.index == 1)
                            {
                                robot.globalTracer.traceInfo(
                                    moduleName, "***** Past garden waypoint, power set to %.1f for pickup.",
                                    gardenDrivePower);
                                robot.robotBase.purePursuitDrive.setMoveOutputLimit(gardenDrivePower);
                            }
                        },
                        robot.adjustPoseByAlliance(Dashboard.DashboardParams.alliance, gardenWaypoint),
                        robot.adjustPoseByAlliance(Dashboard.DashboardParams.alliance, gardenPickupPose));
                    setupJitter(gardenPickupPose, State.WAIT_GARDEN_INTAKE, gardenJitterPower);
                    driveStep = "drive to garden";
                    sm.waitForEvents(State.JITTER_BACK, GARDEN_LEG_TIMEOUT, event);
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
                    // Lock the turret straight ahead (no pan tracking) so Vision sees the hive steadily at the tip
                    // check.
                    if (robot.shooterSubsystem != null && robot.vision != null &&
                        robot.vision.aprilTagWebcamVision != null)
                    {
                        robot.globalTracer.traceInfo(
                            moduleName, "***** Locking turret at %.1f deg for the tip check.", TIP_CHECK_PAN_ANGLE);
                        // Keep tracking the hood, only lock the pan.
                        robot.shooterSubsystem.enableTargetTracking(
                            RobotParams.Preferences.defaultTrackFlywheelOn, true, false);
                        robot.shooter.setPanAngle(TIP_CHECK_PAN_ANGLE);
                    }
                    // Straight back along the wall side to the tip check position, ending up facing the hive.
                    robot.globalTracer.traceInfo(
                        moduleName, "***** Returning to tip check pos %s (tipVisionAvailable=%b).", TIP_CHECK_POS,
                        robot.vision != null && robot.vision.aprilTagWebcamVision != null);
                    robot.robotBase.purePursuitDrive.start(
                        event, 0.0, false, null,
                        robot.adjustPoseByAlliance(Dashboard.DashboardParams.alliance, TIP_CHECK_POS));
                    driveStep = "return to tip check position";
                    sm.waitForEvents(
                        robot.vision != null && robot.vision.aprilTagWebcamVision != null?
                            State.CHECK_IF_PRELOAD_TIPPED: State.DRIVE_TO_LEFT_SIDE,
                        TIP_CHECK_LEG_TIMEOUT, event);
                    break;

                case CHECK_IF_PRELOAD_TIPPED:
                    checkDriveTimedOut();
                    // Hive up means it is ready to be shot at, so our preload did not score.
                    // Decide right away, no waiting for a hive reading.
                    robot.globalTracer.traceInfo(
                        moduleName, "***** Arrived for tip check at %s, elapsedTime=%.2f, shooterIsEmpty=%b.",
                        robot.robotBase.driveBase.getFieldPosition(), elapsedTime, shooterIsEmpty);
                    boolean hiveReadingKnown = robot.vision.isTargetHiveStateKnown();
                    boolean hiveUp = robot.vision.isTargetHiveUp(moduleName);
                    robot.globalTracer.traceInfo(
                        moduleName,
                        "***** Tip check at %s: hiveReadingKnown=%b, hiveUp=%b -> %s",
                        robot.robotBase.driveBase.getFieldPosition(), hiveReadingKnown, hiveUp,
                        hiveUp? "hive NOT tipped, shoot the garden balls at it":
                                hiveReadingKnown? "preload tipped the hive, move on to the left side":
                                                  "no hive reading, move on to the left side");
                    // Done with the tip check: go back to tracking the target with pan.
                    if (robot.shooterSubsystem != null)
                    {
                        robot.shooterSubsystem.enableTargetTracking(
                            RobotParams.Preferences.defaultTrackFlywheelOn, true, true);
                    }
                    sm.setState(hiveUp? State.SHOOT_MISSED_PRELOAD: State.DRIVE_TO_LEFT_SIDE);
                    break;

                case SHOOT_MISSED_PRELOAD:
                    // Shoot the garden balls at the hive we failed to tip, still facing it straight on.
                    robot.globalTracer.traceInfo(
                        moduleName, "***** Shooting garden balls at the untipped hive from %s.",
                        robot.robotBase.driveBase.getFieldPosition());
                    if (PRE_SHOOT_INTAKE && robot.intake != null)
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
                    checkDriveTimedOut();
                    robot.robotBase.purePursuitDrive.setMoveOutputLimit(1.0);
                    // Always go under the hive to get to the other side, in one continuous drive.
                    if (!shooterIsEmpty)
                    {
                        // Holding pollen: under the middle of the hive to the score position.
                        TrcPose2D[] path =
                            USE_HIVE_PASS_WAYPOINT?
                                new TrcPose2D[] {HIVE_PASS_POS, getLeftScorePos()}:
                                new TrcPose2D[] {getLeftScorePos()};
                        robot.robotBase.purePursuitDrive.start(
                            event, 0.0, false,
                            (ctxt, canceled) ->
                            {
                                TrcPurePursuitDrive.WaypointContext wpCtxt =
                                    (TrcPurePursuitDrive.WaypointContext) ctxt;
                                // Trace when we pass each waypoint (index 0 is the robot's own pose, 1 is the hive pass
                                // waypoint) so a pause at the hive pass shows up in the log.
                                robot.globalTracer.traceInfo(
                                    moduleName, "***** Cross leg: passing waypoint index=%d at %s, time=%.2f.",
                                    wpCtxt.index, robot.robotBase.driveBase.getFieldPosition(),
                                    TrcTimer.getModeElapsedTime());
                            },
                            robot.adjustPathByAlliance(Dashboard.DashboardParams.alliance, false, false, path));
                        driveStep = "cross to the left side";
                        sm.waitForEvents(State.SCORE_GARDEN_POLLEN, CROSS_LEG_TIMEOUT, event);
                    }
                    else
                    {
                        // Shooter is empty: under the middle of the hive, flower approach and flower pickup are one
                        // path. Keep the intake off until we are clear of the hive.
                        TrcPose2D[] path =
                            USE_HIVE_PASS_WAYPOINT?
                                new TrcPose2D[] {HIVE_PASS_POS, HIVE_EXIT_POS, LEFT_FLOWER_APPROACH_POS}:
                                new TrcPose2D[] {HIVE_EXIT_POS, LEFT_FLOWER_APPROACH_POS};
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
                                }
                            },
                            robot.adjustPathByAlliance(Dashboard.DashboardParams.alliance, false, false, path));
                        // The flower intake is deployed once we are close to the approach waypoint (see cmdPeriodic).
                        flowerApproachTargetPose =
                            robot.adjustPoseByAlliance(Dashboard.DashboardParams.alliance, LEFT_FLOWER_APPROACH_POS);
                        deployPending = true;
                        driveStep = "cross to the flower approach";
                        sm.waitForEvents(State.DRIVE_IN_TO_LEFT_FLOWER, CROSS_LEG_TIMEOUT, event);
                    }
                    break;

                case SCORE_GARDEN_POLLEN:
                    checkDriveTimedOut();
                    if (PRE_SHOOT_INTAKE && robot.intake != null)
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
                    // Drive to the flower approach waypoint first. The flower intake is deployed once we are close to
                    // it (see cmdPeriodic).
                    if (robot.intake != null)
                    {
                        robot.setIntakeOn(true);
                    }
                    flowerApproachTargetPose =
                        robot.adjustPoseByAlliance(Dashboard.DashboardParams.alliance, LEFT_FLOWER_APPROACH_POS);
                    deployPending = true;
                    robot.robotBase.purePursuitDrive.setMoveOutputLimit(1.0);
                    robot.robotBase.purePursuitDrive.start(
                        event, 0.0, false, null,
                        robot.adjustPoseByAlliance(Dashboard.DashboardParams.alliance, LEFT_FLOWER_APPROACH_POS));
                    driveStep = "drive to flower approach";
                    sm.waitForEvents(State.DRIVE_IN_TO_LEFT_FLOWER, FLOWER_APPROACH_TIMEOUT, event);
                    break;

                case DRIVE_IN_TO_LEFT_FLOWER:
                    checkDriveTimedOut();
                    if (deployPending)
                    {
                        // Fallback: we never got close enough to the approach waypoint to deploy, so deploy now.
                        robot.globalTracer.traceWarn(moduleName, "***** Deploy fallback: deploying flower intake.");
                        deployFlowerIntake();
                    }
                    // At the approach waypoint (the flower intake is out): drive in to the flower.
                    robot.globalTracer.traceInfo(
                        moduleName, "***** At flower approach waypoint %s, driving in at %.2f.",
                        robot.robotBase.driveBase.getFieldPosition(), FLOWER_PICKUP_POWER);
                    robot.robotBase.purePursuitDrive.setMoveOutputLimit(FLOWER_PICKUP_POWER);
                    robot.robotBase.purePursuitDrive.start(
                        event, 0.0, false, null,
                        robot.adjustPoseByAlliance(
                            Dashboard.DashboardParams.alliance, LEFT_FLOWER_PICKUP_POS));
                    setupJitter(
                        LEFT_FLOWER_PICKUP_POS, State.WAIT_LEFT_FLOWER_INTAKE, FLOWER_JITTER_POWER);
                    driveStep = "drive in to flower";
                    sm.waitForEvents(State.JITTER_BACK, FLOWER_DRIVE_IN_TIMEOUT, event);
                    break;

                case WAIT_LEFT_FLOWER_INTAKE:
                    // Give the intake time to pick up the pollen before leaving the flower.
                    timer.set(FLOWER_INTAKE_DELAY, event);
                    sm.waitForEvents(State.BACK_OFF_FROM_LEFT_FLOWER, event);
                    break;

                case BACK_OFF_FROM_LEFT_FLOWER:
                    // Back off the flower first (straight back and a bit to the right) so we don't drag the flower
                    // intake across the flower. It is retracted as we settle on the back-off pose (see cmdPeriodic).
                    backOffTargetPose =
                        robot.adjustPoseByAlliance(Dashboard.DashboardParams.alliance, LEFT_FLOWER_BACKOFF_POS);
                    robot.globalTracer.traceInfo(moduleName, "***** Backing off the flower to %s.", backOffTargetPose);
                    retractPending = true;
                    robot.robotBase.purePursuitDrive.setMoveOutputLimit(LEFT_FLOWER_BACKOFF_POWER);
                    robot.robotBase.purePursuitDrive.start(event, 0.0, false, null, backOffTargetPose);
                    driveStep = "back off flower";
                    sm.waitForEvents(State.DRIVE_TO_LEFT_SCORE_POS, FLOWER_LEG_TIMEOUT, event);
                    break;

                case DRIVE_TO_LEFT_SCORE_POS:
                    checkDriveTimedOut();
                    shooterIsEmpty = false;
                    robot.robotBase.purePursuitDrive.setMoveOutputLimit(1.0);
                    if (robot.intake != null)
                    {
                        robot.setIntakeOn(false);
                    }
                    if (retractPending)
                    {
                        // Fallback: the back-off never got close enough to the pose to retract, so retract now.
                        robot.globalTracer.traceWarn(moduleName, "***** Retract fallback: retracting flower intake.");
                        retractFlowerIntake();
                    }
                    robot.robotBase.purePursuitDrive.start(
                        event, 0.0, false, null,
                        robot.adjustPoseByAlliance(Dashboard.DashboardParams.alliance, getLeftScorePos()));
                    driveStep = "drive to score position";
                    sm.waitForEvents(State.SCORE_LEFT_FLOWER, FLOWER_LEG_TIMEOUT, event);
                    break;

                case SCORE_LEFT_FLOWER:
                    checkDriveTimedOut();
                    if (PRE_SHOOT_INTAKE && robot.intake != null)
                    {
                        robot.intake.setPower(Intake.Params.INTAKE_POWER);
                    }
                    if (robot.autoShootTask != null)
                    {
                        robot.autoShootTask.autoShoot(
                            null, event, RobotParams.Game.AUTO_BALLS_TO_SHOOT, RobotParams.Game.AUTO_SHOOT_TIMEOUT,
                            false);
                        shooterIsEmpty = true;
                        // Middle flower is disabled (commented out below), park after the left flower. To re-enable,
                        // go to State.PICKUP_MIDDLE_FLOWER here and uncomment the middle flower cases.
                        sm.waitForEvents(State.GO_TO_PARK, event);
                    }
                    else
                    {
                        sm.setState(State.GO_TO_PARK);
                    }
                    break;

                // case PICKUP_MIDDLE_FLOWER:
                //     if (robot.intake != null)
                //     {
                //         robot.setIntakeOn(true);
                //         robot.intakeSubsystem.extendFlowerIntake();
                //     }
                //     robot.robotBase.purePursuitDrive.setMoveOutputLimit(1.0);
                //     robot.robotBase.purePursuitDrive.start(
                //         event, 0.0, false,
                //         (ctxt, canceled) ->
                //         {
                //             TrcPurePursuitDrive.WaypointContext wpCtxt =
                //                 (TrcPurePursuitDrive.WaypointContext) ctxt;
                //             // Index 0 is the robot's own pose. The callback for the approach waypoint comes when we
                //             // start the final segment from the approach waypoint to the flower pickup.
                //             if (wpCtxt.index == 2)
                //             {
                //                 robot.globalTracer.traceInfo(
                //                     moduleName, "***** Past flower approach waypoint, slowing to %.2f.",
                //                     FLOWER_PICKUP_POWER);
                //                 robot.robotBase.purePursuitDrive.setMoveOutputLimit(FLOWER_PICKUP_POWER);
                //             }
                //         },
                //         robot.adjustPoseByAlliance(Dashboard.DashboardParams.alliance, MIDDLE_FLOWER_VIA_POS),
                //         robot.adjustPoseByAlliance(Dashboard.DashboardParams.alliance, MIDDLE_FLOWER_APPROACH_POS),
                //         robot.adjustPoseByAlliance(
                //             Dashboard.DashboardParams.alliance, MIDDLE_FLOWER_PICKUP_POS));
                //     setupJitter(
                //         MIDDLE_FLOWER_PICKUP_POS,
                //         State.WAIT_MIDDLE_FLOWER_INTAKE, FLOWER_JITTER_POWER);
                //     sm.waitForEvents(State.JITTER_BACK, event);
                //     break;

                // case WAIT_MIDDLE_FLOWER_INTAKE:
                //     // Give the intake time to pick up the pollen before leaving the flower.
                //     timer.set(FLOWER_INTAKE_DELAY, event);
                //     sm.waitForEvents(State.CHECK_TIME_PERMITS, event);
                //     break;

                // case CHECK_TIME_PERMITS:
                //     shooterIsEmpty = false;
                //     robot.robotBase.purePursuitDrive.setMoveOutputLimit(1.0);
                //     if (robot.intake != null)
                //     {
                //         robot.setIntakeOn(false);
                //         robot.intakeSubsystem.retractFlowerIntake();
                //     }
                //     sm.setState(
                //         RobotParams.Game.AUTO_PERIOD - elapsedTime > RobotParams.Game.MIN_TIME_TO_PARK?
                //             State.RETURN_TO_LEFT_SCORE_POS: State.GO_TO_PARK);
                //     break;

                // case RETURN_TO_LEFT_SCORE_POS:
                //     // Back out via the via point (staying on our side of the field, turning back to face +X
                //     // there) and
                //     // shoot the middle flower pollen from the left side score position.
                //     robot.robotBase.purePursuitDrive.start(
                //         event, 0.0, false, null,
                //         robot.adjustPoseByAlliance(Dashboard.DashboardParams.alliance, MIDDLE_RETURN_VIA_POS),
                //         robot.adjustPoseByAlliance(Dashboard.DashboardParams.alliance, getLeftScorePos()));
                //     sm.waitForEvents(State.SCORE_MIDDLE_FLOWER, event);
                //     break;

                // case SCORE_MIDDLE_FLOWER:
                //     if (PRE_SHOOT_INTAKE && robot.intake != null)
                //     {
                //         robot.intake.setPower(Intake.Params.INTAKE_POWER);
                //     }
                //     if (robot.autoShootTask != null)
                //     {
                //         robot.autoShootTask.autoShoot(
                //             null, event, RobotParams.Game.AUTO_BALLS_TO_SHOOT, RobotParams.Game.AUTO_SHOOT_TIMEOUT,
                //             false);
                //         shooterIsEmpty = true;
                //         sm.waitForEvents(State.GO_TO_PARK, event);
                //     }
                //     else
                //     {
                //         sm.setState(State.GO_TO_PARK);
                //     }
                //     break;

                case JITTER_BACK:
                    checkDriveTimedOut();
                    if (jitterRemaining <= 0)
                    {
                        sm.setState(jitterNextState);
                    }
                    else
                    {
                        // Back off straight away from the balls (intake stays on), then drive back in.
                        jitterRemaining--;
                        TrcPose2D backPose = getJitterBackPose();
                        robot.globalTracer.traceInfo(
                            moduleName, "***** Jitter back to %s (%d more after this).", backPose, jitterRemaining);
                        robot.robotBase.purePursuitDrive.setMoveOutputLimit(jitterPower);
                        robot.robotBase.purePursuitDrive.start(
                            event, 0.0, false, null,
                            robot.adjustPoseByAlliance(Dashboard.DashboardParams.alliance, backPose));
                        driveStep = "jitter back off";
                        sm.waitForEvents(State.JITTER_IN, FLOWER_LEG_TIMEOUT, event);
                    }
                    break;

                case JITTER_IN:
                    checkDriveTimedOut();
                    robot.globalTracer.traceInfo(
                        moduleName, "***** Jitter in to %s at power %.2f.", jitterPickupPose, jitterPower);
                    robot.robotBase.purePursuitDrive.setMoveOutputLimit(jitterPower);
                    robot.robotBase.purePursuitDrive.start(
                        event, 0.0, false, null,
                        robot.adjustPoseByAlliance(Dashboard.DashboardParams.alliance, jitterPickupPose));
                    driveStep = "jitter drive in";
                    sm.waitForEvents(State.JITTER_BACK, FLOWER_LEG_TIMEOUT, event);
                    break;

                case GO_TO_PARK:
                    // We are on the left side already, park directly.
                    TrcPose2D parkPose =
                        autoChoices.parkPos == FtcAuto.ParkPos.Left?
                            RobotParams.Game.BLUE_LEFT_PARK_POS: RobotParams.Game.BLUE_RIGHT_PARK_POS;
                    robot.robotBase.purePursuitDrive.start(
                        event, 0.0, false, null,
                        robot.adjustPoseByAlliance(Dashboard.DashboardParams.alliance, parkPose));
                    driveStep = "park";
                    sm.waitForEvents(State.DONE, PARK_TIMEOUT, event);
                    break;

                case DONE:
                default:
                    checkDriveTimedOut();
                    // We are parked: stop tracking the target (and the flywheel with it).
                    if (robot.shooterSubsystem != null && robot.shooterSubsystem.isTargetTrackingEnabled())
                    {
                        robot.globalTracer.traceInfo(moduleName, "***** Parked, disabling target tracking.");
                        robot.shooterSubsystem.disableTargetTracking();
                    }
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
     * This method checks if the last drive leg timed out (its event was never signaled). If so, it logs the timeout
     * and cancels the drive so it doesn't keep running while we carry on with the next state.
     */
    private void checkDriveTimedOut()
    {
        if (driveStep != null)
        {
            if (!event.isSignaled())
            {
                robot.globalTracer.traceWarn(
                    moduleName, "***** TIMED OUT on %s at %s, canceling drive and carrying on.", driveStep,
                    robot.robotBase.driveBase.getFieldPosition());
                robot.robotBase.purePursuitDrive.cancel();
            }
            driveStep = null;
        }
    }   //checkDriveTimedOut

    /**
     * This method deploys the flower intake (if there is one) and clears the pending deploy flag so it only happens
     * once per approach.
     */
    private void deployFlowerIntake()
    {
        deployPending = false;
        if (robot.intake != null)
        {
            robot.intakeSubsystem.extendFlowerIntake();
        }
    }   //deployFlowerIntake

    /**
     * This method retracts the flower intake (if there is one) and clears the pending retract flag so it only happens
     * once per back-off.
     */
    private void retractFlowerIntake()
    {
        retractPending = false;
        if (robot.intake != null)
        {
            robot.intakeSubsystem.retractFlowerIntake();
        }
    }   //retractFlowerIntake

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
            RobotParams.Game.BLUE_LEFT_CLOSE_SCORE_POS: FAR_SCORE_POS;
    }   //getLeftScorePos


    /**
     * This method sets up the intake jitter for a pickup. The caller then waits for its drive to the pickup pose to
     * finish with JITTER_BACK as the next state. After the jitter attempts, the state machine goes to nextState.
     *
     * @param pickupPose specifies the Blue alliance pickup pose the robot is driving to.
     * @param nextState specifies the state to go to after the jitter is done.
     * @param power specifies the drive power limit for backing off and driving back in.
     */
    private void setupJitter(TrcPose2D pickupPose, State nextState, double power)
    {
        jitterPower = power;
        jitterRemaining = RobotParams.Preferences.useRightIntakeJitter? JITTER_COUNT: 0;
        jitterPickupPose = pickupPose;
        jitterNextState = nextState;
    }   //setupJitter

    /**
     * This method returns the Blue alliance pose JITTER_BACKOFF_DISTANCE inches straight behind the pickup pose
     * (opposite to its heading, where heading 0 is +Y and 90 is +X).
     *
     * @return jitter back off pose.
     */
    private TrcPose2D getJitterBackPose()
    {
        double headingRad = Math.toRadians(jitterPickupPose.angle);

        return new TrcPose2D(
            jitterPickupPose.x - JITTER_BACKOFF_DISTANCE*Math.sin(headingRad),
            jitterPickupPose.y - JITTER_BACKOFF_DISTANCE*Math.cos(headingRad), jitterPickupPose.angle);
    }   //getJitterBackPose

}   //class CmdPasteurRightAuto
