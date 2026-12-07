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
    // Time to let the hive settle after it tips up before we shoot (in seconds). Tune on the field.
    private static final double HIVE_SETTLE_TIME = 0.5;
    // Max time (in seconds) to wait for pan/tilt to be on-target before shooting the preload. The turret has the
    // furthest to go for this shot. Tune on the field.
    private static final double PRELOAD_AIM_TIMEOUT = 1.15;
    // Time for the intake to pick up the pollen after reaching the flower (in seconds).
    private static final double FLOWER_INTAKE_DELAY = 1.0;
    // Turn the intake on while waiting to shoot? Keep this off: the shooter feeds the first ball with the intake off,
    // and a long intake run before the first feed packs the first two balls against the gate so they leave together.
    private static final boolean PRE_SHOOT_INTAKE = false;
    // Left flower approach waypoint: this far (in inches) straight back from the pickup pose. The flower intake is
    // deployed when we reach it, then we drive in slowly. Tune on the field.
    private static final double LEFT_FLOWER_APPROACH_DISTANCE = 17.0;
    private static final TrcPose2D LEFT_FLOWER_APPROACH_POS = new TrcPose2D(
        RobotParams.Game.BLUE_LEFT_FLOWER_PICKUP.x - LEFT_FLOWER_APPROACH_DISTANCE,
        RobotParams.Game.BLUE_LEFT_FLOWER_PICKUP.y, RobotParams.Game.BLUE_LEFT_FLOWER_PICKUP.angle);
    // Shoot position after the flower: next to the wall. The start x is where the robot touches the wall, so back off
    // this far (in inches) from it. Tune on the field.
    private static final double LEFT_SHOOT_WALL_MARGIN = 1.0;
    private static final TrcPose2D LEFT_SHOOT_POS = new TrcPose2D(
        RobotParams.Game.STARTPOS_BLUE_LEFT_X - LEFT_SHOOT_WALL_MARGIN, RobotParams.Game.BLUE_LEFT_FAR_SCORE_POS.y,
        RobotParams.Game.BLUE_LEFT_FAR_SCORE_POS.angle);
    // After picking up the flower, back off this far (in inches) straight back from the pickup pose before going to
    // the score position (the flower intake is retracted after the back-off). Tune on the field.
    private static final double LEFT_FLOWER_BACKOFF_DISTANCE = 14.0;
    // Time limits (in seconds) for the flower drive legs. If a leg times out, the drive is canceled and we carry on.
    // Tune on the field.
    private static final double LEFT_FLOWER_APPROACH_TIMEOUT = 4.0;
    private static final double LEFT_FLOWER_LEG_TIMEOUT = 3.0;
    // The back-off also moves this far (in inches) to the robot's right (facing the flower), so the flower intake that
    // doesn't fully retract slides clear of the flower instead of getting stuck on it. The poses are mirrored for Red,
    // so the robot's right stays its right on both alliances. Tune on the field.
    private static final double LEFT_FLOWER_BACKOFF_SIDE_DISTANCE = 6.0;
    // Retract the flower intake once the robot is within this distance (in inches) of the back-off pose, so the retract
    // happens as the robot settles at the end of the back-off. If that never happens (the drive stalls or times out
    // short), the retract happens when the drive to the shoot position starts. Tune on the field.
    private static final double LEFT_FLOWER_RETRACT_DISTANCE = 2.0;
    private static final TrcPose2D LEFT_FLOWER_BACKOFF_POS = new TrcPose2D(
        RobotParams.Game.BLUE_LEFT_FLOWER_PICKUP.x -
        LEFT_FLOWER_BACKOFF_DISTANCE*Math.sin(Math.toRadians(RobotParams.Game.BLUE_LEFT_FLOWER_PICKUP.angle)) +
        LEFT_FLOWER_BACKOFF_SIDE_DISTANCE*Math.cos(Math.toRadians(RobotParams.Game.BLUE_LEFT_FLOWER_PICKUP.angle)),
        RobotParams.Game.BLUE_LEFT_FLOWER_PICKUP.y -
        LEFT_FLOWER_BACKOFF_DISTANCE*Math.cos(Math.toRadians(RobotParams.Game.BLUE_LEFT_FLOWER_PICKUP.angle)) -
        LEFT_FLOWER_BACKOFF_SIDE_DISTANCE*Math.sin(Math.toRadians(RobotParams.Game.BLUE_LEFT_FLOWER_PICKUP.angle)),
        RobotParams.Game.BLUE_LEFT_FLOWER_PICKUP.angle);
    // Intake jitter after reaching a pickup pose: back off a bit and drive in again so the intake gets another pass at
    // the balls. All tunable on the field. Enabled by RobotParams.Preferences.useLeftIntakeJitter, or set
    // JITTER_COUNT to 0.
    private static final int JITTER_COUNT = 1;                  // number of extra attempts after the first (if enabled)
    private static final double JITTER_BACKOFF_DISTANCE = 6.5;  // inches to back off from the pickup pose
    private static final double FLOWER_JITTER_POWER = 0.8;      // drive power limit while jittering at a flower
    // Drive power limit for the final drive in to a flower pickup (0.0 to 1.0, 1.0 = no slowdown). Tune on the field.
    private static final double FLOWER_PICKUP_POWER = 1.0;
    // Drive power limit while backing off the flower after the pickup. Separate from the drive-in power.
    private static final double LEFT_FLOWER_BACKOFF_POWER = 0.8;

    private enum State
    {
        START,
        SCORE_PRELOAD,
        PICKUP_LEFT_FLOWER,
        DRIVE_IN_TO_LEFT_FLOWER,
        WAIT_LEFT_FLOWER_INTAKE,
        BACK_OFF_FROM_FLOWER,
        RETURN_TO_SCORE_POS,
        SCORE_LEFT_FLOWER,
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
    private String driveStep = null;
    private TrcPose2D backOffTargetPose = null;
    private boolean retractPending = false;
    private final boolean leftFlowerAuto;
    private final boolean parkOnlyAuto;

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
        parkOnlyAuto = autoChoices.pasteurLeftAutoType == FtcAuto.PasteurLeftAutoType.ParkOnly;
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
        driveStep = null;
        retractPending = false;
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
                        sm.waitForEvents(parkOnlyAuto? State.GO_TO_PARK: State.SCORE_PRELOAD, event);
                    }
                    else
                    {
                        sm.setState(parkOnlyAuto? State.GO_TO_PARK: State.SCORE_PRELOAD);
                    }
                    break;

                case PICKUP_LEFT_FLOWER:
                    robot.globalTracer.traceInfo(moduleName, "***** Preload + Flower + Park: pick up the left flower.");
                    // Drive to the flower approach waypoint first. Deploy the flower intake while we are on the way
                    // so it is out by the time we get there.
                    if (robot.intake != null)
                    {
                        robot.setIntakeOn(true);
                        robot.intakeSubsystem.extendFlowerIntake();
                    }
                    robot.robotBase.purePursuitDrive.setMoveOutputLimit(1.0);
                    robot.robotBase.purePursuitDrive.start(
                        event, 0.0, false, null,
                        robot.adjustPoseByAlliance(Dashboard.DashboardParams.alliance, LEFT_FLOWER_APPROACH_POS));
                    driveStep = "drive to flower approach";
                    sm.waitForEvents(State.DRIVE_IN_TO_LEFT_FLOWER, LEFT_FLOWER_APPROACH_TIMEOUT, event);
                    break;

                case DRIVE_IN_TO_LEFT_FLOWER:
                    checkDriveTimedOut();
                    // At the approach waypoint (the flower intake is already out): drive in to the flower.
                    robot.globalTracer.traceInfo(
                        moduleName, "***** At flower approach waypoint %s, driving in at %.2f.",
                        robot.robotBase.driveBase.getFieldPosition(), FLOWER_PICKUP_POWER);
                    robot.robotBase.purePursuitDrive.setMoveOutputLimit(FLOWER_PICKUP_POWER);
                    robot.robotBase.purePursuitDrive.start(
                        event, 0.0, false, null,
                        robot.adjustPoseByAlliance(
                            Dashboard.DashboardParams.alliance, RobotParams.Game.BLUE_LEFT_FLOWER_PICKUP));
                    // Jitter attempts are skipped if RobotParams.Preferences.useLeftIntakeJitter is false.
                    setupJitter(
                        RobotParams.Game.BLUE_LEFT_FLOWER_PICKUP, State.WAIT_LEFT_FLOWER_INTAKE, FLOWER_JITTER_POWER);
                    driveStep = "drive in to flower";
                    sm.waitForEvents(State.JITTER_BACK, LEFT_FLOWER_LEG_TIMEOUT, event);
                    break;

                case WAIT_LEFT_FLOWER_INTAKE:
                    checkDriveTimedOut();
                    // Give the intake time to pick up the pollen before leaving the flower.
                    timer.set(FLOWER_INTAKE_DELAY, event);
                    sm.waitForEvents(State.BACK_OFF_FROM_FLOWER, event);
                    break;

                case BACK_OFF_FROM_FLOWER:
                    // Back straight off the flower first, so we don't drag the flower intake across the flower.
                    robot.globalTracer.traceInfo(
                        moduleName, "***** Backing off the flower to %s.", LEFT_FLOWER_BACKOFF_POS);
                    backOffTargetPose =
                        robot.adjustPoseByAlliance(Dashboard.DashboardParams.alliance, LEFT_FLOWER_BACKOFF_POS);
                    retractPending = true;
                    robot.robotBase.purePursuitDrive.setMoveOutputLimit(LEFT_FLOWER_BACKOFF_POWER);
                    robot.robotBase.purePursuitDrive.start(event, 0.0, false, null, backOffTargetPose);
                    driveStep = "back off flower";
                    sm.waitForEvents(State.RETURN_TO_SCORE_POS, LEFT_FLOWER_LEG_TIMEOUT, event);
                    break;

                case RETURN_TO_SCORE_POS:
                    checkDriveTimedOut();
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
                    // Backed off the flower and retracted the flower intake: now go to the shoot position. Far score
                    // position is beside the start position, close to the flower.
                    robot.robotBase.purePursuitDrive.start(
                        event, 0.0, false, null,
                        robot.adjustPoseByAlliance(
                            Dashboard.DashboardParams.alliance, LEFT_SHOOT_POS));
                    driveStep = "drive to score position";
                    sm.waitForEvents(State.SCORE_LEFT_FLOWER, LEFT_FLOWER_LEG_TIMEOUT, event);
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
                    if (PRE_SHOOT_INTAKE && robot.intake != null)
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
                                null, event, RobotParams.Game.AUTO_BALLS_TO_SHOOT, SHOOT_TIMEOUT,
                                true, HIVE_SETTLE_TIME, PRELOAD_AIM_TIMEOUT);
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
                            null, event, RobotParams.Game.AUTO_BALLS_TO_SHOOT, SHOOT_TIMEOUT, true,
                            HIVE_SETTLE_TIME, PRELOAD_AIM_TIMEOUT);
                        sm.waitForEvents(State.GO_TO_PARK, SHOOT_TIMEOUT, event);
                    }
                    else
                    {
                        sm.setState(State.GO_TO_PARK);
                    }
                    break;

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
                        sm.waitForEvents(State.JITTER_IN, LEFT_FLOWER_LEG_TIMEOUT, event);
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
                    sm.waitForEvents(State.JITTER_BACK, LEFT_FLOWER_LEG_TIMEOUT, event);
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
                            LEFT_SHOOT_POS.angle: RobotParams.Game.STARTPOSE_BLUE_LEFT.angle);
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
        jitterRemaining = RobotParams.Preferences.useLeftIntakeJitter? JITTER_COUNT: 0;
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

    /**
     * This method checks if the last flower drive leg timed out (its event was never signaled). If so, it logs the
     * timeout and cancels the drive so it doesn't keep running while we carry on with the next state.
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

}   //class CmdPasteurLeftAuto
