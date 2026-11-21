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

package teamcode.autotasks;

import androidx.annotation.NonNull;

import teamcode.Dashboard;
import teamcode.Robot;
import teamcode.subsystems.Shooter;
import trclib.robotcore.TrcAutoTask;
import trclib.robotcore.TrcEvent;
import trclib.robotcore.TrcOwnershipMgr;
import trclib.robotcore.TrcRobot;
import trclib.robotcore.TrcTaskMgr;
import trclib.subsystem.TrcShooter;
import trclib.timer.TrcTimer;

/**
 * This class implements auto shoot task.
 */
public class TaskAutoShoot extends TrcAutoTask<TaskAutoShoot.State>
{
    private static final String moduleName = TaskAutoShoot.class.getSimpleName();

    public enum State
    {
        START,
        CHECK_TIMED_OUT,
        WAIT_FOR_HIVE,
        SETTLE,
        SHOOT,
        DONE
    }   //enum State

    private static class TaskParams
    {
        int ballsToShoot;
        double timeout;
        boolean useVisionTipping;

        TaskParams(int ballsToShoot, double timeout, boolean useVisionTipping)
        {
            this.ballsToShoot = ballsToShoot;
            this.timeout = timeout;
            this.useVisionTipping = useVisionTipping;
        }   //TaskParams

        @NonNull
        public String toString()
        {
            return "ballsToShoot=" + ballsToShoot +
                   ", timeout=" + timeout +
                   ", useVisionTipping=" + useVisionTipping;
        }   //toString
    }   //class TaskParams

    private final Robot robot;
    private final TrcEvent event;
    private final TrcTimer settleTimer;

    private TaskParams taskParams = null;
    private TrcShooter.TargetTrackingParams prevTrackingParams = null;
    private double expiredTime = 0.0;

    /**
     * Constructor: Create an instance of the object.
     *
     * @param robot specifies the robot object that contains all the necessary subsystems.
     */
    public TaskAutoShoot(Robot robot)
    {
        super(moduleName);
        this.robot = robot;
        this.event = new TrcEvent(moduleName + ".event");
        this.settleTimer = new TrcTimer(moduleName + ".settleTimer");
    }   //TaskAutoShoot

    /**
     * This method starts the auto-assist operation.
     *
     * @param owner specifies the owner to acquire subsystem ownerships, can be null if not requiring ownership.
     * @param completionEvent specifies the event to signal when done, can be null if none provided.
     * @param ballsToShoot specifies the number of balls to shoot.
     * @param timeout specifies timeout period in seconds waiting for shooter ready, Hive tipped up and shooting.
     * @param useVisionTipping specifies true to use Vision to detect tipping, false otherwise.
     */
    public void autoShoot(
        String owner, TrcEvent completionEvent, int ballsToShoot, double timeout, boolean useVisionTipping)
    {
        taskParams = new TaskParams(ballsToShoot, timeout, useVisionTipping);
        tracer.traceInfo(
            moduleName,
            "autoShoot(owner=" + owner + ", event=" + completionEvent + ", taskParams=(" + taskParams + "))");
        // Don't overwrite the saved mode if a previous AutoShoot is still running (it holds full tracking).
        if (!isActive())
        {
            prevTrackingParams = robot.shooter.getTargetTrackingParams();
        }
        tracer.traceInfo(moduleName, "prevTrackingParams: " + prevTrackingParams);

        startAutoTask(owner, State.START, completionEvent);
    }   //autoShoot

    //
    // Implement TrcAutoTask abstract methods.
    //

    /**
     * This method is called to acquire ownership of all subsystems involved in the auto task operation. This is
     * typically called before starting an auto task operation.
     *
     * @param owner specifies the owner to acquire the subsystem ownerships.
     * @return true if acquired all subsystems ownership, false otherwise. It releases all ownership if any acquire
     *         failed.
     */
    @Override
    protected boolean acquireSubsystemsOwnership(String owner)
    {
        return owner == null ||
               robot.shooter.acquireExclusiveAccess(owner);
    }   //acquireSubsystemsOwnership

    /**
     * This method is called to release ownership of all subsystems involved in the auto task operation. This is
     * typically called if the auto task operation is completed or canceled.
     *
     * @param owner specifies the owner that acquired the subsystem ownerships.
     */
    @Override
    protected void releaseSubsystemsOwnership(String owner)
    {
        if (owner != null)
        {
            TrcOwnershipMgr ownershipMgr = TrcOwnershipMgr.getInstance();
            tracer.traceInfo(
                moduleName,
                "Releasing subsystem ownership on behalf of " + owner +
                "\n\tshooter=" + ownershipMgr.getOwner(robot.shooter));
            robot.shooter.releaseExclusiveAccess(owner);
        }
    }   //releaseSubsystemsOwnership

    /**
     * This method is called to stop all the subsystems. This is typically called if the auto task operation is
     * completed or canceled.
     *
     * @param owner specifies the owner that acquired the subsystem ownerships.
     */
    @Override
    protected void stopSubsystems(String owner)
    {
        tracer.traceInfo(moduleName, "Stopping subsystems.");
        settleTimer.cancel();
        robot.shooter.cancelShooterMonitor();
        robot.shooterSubsystem.cancelShootAction();
        // Restore the tracking mode from before AutoShoot.
        if (prevTrackingParams == null)
        {
            robot.shooter.disableTargetTracking();
        }
        else
        {
            robot.shooter.enableTargetTracking(prevTrackingParams, robot.shooterSubsystem::getAimInfo);
            prevTrackingParams = null;
        }
        // The flywheel may have just been turned off: back off any ball left at the top of the transfer.
        robot.shooterSubsystem.stopTransfer(null);
    }   //stopSubsystems

    /**
     * This method is called periodically to run the auto-assist task.
     *
     * @param owner specifies the owner that acquired the subsystem ownerships.
     * @param state specifies the current state of the task.
     * @param taskType specifies the type of task being run.
     * @param runMode specifies the competition mode (e.g. Autonomous, TeleOp, Test).
     * @param slowPeriodicLoop specifies true if it is running the slow periodic loop on the main robot thread,
     *        false if running the fast loop on the main robot thread.
     */
    @Override
    protected void runTaskState(
        String owner, State state, TrcTaskMgr.TaskType taskType, TrcRobot.RunMode runMode, boolean slowPeriodicLoop)
    {
        switch (state)
        {
            case START:
                robot.shooter.enableTargetTracking(
                    new TrcShooter.TargetTrackingParams(true, true, true), robot.shooterSubsystem::getAimInfo);
                expiredTime = taskParams.timeout > 0.0? TrcTimer.getCurrentTime() + taskParams.timeout: 0.0;
                // The ready event is signaled after the aim timeout even if pan/tilt never report on-target.
                robot.shooter.monitorShooterReady(event, Dashboard.SubsystemShooter.autoShootAimTimeout);
                sm.waitForEvents(State.CHECK_TIMED_OUT, taskParams.timeout, event);
                break;

            case CHECK_TIMED_OUT:
                if (sm.isTimedout())
                {
                    tracer.traceInfo(moduleName, "Timed out because Shooter is not on-target.");
                    sm.setState(State.DONE);
                }
                else if (!robot.shooter.shootMotor1.isVelocityOnTarget())
                {
                    // Aim timed out but the flywheel isn't up to speed, don't shoot. Wait for full ready instead.
                    double remaining = expiredTime > 0.0? expiredTime - TrcTimer.getCurrentTime(): 0.0;
                    if (expiredTime > 0.0 && remaining <= 0.0)
                    {
                        tracer.traceInfo(moduleName, "Timed out because Shooter is not on-target.");
                        sm.setState(State.DONE);
                    }
                    else
                    {
                        tracer.traceInfo(moduleName, "Aim timed out but flywheel is not ready, keep waiting.");
                        robot.shooter.monitorShooterReady(event, 0.0);
                        sm.waitForEvents(State.CHECK_TIMED_OUT, remaining, event);
                    }
                }
                else if (taskParams.useVisionTipping && robot.vision != null &&
                         robot.vision.isHiveTippedTriggerEnabled())
                {
                    sm.setState(State.WAIT_FOR_HIVE);
                }
                else
                {
                    if (taskParams.useVisionTipping)
                    {
                        tracer.traceWarn(moduleName, "HiveTippedTrigger is not enabled or no vision, shoot anyway.");
                    }
                    else
                    {
                        tracer.traceInfo(moduleName, "Not using HiveTippedTrigger, shoot now.");
                    }
                    sm.setState(State.SETTLE);
                }
                break;

            case WAIT_FOR_HIVE:
                if (robot.vision.isTargetHiveUp())
                {
                    sm.setState(State.SETTLE);
                }
                else if (expiredTime > 0.0 && TrcTimer.getCurrentTime() >= expiredTime)
                {
                    tracer.traceInfo(moduleName, "Timed out because Hive is not tipped up.");
                    sm.setState(State.DONE);
                }
                // Otherwise stay in this state and check again next loop.
                break;

            case SETTLE:
                // The first ball is fed right after the shooter reports ready, while the flywheel, hood and turret may
                // still be settling. Give them a moment so the first ball is shot from the same steady state as the
                // rest.
                if (Dashboard.SubsystemShooter.autoShootSettleTime > 0.0)
                {
                    settleTimer.set(Dashboard.SubsystemShooter.autoShootSettleTime, event);
                    sm.waitForEvents(State.SHOOT, event);
                }
                else
                {
                    sm.setState(State.SHOOT);
                }
                break;

            case SHOOT:
                double timeout = expiredTime > 0.0? expiredTime - TrcTimer.getCurrentTime(): 0.0;
                // Shoot if there is no timeout or if timeout hasn't expired yet.
                if (expiredTime == 0.0 || timeout > 0.0)
                {
                    tracer.traceInfo(moduleName, "Shoot " + taskParams.ballsToShoot + " balls.");
                    Shooter.ShootAction shootAction = new Shooter.ShootAction(taskParams.ballsToShoot, timeout);
                    robot.shooterSubsystem.shoot(null, event, shootAction);
                    sm.waitForEvents(State.DONE, event);
                }
                else
                {
                    tracer.traceInfo(moduleName, "Ran out of time!");
                    sm.setState(State.DONE);
                }
                break;

            case DONE:
            default:
                // Stop task.
                stopAutoTask(true);
                break;
        }
    }   //runTaskState
}   //class TaskAutoShoot
