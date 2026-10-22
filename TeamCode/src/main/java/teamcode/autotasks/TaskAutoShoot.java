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
 * This class implements auto-assist task.
 */
public class TaskAutoShoot extends TrcAutoTask<TaskAutoShoot.State>
{
    private static final String moduleName = TaskAutoShoot.class.getSimpleName();

    public enum State
    {
        START,
        CHECK_TIMED_OUT,
        SHOOT,
        DONE
    }   //enum State

    private static class TaskParams
    {
        int ballsToShoot;
        double timeout;
        boolean useTargetTracking;
        boolean useVisionTipping;

        TaskParams(int ballsToShoot, double timeout, boolean useTargetTracking, boolean useVisionTipping)
        {
            this.ballsToShoot = ballsToShoot;
            this.timeout = timeout;
            this.useTargetTracking = useTargetTracking;
            this.useVisionTipping = useVisionTipping;
        }   //TaskParams

        @NonNull
        public String toString()
        {
            return "ballsToShoot=" + ballsToShoot +
                   ", timeout=" + timeout +
                   ", useTargetTracking=" + useTargetTracking +
                   ", useVisionTipping=" + useVisionTipping;
        }   //toString
    }   //class TaskParams

    private final Robot robot;
    private final TrcEvent event;

    private TaskParams taskParams = null;
    private boolean targetTrackingWasEnabled = false;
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
    }   //TaskAutoShoot

    /**
     * This method starts the auto-assist operation.
     *
     * @param owner specifies the owner to acquire subsystem ownerships, can be null if not requiring ownership.
     * @param completionEvent specifies the event to signal when done, can be null if none provided.
     * @param ballsToShoot specifies the number of balls to shoot.
     * @param timeout specifies timeout period in seconds waiting for Vision.
     * @param useTargetTracking specifies true to use TargetTracking, false otherwise.
     * @param useVisionTipping specifies true to use Vision to detect tipping, false otherwise.
     */
    public void autoShoot(
        String owner, TrcEvent completionEvent, int ballsToShoot, double timeout, boolean useTargetTracking,
        boolean useVisionTipping)
    {
        taskParams = new TaskParams(ballsToShoot, timeout, useTargetTracking, useVisionTipping);
        tracer.traceInfo(
            moduleName,
            "autoShoot(owner=" + owner + ", event=" + completionEvent + ", taskParams=(" + taskParams + "))");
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
        if (!targetTrackingWasEnabled)
        {
            // TargetTracking wasn't enabled, so turn it back off.
            robot.shooter.disableTargetTracking();
        }

        if (taskParams.useVisionTipping && robot.vision != null)
        {
            robot.vision.disableHiveTippedTrigger();
        }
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
                TrcEvent shooterReadyEvent;
                TrcEvent hiveTippedEvent;

                targetTrackingWasEnabled = robot.shooter.isTargetTrackingEnabled();
                // If TargetTracking is not enabled, enable it.
                if (!targetTrackingWasEnabled)
                {
                    tracer.traceInfo(moduleName, "TargetTracking was not enabled, enable now.");
                    robot.shooter.enableTargetTracking(
                        new TrcShooter.TargetTrackingParams(true, true, true), robot.shooterSubsystem::getAimInfo);
                }
                // Monitor for Shooter ready.
                event.clear();
                robot.shooter.monitorShooterReady(event, 0.0);
                shooterReadyEvent = event;

                if (taskParams.useVisionTipping && robot.vision != null)
                {
                    if (robot.vision.isTargetHiveUp())
                    {
                        tracer.traceInfo(moduleName, "Hive is already up.");
                        hiveTippedEvent = null;
                    }
                    else if (robot.vision.isHiveTippedTriggerEnabled())
                    {
                        // HiveTippedTrigger is already enabled, we just need to monitor the event it signals.
                        tracer.traceInfo(moduleName, "Monitor HiveTippedTrigger.");
                        hiveTippedEvent = robot.vision.getHiveTippedEvent();
                        hiveTippedEvent.clear();
                    }
                    else
                    {
                        tracer.traceWarn(moduleName, "HiveTippedTrigger is not enabled.");
                        hiveTippedEvent = null;
                    }
                }
                else
                {
                    tracer.traceInfo(moduleName, "Not using HiveTippedTrigger or vision is not enabled.");
                    hiveTippedEvent = null;
                }

                expiredTime = taskParams.timeout > 0.0? TrcTimer.getCurrentTime() + taskParams.timeout: 0.0;
                sm.waitForEvents(
                    State.CHECK_TIMED_OUT, true, false, taskParams.timeout, shooterReadyEvent, hiveTippedEvent);
                break;

            case CHECK_TIMED_OUT:
                // If we come here, either we timed out or both shooterReady and hiveTipped events are signaled.
                if (!sm.isTimedout())
                {
                    sm.setState(State.SHOOT);
                }
                else if (event.isSignaled())
                {
                    tracer.traceInfo(moduleName, "Timed out because Hive is not tipped up.");
                    sm.setState(State.DONE);
                }
                else
                {
                    tracer.traceInfo(moduleName, "Timed out because Shooter is not on-target.");
                    sm.setState(State.DONE);
                }
                break;

            case SHOOT:
                double timeout = expiredTime - TrcTimer.getCurrentTime();
                if (timeout > 0.0)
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
