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

package teamcode.vision;

import ftclib.sensor.FtcPinpointOdometry;
import ftclib.vision.FtcLimelightVision;
import ftclib.vision.FtcVisionAprilTag;
import teamcode.Robot;
import teamcode.RobotParams;
import trclib.dataprocessor.TrcUtil;
import trclib.pathdrive.TrcPose2D;
import trclib.pathdrive.TrcPose3D;
import trclib.robotcore.TrcDbgTrace;
import trclib.robotcore.TrcRobot;
import trclib.robotcore.TrcTaskMgr;
import trclib.timer.TrcTimer;
import trclib.vision.TrcVisionLocalizer;

/**
 * This class implements a Vision Localizer. It supports robot vision localization while it is moving.
 */
public class VisionLocalizer
{
    private final String moduleName = getClass().getSimpleName();
    // The turret counts as still when its angle stays within TURRET_STILL_TOLERANCE for TURRET_STILL_TIME. The
    // camera is on the turret and the turret angle is read now, not at frame time, so a moving turret adds heading
    // error. A time window works at any loop rate (the init loop is faster than the run loop), and it doesn't pass
    // a moving turret when two loops read the same cached encoder value.
    private static final double TURRET_STILL_TOLERANCE = 0.2;  // in degrees
    private static final double TURRET_STILL_TIME = 0.25;      // in seconds
    // A detected cluster whose measured pitch or roll is further than this from its field pose is a wrong (mirror
    // image) pose solution, which can put the robot ~80 in off. Good solutions are within ~2 deg.
    private static final double CLUSTER_ANGLE_TOLERANCE = 10.0; // in degrees
    // While OneShot is armed but not localized, trace why at this interval.
    private static final double PENDING_TRACE_INTERVAL = 1.0;   // in seconds

    public enum LocalizationMode
    {
        Disabled,
        OneShot,
        Continuous
    }   //enum LocalizationMode

    public final TrcDbgTrace tracer;
    private final Robot robot;
    private final TrcVisionLocalizer trcVisionLocalizer;
    private final TrcTaskMgr.TaskObject localizationTaskObj;
    private final FtcPinpointOdometry pinpointOdo;
    private final TrcTaskMgr.TaskObject pinpointFaultTaskObj;
    private int pinpointFaultCount = 0;
    private boolean faultRelocalize = false;
    private LocalizationMode localizationMode = LocalizationMode.Disabled;
    private boolean localizePositionOnly = false;
    private Double stillPanAngle = null;
    private double stillStartTime = 0.0;
    private double nextPendingTraceTime = 0.0;

    /**
     * Constructor: Create an instance of the object.
     *
     * @param robot specifies the robot object for accessing drive base odometry and vision.
     * @param bufferSize specifies the circular buffer size. The buffer should be large enough to contain data to
     *        cover the worst case period of processing a vision frame.
     */
    public VisionLocalizer(Robot robot, int bufferSize)
    {
        this.tracer = new TrcDbgTrace();
        this.robot = robot;
        this.trcVisionLocalizer = new TrcVisionLocalizer(bufferSize);
        this.localizationTaskObj = TrcTaskMgr.createTask(moduleName + ".localization", this::localizationTask);
        // Watch the Pinpoint for heading drift or reset and relocalize by vision when it happens.
        this.pinpointOdo =
            RobotParams.Preferences.relocalizeOnPinpointFault && robot.robotBase != null &&
            robot.robotBase.robotInfo.absoluteOdometry instanceof FtcPinpointOdometry?
                (FtcPinpointOdometry) robot.robotBase.robotInfo.absoluteOdometry: null;
        if (pinpointOdo != null)
        {
            pinpointFaultTaskObj = TrcTaskMgr.createTask(moduleName + ".pinpointFault", this::pinpointFaultTask);
            pinpointFaultTaskObj.registerTask(TrcTaskMgr.TaskType.PRE_PERIODIC_TASK);
        }
        else
        {
            pinpointFaultTaskObj = null;
        }
    }   //VisionLocalizer

    /**
     * Constructor: Create an instance of the object.
     *
     * @param robot specifies the robot object for accessing drive base odometry and vision.
     */
    public VisionLocalizer(Robot robot)
    {
        this(robot, TrcVisionLocalizer.DEF_BUFFER_SIZE);
    }   //VisionLocalizer

    /**
     * This method sets the localization mode.
     *
     * @param localizationMode specifies the localization mode.
     * @param positionOnly specifies true to localize robot position only (not heading), false otherwise.
     */
    public void setLocalizationMode(LocalizationMode localizationMode, boolean positionOnly)
    {
        tracer.traceInfo(moduleName, "Set Localization Mode to " + localizationMode);
        this.localizationMode = localizationMode;
        // Any caller other than pinpointFaultTask (which sets it after this call) is not a fault relocalization.
        faultRelocalize = false;
        this.localizePositionOnly = positionOnly;
        // Don't compare against a turret angle from an earlier localization.
        stillPanAngle = null;
        if (localizationMode == LocalizationMode.Disabled)
        {
            localizationTaskObj.unregisterTask();
        }
        else
        {
            localizationTaskObj.registerTask(TrcTaskMgr.TaskType.PRE_PERIODIC_TASK);
        }
    }   //setLocalizationMode

    /**
     * This method localizes the robot using vision. This method assumes vision and localization is enabled.
     *
     * @return true if vision sees AprilTag and localizes successfully, false otherwise.
     */
    private boolean localizeRobot()
    {
        TrcPose2D robotPose = robot.robotBase.driveBase.getFieldPosition();
        double currTimestampSec = System.nanoTime()/1_000_000_000.0;
        trcVisionLocalizer.addTimedPose(currTimestampSec, robotPose);
        // Check every loop so the turret still window is tracked even when vision has no detection.
        boolean turretReady = isTurretReady();

        String visionId = null;
        TrcPose2D visionPose = null;
        double visionTimestampSec = 0.0;
        // For the pending trace: what vision returned this loop.
        String clusterStatus = "none";
        if (robot.vision.isAprilTagWebcamVisionEnabled())
        {
            FtcVisionAprilTag.TargetInfo aprilTagInfo = robot.vision.getWebcamDetectedCluster(null, null, null);
            if (aprilTagInfo != null && !isClusterPoseValid(aprilTagInfo))
            {
                // Skip this frame, OneShot stays armed.
                clusterStatus = "rejected " + aprilTagInfo.label;
                aprilTagInfo = null;
            }

            if (aprilTagInfo != null)
            {
                visionId = aprilTagInfo.label;
                visionPose = aprilTagInfo.getRobotPose();
                visionTimestampSec = aprilTagInfo.timestampSec;
                clusterStatus = visionId;
                tracer.traceDebug(moduleName, "ClusterInfo: " + aprilTagInfo);
            }
        }
        else
        {
            // Using Limelight MT2 for localization.
            robot.vision.limelightVision.updateRobotHeading(TrcUtil.normalizeAngle(-robotPose.angle));

            FtcLimelightVision.TargetInfo aprilTagInfo =
                robot.vision.getLimelightDetectedTarget(FtcLimelightVision.ResultType.Fiducial, null, null);
            if (aprilTagInfo != null)
            {
                int aprilTagId = (int) aprilTagInfo.objId;
                visionId = RobotParams.Game.getClusterName(aprilTagId);
                visionPose = aprilTagInfo.getRobotPose();
                visionTimestampSec = aprilTagInfo.timestampSec;
            }
        }

        if (visionPose != null && !turretReady)
        {
            // Turret is not zeroed, still zero calibrating or moving. Skip this frame, OneShot stays armed.
            tracer.traceDebug(moduleName, "Turret not ready, skip localization (panAngle=%s).", stillPanAngle);
            visionPose = null;
        }

        if (visionPose != null && faultRelocalize && isPathFollowing())
        {
            // Relocalizing for a Pinpoint fault: don't make the pose jump under a running path, wait until it's done.
            tracer.traceDebug(moduleName, "Path following, defer fault relocalization.");
            visionPose = null;
        }

        if (visionPose != null)
        {
            // Vision returns the CAMERA field pose at frame time. Convert it to the robot field pose with the turret
            // angle first, then advance it by the odometry travel since the frame. The travel is in the robot frame,
            // so applying it to the camera pose (rotated by the turret) would move it in the wrong direction.
            TrcPose2D visionRobotPose = robot.shooterSubsystem.getAimer().adjustRobotFieldPosition(visionPose);
            TrcPose2D robotVel = robot.robotBase.driveBase.getRobotVelocity();
            TrcPose2D localizedPose =
                Math.hypot(robotVel.x, robotVel.y) > 0.01 || Math.abs(robotVel.angle) > 1.0?
                    trcVisionLocalizer.getLocalizedPose(visionTimestampSec, visionRobotPose, robotPose):
                    visionRobotPose;
            robot.robotBase.driveBase.setFieldPosition(localizedPose, localizePositionOnly);
            if (localizationMode == LocalizationMode.OneShot)
            {
                robot.globalTracer.traceInfo(
                    moduleName,
                    "VisionLocalize: currTime=%.3f, localize %s->%s->%s, VisionPose[%s](time=%.3f, pose=%s)",
                    currTimestampSec, robotPose, visionRobotPose, localizedPose, visionId, visionTimestampSec,
                    visionPose);
            }
            return true;
        }

        if (localizationMode == LocalizationMode.OneShot)
        {
            double currTime = TrcTimer.getCurrentTime();

            if (currTime >= nextPendingTraceTime)
            {
                nextPendingTraceTime = currTime + PENDING_TRACE_INTERVAL;
                robot.globalTracer.traceInfo(
                    moduleName, "OneShot pending: cluster=%s, turretReady=%s, panAngle=%s, panValid=%s",
                    clusterStatus, turretReady, robot.shooter != null? robot.shooter.getPanAngle(): null,
                    robot.shooterSubsystem == null || robot.shooterSubsystem.isPanAngleValid());
            }
        }

        return false;
    }   //localizeRobot

    /**
     * This method checks if the robot is following a path (Pure Pursuit or PID drive).
     *
     * @return true if following a path, false otherwise.
     */
    private boolean isPathFollowing()
    {
        return robot.robotBase.purePursuitDrive != null && robot.robotBase.purePursuitDrive.isActive() ||
               robot.robotBase.pidDrive != null && robot.robotBase.pidDrive.isActive();
    }   //isPathFollowing

    /**
     * This method checks if the turret angle can be used for localization: the pan has a valid zero, is not zero
     * calibrating and has stayed within TURRET_STILL_TOLERANCE for TURRET_STILL_TIME. It must be called every
     * localization loop.
     *
     * @return true if the turret is ready for localization, false otherwise.
     */
    private boolean isTurretReady()
    {
        Double panAngle = robot.shooter != null? robot.shooter.getPanAngle(): null;
        boolean ready;

        if (panAngle == null)
        {
            // No pan motor, the camera is fixed.
            ready = true;
        }
        else if (!robot.shooterSubsystem.isPanAngleValid())
        {
            stillPanAngle = null;
            ready = false;
        }
        else
        {
            double currTime = TrcTimer.getCurrentTime();

            if (stillPanAngle == null || Math.abs(panAngle - stillPanAngle) > TURRET_STILL_TOLERANCE)
            {
                // Turret moved (or first check), restart the still window here.
                stillPanAngle = panAngle;
                stillStartTime = currTime;
            }
            ready = currTime - stillStartTime >= TURRET_STILL_TIME;
        }

        return ready;
    }   //isTurretReady

    /**
     * This method checks if the pose solution of a detected AprilTag cluster is plausible: its measured pitch and
     * roll must be within CLUSTER_ANGLE_TOLERANCE of the cluster's field pose (all clusters are tilted up by
     * APRILTAG_PITCH_UP with no roll). It rejects the mirror image solutions of the AprilTag pose ambiguity.
     *
     * @param clusterInfo specifies the detected cluster.
     * @return true if the pose solution is plausible, false otherwise.
     */
    private boolean isClusterPoseValid(FtcVisionAprilTag.TargetInfo clusterInfo)
    {
        TrcPose3D targetPose3d = clusterInfo.getTargetPose3d();
        boolean valid =
            targetPose3d != null &&
            Math.abs(targetPose3d.pitch - RobotParams.Game.APRILTAG_PITCH_UP) <= CLUSTER_ANGLE_TOLERANCE &&
            Math.abs(targetPose3d.roll) <= CLUSTER_ANGLE_TOLERANCE;

        if (!valid)
        {
            robot.globalTracer.traceWarn(
                moduleName, "Rejected %s pose solution: targetPose3d=%s", clusterInfo.label, targetPose3d);
        }

        return valid;
    }   //isClusterPoseValid

    /**
     * This method runs one localization step from the OpMode's initPeriodic. Periodic tasks only run after Start, so
     * without this, OneShot localization armed during init waits for the first loop after Start. It does nothing if
     * localization is disabled. If init doesn't localize, OneShot stays armed and runs after Start.
     */
    public void initPeriodicLocalize()
    {
        if (localizationMode != LocalizationMode.Disabled)
        {
            runLocalization();
        }
    }   //initPeriodicLocalize

    /**
     * This method localizes the robot and turns off OneShot localization once it succeeds.
     */
    private void runLocalization()
    {
        if (localizeRobot() && localizationMode == LocalizationMode.OneShot)
        {
            // We are doing one-shot localization. It's done, turn it off.
            setLocalizationMode(LocalizationMode.Disabled, false);
        }
    }   //runLocalization

    /**
     * This method is called every robot loop to watch the Pinpoint for heading drift or a reset. When it happens and
     * no localization is armed, it arms a OneShot relocalization (position and heading). The relocalization waits
     * for a good AprilTag fix as usual, and also until any running path is done so the pose doesn't jump under it.
     *
     * @param taskType specifies the type of task being run.
     * @param runMode specifies the competition mode that is running.
     * @param slowPeriodicLoop specifies true if it is running the slow periodic loop on the main robot thread,
     *        false otherwise.
     */
    private void pinpointFaultTask(TrcTaskMgr.TaskType taskType, TrcRobot.RunMode runMode, boolean slowPeriodicLoop)
    {
        int faultCount = pinpointOdo.getHeadingDriftCount() + pinpointOdo.getResetCount();

        if (faultCount != pinpointFaultCount)
        {
            pinpointFaultCount = faultCount;
            // Don't override a localization that is already armed (driver OneShot or Continuous).
            if (localizationMode == LocalizationMode.Disabled)
            {
                robot.globalTracer.traceInfo(
                    moduleName, "Pinpoint fault (drift=%d, reset=%d): arming OneShot relocalization.",
                    pinpointOdo.getHeadingDriftCount(), pinpointOdo.getResetCount());
                setLocalizationMode(LocalizationMode.OneShot, false);
                faultRelocalize = true;
            }
        }
    }   //pinpointFaultTask

    /**
     * This method is called periodically to run the auto task.
     *
     * @param taskType specifies the type of task being run.
     * @param runMode specifies the competition mode (e.g. Autonomous, TeleOp, Test).
     * @param slowPeriodicLoop specifies true if it is running the slow periodic loop on the main robot thread,
     *        false otherwise.
     */
    private void localizationTask(TrcTaskMgr.TaskType taskType, TrcRobot.RunMode runMode, boolean slowPeriodicLoop)
    {
        // If localizationTask is called, it is enabled.
        runLocalization();
    }   //localizationTask

}   //class VisionLocalizer
