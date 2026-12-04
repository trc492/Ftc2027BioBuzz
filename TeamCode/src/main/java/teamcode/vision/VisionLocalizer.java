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
import trclib.vision.TrcVisionLocalizer;

/**
 * This class implements a Vision Localizer. It supports robot vision localization while it is moving.
 */
public class VisionLocalizer
{
    private final String moduleName = getClass().getSimpleName();
    // Max turret change between two localization loops for the turret to count as still. The camera is on the
    // turret and the turret angle is read now, not at frame time, so a moving turret adds heading error.
    private static final double TURRET_STILL_TOLERANCE = 0.1;  // in degrees per loop
    // A detected cluster whose measured pitch or roll is further than this from its field pose is a wrong (mirror
    // image) pose solution, which can put the robot ~80 in off. Good solutions are within ~2 deg.
    private static final double CLUSTER_ANGLE_TOLERANCE = 10.0; // in degrees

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
    private LocalizationMode localizationMode = LocalizationMode.Disabled;
    private boolean localizePositionOnly = false;
    private Double prevPanAngle = null;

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
        this.localizePositionOnly = positionOnly;
        // Don't compare against a turret angle from an earlier localization.
        prevPanAngle = null;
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
        // Check every loop so the previous turret angle is always from the previous loop.
        boolean turretReady = isTurretReady();

        String visionId = null;
        TrcPose2D visionPose = null;
        double visionTimestampSec = 0.0;
        if (robot.vision.isAprilTagWebcamVisionEnabled())
        {
            FtcVisionAprilTag.TargetInfo aprilTagInfo = robot.vision.getWebcamDetectedCluster(null, null, null);
            if (aprilTagInfo != null && !isClusterPoseValid(aprilTagInfo))
            {
                // Skip this frame, OneShot stays armed.
                aprilTagInfo = null;
            }

            if (aprilTagInfo != null)
            {
                visionId = aprilTagInfo.label;
                visionPose = aprilTagInfo.getRobotPose();
                visionTimestampSec = aprilTagInfo.timestampSec;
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
            tracer.traceDebug(moduleName, "Turret not ready, skip localization (panAngle=%s).", prevPanAngle);
            visionPose = null;
        }

        if (visionPose != null)
        {
            // Vision returns the CAMERA field pose at frame time. Convert it to the robot field pose with the turret
            // angle first, then advance it by the odometry travel since the frame. The travel is in the robot frame,
            // so applying it to the camera pose (rotated by the turret) would move it in the wrong direction.
            TrcPose2D visionRobotPose = robot.shooterSubsystem.adjustRobotFieldPosition(visionPose);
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

        return false;
    }   //localizeRobot

    /**
     * This method checks if the turret angle can be used for localization: the pan has a valid zero, is not zero
     * calibrating and has not moved more than TURRET_STILL_TOLERANCE since the previous call. It must be called
     * once per localization loop.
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
        else
        {
            ready = robot.shooterSubsystem.isPanAngleValid() && prevPanAngle != null &&
                    Math.abs(panAngle - prevPanAngle) <= TURRET_STILL_TOLERANCE;
        }
        prevPanAngle = panAngle;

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
        if (localizeRobot() && localizationMode == LocalizationMode.OneShot)
        {
            // We are doing one-shot localization. It's done, turn it off.
            setLocalizationMode(LocalizationMode.Disabled, false);
        }
    }   //localizationTask

}   //class VisionLocalizer
