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

package teamcode;

import androidx.annotation.NonNull;

import java.util.stream.Stream;

import ftclib.drivebase.FtcRobotBase;
import ftclib.driverio.FtcDashboard;
import ftclib.driverio.FtcMatchInfo;
import ftclib.robotcore.FtcOpMode;
import ftclib.sensor.FtcRobotBattery;
import ftclib.vision.FtcLimelightVision;
import ftclib.vision.FtcVisionAprilTag;
import teamcode.autotasks.TaskAutoPickup;
import teamcode.autotasks.TaskAutoShoot;
import teamcode.indicators.LEDIndicator;
import teamcode.subsystems.DriveBase;
import teamcode.subsystems.Intake;
import teamcode.subsystems.Shooter;
import teamcode.vision.Vision;
import trclib.dataprocessor.TrcUtil;
import trclib.motor.TrcMotor;
import trclib.motor.TrcServo;
import trclib.pathdrive.TrcPose2D;
import trclib.robotcore.TrcAutoTask;
import trclib.robotcore.TrcDbgTrace;
import trclib.robotcore.TrcEvent;
import trclib.robotcore.TrcRobot;
import trclib.sensor.TrcDigitalInput;
import trclib.sensor.TrcTrigger;
import trclib.sensor.TrcTriggerGridZones;
import trclib.subsystem.TrcRollerIntake;
import trclib.subsystem.TrcShooter;
import trclib.subsystem.TrcSubsystem;
import trclib.vision.TrcVisionRelocalize;

/**
 * This class creates the robot object that consists of sensors, indicators, drive base and all the subsystems.
 */
public class Robot
{
    private final String moduleName = getClass().getSimpleName();

    public enum Alliance
    {
        Red,
        Blue
    }   //enum Alliance

    public enum RelocalizationMode
    {
        Disabled,
        OneShot,
        Continuous
    }   //enum RelocalizationMode

    // Global objects.
    public final TrcDbgTrace globalTracer = TrcDbgTrace.getGlobalTracer();
    public final FtcOpMode opMode;
    public final FtcDashboard dashboard;
    public static FtcMatchInfo matchInfo = null;    // Initialized by FtcAuto.
    // Robot Drive.
    public DriveBase robotDriveBase;
    public FtcRobotBase.RobotInfo robotInfo;
    public FtcRobotBase robotBase;
    private static TrcPose2D endOfAutoRobotPose = null;
    // Sensors and indicators.
    public FtcRobotBattery battery;
    public LEDIndicator ledIndicator;
    // Vision.
    public Vision vision;
    private RelocalizationMode relocalizationMode = RelocalizationMode.Disabled;
    public TrcVisionRelocalize trcVisionRelocalize = null;
    //
    // Other subsystems.
    //
    public Shooter shooterSubsystem;
    public TrcShooter shooter;
    public Intake intakeSubsystem;
    public TrcRollerIntake intake;
    //
    // Auto Tasks.
    //
    public TaskAutoShoot autoShootTask;
    public TaskAutoPickup autoPickupTask;
    //
    // FieldZoneTrigger support.
    //
    private TrcTriggerGridZones fieldZoneTrigger;
    private RobotParams.Game.HiveCluster targetHiveCluster = null;
    public TrcPose2D targetFieldPose = null;

    /**
     * Constructor: Create an instance of the object.
     *
     * @param runMode specifies robot running mode (Auto, TeleOp, Test), can be used to create and initialize mode
     *        specific sensors and subsystems if necessary.
     */
    public Robot(TrcRobot.RunMode runMode)
    {
        // Initialize global objects.
        opMode = FtcOpMode.getInstance();
        dashboard = FtcDashboard.getInstance();
        speak("Init starting");

        // Create and initialize DriveBase and RobotInfo. This must be done early because subsequent components may
        // require it.
        robotDriveBase = new DriveBase(this);
        robotInfo = robotDriveBase.getRobotInfo();
        robotBase = robotDriveBase.getRobotBase();
        if (robotBase != null)
        {
            globalTracer.traceInfo(moduleName, "Creating FieldZoneTrigger.");
            fieldZoneTrigger =
                new TrcTriggerGridZones(
                    moduleName + ".fieldZoneTrigger",
                    ()->robotBase.driveBase.getXPosition(), ()->robotBase.driveBase.getYPosition(),
                    RobotParams.Game.fieldXThresholdPoints, RobotParams.Game.fieldYThresholdPoints);
        }

        // Create and initialize sensors and indicators.
        battery = RobotParams.Preferences.useBatteryMonitor? new FtcRobotBattery(): null;
        ledIndicator = RobotParams.Preferences.useLED && robotInfo.indicatorsInfo != null?
            new LEDIndicator(robotInfo.indicatorsInfo): null;

        // Create and initialize Vision subsystem.
        if (RobotParams.Preferences.useVision && robotInfo.camInfos != null && robotInfo.camInfos.length > 0)
        {
            vision = new Vision(this);
            if (RobotParams.Preferences.visionRelocalizeEnabled && robotBase != null)
            {
                trcVisionRelocalize = new TrcVisionRelocalize(100);
            }
        }

        //
        // Create and initialize other subsystems.
        //

        // If robotType is VisionOnly, the robot controller is disconnected from the robot for testing vision.
        // In this case, we should not instantiate any robot hardware.
        if (RobotParams.Preferences.robotType != DriveBase.RobotType.VisionOnly)
        {
            if (RobotParams.Preferences.useSubsystems)
            {
                // Create subsystems.
                if (RobotParams.Preferences.useShooter)
                {
                    shooterSubsystem = new Shooter(this);
                    shooter = shooterSubsystem.getShooter();
                }

                if (RobotParams.Preferences.useIntake)
                {
                    intakeSubsystem = new Intake(this);
                    intake = intakeSubsystem.getIntake();
                }
                // Zero calibrate all subsystems only in Auto or if TeleOp is run standalone without prior Auto.
                // There is no reason to zero calibrate again if Auto was run right before TeleOp.
                if (runMode == TrcRobot.RunMode.AUTO_MODE || FtcAuto.autoChoices.strategy == null)
                {
                    zeroCalibrate(null, null);
                }
            }
        }
        speak("Init complete");

        Dashboard.DashboardParams.updateDashboardEnabled = RobotParams.Preferences.updateDashboard;
        if (Dashboard.DashboardParams.updateDashboardEnabled)
        {
            dashboard.enableDashboardUpdate(1, true);
        }
    }   //Robot

    /**
     * This method returns the instance name.
     *
     * @return instance name.
     */
    @NonNull
    @Override
    public String toString()
    {
        return RobotParams.Preferences.robotType.toString();
    }   //toString

    /**
     * This method called by all OpModes to initialize all subsystems way before match starts.
     */
    public void subsystemsInit()
    {
       // Initialize vision for AprilTag clusters. Required for Vision re-localization.
        if (vision != null)
        {
            vision.setAprilTagWebcamVisionEnabled(true);
        }
        // Re-localize robot using vision. Required before turning ON FieldZoneTrigger.
        setRelocalizationMode(Robot.RelocalizationMode.OneShot);
        // Enable FieldZoneTrigger.
        setFieldZoneTriggerEnabled(true);
        // Enable HiveTippedTrigger (requires Vision).
        if (vision != null)
        {
            vision.enableHiveTippedTrigger(null);
        }
        // Enable target tracking.
        if (shooterSubsystem != null)
        {
            shooterSubsystem.enableTargetTracking(true, true, true);
        }
    }   //subsystemsInit

    /**
     * This method is call when the robot mode is about to start. It contains code to initialize robot hardware
     * necessary for running the robot mode.
     *
     * @param runMode specifies the robot mode it is about to start, can be used to initialize mode specific hardware.
     */
    public void startMode(TrcRobot.RunMode runMode)
    {
        if (robotBase != null)
        {
            if (robotBase.gyro != null)
            {
                robotBase.gyro.setEnabled(true);
                // The following are performance counters, could be disabled for competition if you want.
                // But it might give you some insight if somehow autonomous wasn't performing as expected.
                robotBase.gyro.setElapsedTimerEnabled(true);
            }
            //
            // Enable odometry for all opmodes. We may need odometry in TeleOp for auto-assist drive.
            //
            robotBase.driveBase.setOdometryEnabled(true);
            if (runMode == TrcRobot.RunMode.TELEOP_MODE && endOfAutoRobotPose != null)
            {
                // We had a previous autonomous run that saved the robot position at the end, restore it.
                robotBase.driveBase.setFieldPosition(endOfAutoRobotPose);
                globalTracer.traceInfo(moduleName, "Restore saved RobotPose=" + endOfAutoRobotPose);
            }
            // Consume it so it's no longer valid for next run.
            endOfAutoRobotPose = null;
        }
        // Start performance timers.
        TrcDigitalInput.setElapsedTimerEnabled(true);
        TrcMotor.setElapsedTimerEnabled(true);
        TrcServo.setElapsedTimerEnabled(true);
    }   //startMode

    /**
     * This method is call when the robot mode is about to end. It contains code to cleanup robot hardware before
     * exiting the robot mode.
     *
     * @param runMode specifies the robot mode it is about to stop, can be used to cleanup mode specific hardware.
     */
    public void stopMode(TrcRobot.RunMode runMode)
    {
        // Stop everything.
        cancelAll();
        if (robotBase != null)
        {
            if (runMode == TrcRobot.RunMode.AUTO_MODE)
            {
                // Save current robot location at the end of autonomous so subsequent teleop run can restore it.
                endOfAutoRobotPose = robotBase.driveBase.getFieldPosition();
                globalTracer.traceInfo(moduleName, "Saved robot pose=" + endOfAutoRobotPose);
            }
            // Disable odometry.
            robotBase.driveBase.setOdometryEnabled(false);
            // Disable gyro task.
            if (robotBase.gyro != null)
            {
                robotBase.gyro.setEnabled(false);
            }
        }
        //
        // Disable vision.
        //
        if (vision != null)
        {
            if (vision.isLimelightVisionEnabled())
            {
                globalTracer.traceInfo(moduleName, "Disabling LimelightVision.");
                vision.setLimelightVisionEnabled(null);
            }

            if (vision.isAprilTagWebcamVisionEnabled())
            {
                globalTracer.traceInfo(moduleName, "Disabling Webcam AprilTagVision.");
                vision.setCameraStreamEnabled(false);
                vision.disableStatusUpdate();
                vision.disableHiveTippedTrigger();
                vision.setAprilTagWebcamVisionEnabled(false);
            }

//            if (vision.isColorBlobWebcamVisionEnabled(null))
//            {
//                globalTracer.traceInfo(moduleName, "Disabling Webcam ColorBlobVision.");
//                vision.setColorBlobWebcamVisionEnabled(null, false);
//            }
//
            vision.close();
       }

        if (ledIndicator != null)
        {
            globalTracer.traceInfo(moduleName, "Turning all LED indicators OFF.");
            ledIndicator.reset();
        }
        //
        // Print all performance counters if there are any.
        //
        if (robotBase != null && robotBase.gyro != null)
        {
            robotBase.gyro.printElapsedTime(globalTracer);
            robotBase.gyro.setElapsedTimerEnabled(false);
        }
        TrcDigitalInput.printElapsedTime(globalTracer);
        TrcDigitalInput.setElapsedTimerEnabled(false);
        TrcMotor.printElapsedTime(globalTracer);
        TrcMotor.setElapsedTimerEnabled(false);
        TrcServo.printElapsedTime(globalTracer);
        TrcServo.setElapsedTimerEnabled(false);
    }   //stopMode

    /**
     * This method is called periodically on the main robot thread. Typically, you put code here that requires to be
     * run regardless of RobotMode (autonomous or teleop).
     *
     * @param elapsedTime specifies the elapsed time since the mode started.
     * @param slowPeriodicLoop specifies true if it is running the slow periodic loop on the main robot thread,
     *        false otherwise.
     */
    public void periodic(double elapsedTime, boolean slowPeriodicLoop)
    {
        // If relocalization mode is not disabled, we already checked vision is enabled and we have
        // trcVisionRelocalize created.
        if (relocalizationMode != RelocalizationMode.Disabled)
        {
            if (relocalizeRobot() && relocalizationMode == RelocalizationMode.OneShot)
            {
                // We are doing one-shot re-localization. It's done, turn it off.
                relocalizationMode = RelocalizationMode.Disabled;
            }
        }
    }   //periodic

    /**
     * This method is called to cancel all pending operations and release the ownership of all subsystems.
     */
    public void cancelAll()
    {
        globalTracer.traceInfo(moduleName, "Cancel all operations.");
        // Cancel auto tasks.
        TrcAutoTask.cancelAllTasks();
        // Cancel subsystems.
        if (robotBase != null) robotBase.cancel();
        TrcSubsystem.cancelAll();
    }   //cancelAll

    /**
     * This method zero calibrates all subsystems.
     *
     * @param owner specifies the owner ID to check if the caller has ownership of the motor.
     * @param completionEvent specifies the event to signal when the zero calibration is done,
     *        can be null if not provided.
     */
    public void zeroCalibrate(String owner, TrcEvent completionEvent)
    {
        globalTracer.traceInfo(moduleName, "Zero calibrate all subsystems.");
        TrcSubsystem.zeroCalibrateAll(owner, completionEvent);
    }   //zeroCalibrate

    /**
     * This method retracts all appendages for robot high speed traveling.
     */
    public void turtle()
    {
        globalTracer.traceInfo(moduleName, "Turtle mode.");
        TrcSubsystem.resetStateAll();
    }   //turtle

    /**
     * This method relocalizes the robot using vision. This method assumes vision and relocalize
     * is enabled.
     *
     * @return true if vision sees AprilTag and relocalize successfully, false otherwise.
     */
    private boolean relocalizeRobot()
    {
        TrcPose2D robotPose = robotBase.driveBase.getFieldPosition();
        double currTimestampSec = System.nanoTime()/1_000_000_000.0;
        trcVisionRelocalize.addTimedPose(currTimestampSec, robotPose);

        String visionId = null;
        TrcPose2D visionPose = null;
        double visionTimestampSec = 0.0;
        if (vision.isAprilTagWebcamVisionEnabled())
        {
            FtcVisionAprilTag.TargetInfo aprilTagInfo = vision.getWebcamDetectedCluster(null, null, null);
            if (aprilTagInfo != null)
            {
                visionId = aprilTagInfo.label;
                visionPose = aprilTagInfo.getRobotPose();
                visionTimestampSec = aprilTagInfo.timestampSec;
            }
        }
        else
        {
            // Using Limelight MT2 for relocalization.
            vision.limelightVision.updateRobotHeading(TrcUtil.normalizeAngle(-robotPose.angle));

            FtcLimelightVision.TargetInfo aprilTagInfo =
                vision.getLimelightDetectedTarget(FtcLimelightVision.ResultType.Fiducial, null, null);
            if (aprilTagInfo != null)
            {
                int aprilTagId = (int) aprilTagInfo.objId;
                visionId = RobotParams.Game.getClusterName(aprilTagId);
                visionPose = aprilTagInfo.getRobotPose();
                visionTimestampSec = aprilTagInfo.timestampSec;
            }
        }

        if (visionPose != null)
        {
            TrcPose2D robotVel = robotBase.driveBase.getRobotVelocity();
            TrcPose2D relocalizedPose =
                Math.hypot(robotVel.x, robotVel.y) > 0.01 || Math.abs(robotVel.angle) > 1.0?
                    trcVisionRelocalize.getRelocalizedPose(visionTimestampSec, visionPose, robotPose):
                    visionPose;

            robotBase.driveBase.setFieldPosition(relocalizedPose);
            globalTracer.traceInfo(
                moduleName,
                "VisionRelocalize: currTime=%.3f, Relocalize %s->%s, VisionPose[%s](time=%.3f, pose=%s)",
                currTimestampSec, robotPose, relocalizedPose, visionId, visionTimestampSec, visionPose);
            return true;
        }

        return false;
    }   //relocalizeRobot

    /**
     * This method sets the relocalization mode.
     *
     * @param relocalizationMode specifies the relocalization mode.
     */
    public void setRelocalizationMode(RelocalizationMode relocalizationMode)
    {
        if (vision != null && RobotParams.Preferences.visionRelocalizeEnabled && trcVisionRelocalize != null)
        {
            globalTracer.traceInfo(moduleName, "setRelocalizationMode to " + relocalizationMode);
            this.relocalizationMode = relocalizationMode;
        }
        else
        {
            globalTracer.traceInfo(moduleName, "Relocalization is not enabled.");
            this.relocalizationMode = RelocalizationMode.Disabled;
        }
    }   //setRelocalizationMode

    /**
     * This method sets the robot's starting position according to the autonomous choices.
     *
     * @param autoChoices specifies all the auto choices.
     */
    public void setRobotStartPosition(FtcAuto.AutoChoices autoChoices)
    {
        TrcPose2D startPose = adjustPoseByAlliance(
            Dashboard.DashboardParams.alliance, false,
            autoChoices.startPos == FtcAuto.AutoStartPos.Left?
                RobotParams.Game.STARTPOSE_BLUE_LEFT: RobotParams.Game.STARTPOSE_BLUE_RIGHT);
        robotBase.driveBase.setFieldPosition(startPose);
    }   //setRobotStartPosition

    /**
     * This method adjusts the given pose in the blue alliance to be the specified alliance.
     *
     * @param alliance specifies the alliance to be converted to.
     * @param isTileUnit specifies true if x and y are in tile unit, false if in inches.
     * @param relativePose specifies if the pose is a relative pose.
     * @param x specifies x position in the blue alliance in the specified unit.
     * @param y specifies y position in the blue alliance in the specified unit.
     * @param heading specifies heading in the blue alliance in degrees.
     * @return pose adjusted to be in the specified alliance in inches.
     */
    public TrcPose2D adjustPoseByAlliance(
        Robot.Alliance alliance, boolean isTileUnit, boolean relativePose, double x, double y, double heading)
    {
        TrcPose2D newPose = new TrcPose2D(x, y, heading);

        if (alliance == Robot.Alliance.Red)
        {
            if (relativePose)
            {
                if (!RobotParams.Field.mirroredField)
                {
                    newPose.x = -newPose.x;
                }
            }
            // Translate red alliance pose to blue alliance pose.
            else if (RobotParams.Field.mirroredField)
            {
                // Field is mirrored on X axis.
                // Same X, Flip Y. Heading left becomes right and right becomes left.
                double angleDelta = (newPose.angle - 90.0)*2.0;
                newPose.angle -= angleDelta;
                newPose.y = -newPose.y;
            }
            else
            {
                // Field is symmetrical.
                // Flip X, Flip Y. Heading flips 180-degree.
                newPose.x = -newPose.x;
                newPose.y = -newPose.y;
                newPose.angle = (newPose.angle + 180.0) % 360.0;
            }
        }

        if (isTileUnit)
        {
            newPose.x *= RobotParams.Field.fullTileInches;
            newPose.y *= RobotParams.Field.fullTileInches;
        }

        return newPose;
    }   //adjustPoseByAlliance

    /**
     * This method adjusts the given pose in the blue alliance to be the specified alliance.
     *
     * @param alliance specifies the alliance to be converted to.
     * @param isTileUnit specifies true if x and y are in tile unit, false if in inches.
     * @param x specifies x position in the blue alliance in the specified unit.
     * @param y specifies y position in the blue alliance in the specified unit.
     * @param heading specifies heading in the blue alliance in degrees.
     * @return pose adjusted to be in the specified alliance in inches.
     */
    public TrcPose2D adjustPoseByAlliance(
        Robot.Alliance alliance, boolean isTileUnit, double x, double y, double heading)
    {
        return adjustPoseByAlliance(alliance, isTileUnit, false, x, y, heading);
    }   //adjustPoseByAlliance

    /**
     * This method adjusts the given pose in the blue alliance to be the specified alliance.
     *
     * @param alliance specifies the alliance to be converted to.
     * @param x specifies x position in the blue alliance in tile unit.
     * @param y specifies y position in the blue alliance in tile unit.
     * @param heading specifies heading in the blue alliance in degrees.
     * @return pose adjusted to be in the specified alliance in inches.
     */
    public TrcPose2D adjustPoseByAlliance(Robot.Alliance alliance, double x, double y, double heading)
    {
        return adjustPoseByAlliance(alliance, false, false, x, y, heading);
    }   //adjustPoseByAlliance

    /**
     * This method adjusts the given pose in the blue alliance to be the specified alliance.
     *
     * @param alliance specifies the alliance to be converted to.
     * @param isTileUnit specifies true if pose is in tile units, false in inches.
     * @param relativePose specifies if the pose is a relative pose.
     * @param pose specifies pose in the blue alliance in the specified unit.
     * @return pose adjusted to be in the specified alliance in inches.
     */
    public TrcPose2D adjustPoseByAlliance(
        Robot.Alliance alliance, boolean isTileUnit, boolean relativePose, TrcPose2D pose)
    {
        return adjustPoseByAlliance(alliance, isTileUnit, relativePose, pose.x, pose.y, pose.angle);
    }   //adjustPoseByAlliance

    /**
     * This method adjusts the given pose in the blue alliance to be the specified alliance.
     *
     * @param alliance specifies the alliance to be converted to.
     * @param isTileUnit specifies true if pose is in tile units, false in inches.
     * @param pose specifies pose in the blue alliance in the specified unit.
     * @return pose adjusted to be in the specified alliance in inches.
     */
    public TrcPose2D adjustPoseByAlliance(Robot.Alliance alliance, boolean isTileUnit, TrcPose2D pose)
    {
        return adjustPoseByAlliance(alliance, isTileUnit, false, pose.x, pose.y, pose.angle);
    }   //adjustPoseByAlliance

    /**
     * This method adjusts the given pose in the blue alliance to be the specified alliance.
     *
     * @param alliance specifies the alliance to be converted to.
     * @param pose specifies pose in the blue alliance in tile unit.
     * @return pose adjusted to be in the specified alliance in inches.
     */
    public TrcPose2D adjustPoseByAlliance(Robot.Alliance alliance, TrcPose2D pose)
    {
        return adjustPoseByAlliance(alliance, false, false, pose.x, pose.y, pose.angle);
    }   //adjustPoseByAlliance

    /**
     * This method adjusts the given array of poses in the blue alliance to be the specified alliance.
     *
     * @param alliance specifies the alliance to be converted to.
     * @param isTileUnit specifies true if pose is in tile units, false in inches.
     * @param relativePose specifies if the pose is a relative pose.
     * @param poses specifies array of poses in the blue alliance in the specified unit.
     * @return poses adjusted to be in the specified alliance in inches.
     */
    public TrcPose2D[] adjustPathByAlliance(
        Robot.Alliance alliance, boolean isTileUnit, boolean relativePose, TrcPose2D... poses)
    {
        return Stream.of(poses)
                     .map(pose -> adjustPoseByAlliance(alliance, isTileUnit, relativePose, pose))
                     .toArray(TrcPose2D[]::new);
    }   //adjustPathByAlliance

    /**
     * This method adjusts the given pose by the given x and y offsets.
     *
     * @param pose specifies the pose that needs adjustment.
     * @param xOffset specifies the x offset.
     * @param yOffset specifies the y offset.
     * @return adjusted pose.
     */
    public TrcPose2D adjustPoseByOffset(TrcPose2D pose, double xOffset, double yOffset)
    {
        return pose.addRelativePose(new TrcPose2D(xOffset, yOffset, 0.0));
    }   //adjustPoseByOffset

    //
    // Field Zone Trigger.
    //

    /**
     * This method enables/disables field zone trigger.
     *
     * @param enabled specifies true to enable field zone trigger, false to disable.
     */
    public void setFieldZoneTriggerEnabled(boolean enabled)
    {
        if (fieldZoneTrigger != null)
        {
            globalTracer.traceInfo(moduleName, "fieldZoneTriggerEnabled=" + enabled);
            if (enabled)
            {
                fieldZoneTrigger.enableTrigger(TrcTrigger.TriggerMode.OnBoth, this::fieldZoneTriggerCallback);
                setTargetHive(fieldZoneTrigger.getGridTriggerInfo());
            }
            else
            {
                fieldZoneTrigger.disableTrigger();
            }
        }
    }   //setFieldGridTriggerEnabled

    /**
     * This method checks if Field Zone Trigger is enabled.
     *
     * @return true if enabled, false if disabled.
     */
    public boolean isFieldZoneTriggerEnabled()
    {
        return fieldZoneTrigger != null && fieldZoneTrigger.isEnabled();
    }   //isFieldZoneTriggerEnabled

    private void setTargetHive(TrcTriggerGridZones.GridTriggerInfo gridTriggerInfo)
    {
        boolean inShootingZone =
            isInShootingZone(gridTriggerInfo.xTriggerInfo.currZone, gridTriggerInfo.yTriggerInfo.currZone);

        if (inShootingZone)
        {
            if (Dashboard.DashboardParams.alliance == Robot.Alliance.Red)
            {
                if (gridTriggerInfo.xTriggerInfo.sensorValue < 0.0)
                {
                    targetHiveCluster = RobotParams.Game.redScoringCluster;
                }
                else
                {
                    targetHiveCluster = RobotParams.Game.redAudienceCluster;
                }

                if (ledIndicator != null)
                {
                    ledIndicator.setShootingZone(LEDIndicator.IN_RED_ZONE);
                }
            }
            else
            {
                if (gridTriggerInfo.xTriggerInfo.sensorValue < 0.0)
                {
                    targetHiveCluster = RobotParams.Game.blueScoringCluster;
                }
                else
                {
                    targetHiveCluster = RobotParams.Game.blueAudienceCluster;
                }

                if (ledIndicator != null)
                {
                    ledIndicator.setShootingZone(LEDIndicator.IN_BLUE_ZONE);
                }
            }
            targetFieldPose = targetHiveCluster.trcPose3d.toTrcPose2D();
        }
        else
        {
            targetHiveCluster = null;
            targetFieldPose = null;

            if (ledIndicator != null)
            {
                ledIndicator.setShootingZone(null);
            }
        }

        globalTracer.traceInfo(
            moduleName, "xTriggerInfo=%s, yTriggerInfo=%s, inShootingZone=%s",
            gridTriggerInfo.xTriggerInfo, gridTriggerInfo.yTriggerInfo, inShootingZone);
    }   //setTargetHive

    /**
     * This method is called when a field zone trigger event occurs.
     *
     * @param context specifies the GridTriggerInfo object.
     * @param canceled specifies true if the trigger was canceled.
     */
    private void fieldZoneTriggerCallback(Object context, boolean canceled)
    {
        if (!canceled)
        {
            setTargetHive((TrcTriggerGridZones.GridTriggerInfo) context);
        }
    }   //fieldZoneTriggerCallback

    /**
     * This method checks the zone map if the given xZone, yZone is a Shooting Zone.
     *
     * @param xZone specifies the x zone index.
     * @param yZone specifies the y zone index.
     * @return true if the zone is a Shooting zone, false otherwise.
    //     */
    private boolean isInShootingZone(int xZone, int yZone)
    {
        boolean isRedAlliance = Dashboard.DashboardParams.alliance == Robot.Alliance.Red;
        boolean[][] zoneMap = isRedAlliance? RobotParams.Game.redZoneMap: RobotParams.Game.blueZoneMap;

        return zoneMap[yZone][xZone];
    }   //isInShootingZone

    /**
     * This method checks the zone map if the robot is currently in a Shooting Zone.
     * @return true if robot is in a Shooting zone, false otherwise.
     */
    public boolean isInShootingZone()
    {
        boolean inShootingZone = false;

        if (isFieldZoneTriggerEnabled())
        {
            TrcTriggerGridZones.GridTriggerInfo gridTriggerInfo = fieldZoneTrigger.getGridTriggerInfo();
            inShootingZone =
                isInShootingZone(gridTriggerInfo.xTriggerInfo.currZone, gridTriggerInfo.yTriggerInfo.currZone);
        }

        return inShootingZone;
    }   //isInShootingZone

    /**
     * This method checks if the robot is in position to shoot a hive.
     * Note: this just check the robot position but the the hive tipped state.
     *
     * @return hive cluster to be shot at.
     */
    public RobotParams.Game.HiveCluster getShootingHive()
    {
        return fieldZoneTrigger != null? targetHiveCluster: null;
    }   //getShootingHive

    /**
     * This method sends the text string to the Driver Station to be spoken using text to speech.
     *
     * @param sentence specifies the sentence to be spoken by the Driver Station.
     */
    public void speak(String sentence)
    {
        opMode.telemetry.speak(sentence);
    }   //speak

}   //class Robot
