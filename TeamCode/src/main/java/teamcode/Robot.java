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
import teamcode.autotasks.TaskAutoPickup;
import teamcode.autotasks.TaskAutoShoot;
import teamcode.indicators.LEDIndicator;
import teamcode.subsystems.DriveBase;
import teamcode.subsystems.FieldZoneTrigger;
import teamcode.subsystems.Intake;
import teamcode.subsystems.Shooter;
import teamcode.vision.Vision;
import teamcode.vision.VisionLocalizer;
import trclib.motor.TrcMotor;
import trclib.motor.TrcServo;
import trclib.pathdrive.TrcPose2D;
import trclib.robotcore.TrcAutoTask;
import trclib.robotcore.TrcCommand;
import trclib.robotcore.TrcDbgTrace;
import trclib.robotcore.TrcEvent;
import trclib.robotcore.TrcRobot;
import trclib.sensor.TrcDigitalInput;
import trclib.subsystem.TrcRollerIntake;
import trclib.subsystem.TrcShooter;
import trclib.subsystem.TrcSubsystem;
import trclib.vision.TrcVisionLocalizer;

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

    // Global objects.
    public final TrcDbgTrace globalTracer = TrcDbgTrace.getGlobalTracer();
    public final FtcOpMode opMode;
    public final FtcDashboard dashboard;
    public static FtcMatchInfo matchInfo = null;    // Initialized by FtcAuto.
    // Robot Drive.
    public DriveBase robotDriveBase;
    public FtcRobotBase.RobotInfo robotInfo;
    public FtcRobotBase robotBase;
    public FieldZoneTrigger fieldZoneTrigger;
    private static TrcPose2D endOfAutoRobotPose = null;
    // Set by startMode. An OpMode stopped during init never starts, so stopMode must not save its pose.
    private boolean modeStarted = false;
    // Sensors and indicators.
    public FtcRobotBattery battery;
    public LEDIndicator ledIndicator;
    // Vision.
    public Vision vision;
    public VisionLocalizer visionLocalizer;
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
            fieldZoneTrigger = new FieldZoneTrigger(this);
        }

        // Create and initialize sensors and indicators.
        battery = RobotParams.Preferences.useBatteryMonitor? new FtcRobotBattery(): null;
        ledIndicator = RobotParams.Preferences.useLED && robotInfo.indicatorsInfo != null?
            new LEDIndicator(robotInfo.indicatorsInfo): null;

        // Create and initialize Vision subsystem.
        if (RobotParams.Preferences.useVision && robotInfo.camInfos != null && robotInfo.camInfos.length > 0)
        {
            vision = new Vision(this);
            if (RobotParams.Preferences.visionLocalizationEnabled && robotBase != null)
            {
                visionLocalizer = new VisionLocalizer(this);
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
                // If the shooter's pan motor is using Melonbotics encoder, it borrows the Intake motor 2's encoder
                // port. Therefore, we must create Intake ahead of Shooter.
                if (RobotParams.Preferences.useIntake)
                {
                    intakeSubsystem = new Intake(this);
                    intake = intakeSubsystem.getIntake();
                }

                if (RobotParams.Preferences.useShooter)
                {
                    shooterSubsystem = new Shooter(this);
                    shooter = shooterSubsystem.getShooter();
                }
                // Create autotasks.
                if (RobotParams.Preferences.useAutoShoot && shooter != null)
                {
                    autoShootTask = new TaskAutoShoot(this);
                }

                if (RobotParams.Preferences.useAutoPickup && intake != null)
                {
                    autoPickupTask = new TaskAutoPickup(this);
                }
            }
        }

        if (runMode != TrcRobot.RunMode.AUTO_MODE)
        {
            if (endOfAutoRobotPose != null)
            {
                // Auto already localized the robot location at start and odometry has been updating robot
                // location. Don't need to do it again, just restore the saved RobotPose at the end of Auto.
                subsystemsInit(runMode, false, false);
                // We had a previous autonomous run that saved the robot position at the end, restore it.
                if (robotBase != null)
                {
                    robotBase.driveBase.setFieldPosition(endOfAutoRobotPose);
                }
                globalTracer.traceInfo(moduleName, "Restore saved RobotPose=" + endOfAutoRobotPose);
            }
            else
            {
                // We are running a standalone TeleOp (without prior autonomous), so we don't know the robot's
                // location. Let's do robot localization.
                subsystemsInit(runMode, true, false);
            }
        }
        // Consume it so it's no longer valid for next run.
        endOfAutoRobotPose = null;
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
     *
     * @param runMode specifies robot running mode (Auto, TeleOp, Test).
     * @param doLocalization specifies true to perform robot localization by vision, false to skip it.
     * @param localizePositionOnly specifies true to localize robot for position only (not heading), false otherwise.
     */
    public void subsystemsInit(TrcRobot.RunMode runMode, boolean doLocalization, boolean localizePositionOnly)
    {
        // Enable odometry for all OpModes. We may need odometry in TeleOp for auto-assist drive.
        // This resets the pose, so it must be done before the robot start position is set.
        if (robotBase != null)
        {
            robotBase.driveBase.setOdometryEnabled(true);
        }
        // Initialize vision for AprilTag clusters which is required by Vision Localization.
        if (vision != null)
        {
            vision.setAprilTagWebcamVisionEnabled(true);
        }
        // FieldZoneTrigger requires robot field position. If we have Vision Localization, do it.
        // If we don't, let's hope the robot knows where it is.
        if (doLocalization && visionLocalizer != null)
        {
            // Auto localizes during init, while the robot may still be carried or adjusted: keep localizing
            // (Continuous, stable poses only) until Start, so the final placement wins. startMode ends it.
            visionLocalizer.setLocalizationMode(
                runMode == TrcRobot.RunMode.AUTO_MODE?
                    TrcVisionLocalizer.LocalizationMode.Continuous: TrcVisionLocalizer.LocalizationMode.OneShot,
                localizePositionOnly);
        }
        // Enable FieldZoneTrigger.
        if (fieldZoneTrigger != null)
        {
            fieldZoneTrigger.setFieldZoneTriggerEnabled(true);
        }
        // Enable HiveTippedTrigger (also requires Vision).
        if (vision != null)
        {
            TrcEvent hiveTippedEvent = new TrcEvent(moduleName + ".hiveTipped");
            vision.enableHiveTippedTrigger(hiveTippedEvent);
        }
        // Initialize pan/tilt positions from the absolute encoders before Target Tracking uses them.
        if (shooterSubsystem != null)
        {
            shooterSubsystem.initAbsoluteEncoders();
//            if (!RobotParams.Preferences.debugTurret)
//            {
//                shooterSubsystem.enableTargetTracking(false, true, true);
//            }
        }
        // Zero calibrate all subsystems only in Auto or if TeleOp is run standalone without prior Auto.
        // There is no reason to zero calibrate again if Auto was run right before TeleOp. endOfAutoRobotPose is only
        // saved by an Auto that started, so TeleOp after an Auto stopped during init (possibly mid zero cal) still
        // zero calibrates. It is consumed at the end of the Robot constructor, after this.
        if (runMode == TrcRobot.RunMode.AUTO_MODE || endOfAutoRobotPose == null)
        {
            zeroCalibrate(null, null);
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
        modeStarted = true;
        // End the pre-match Continuous localization, if any (keeps the last stable pose, or OneShot if none).
        if (visionLocalizer != null)
        {
            visionLocalizer.stopContinuousLocalization();
        }
        if (robotBase != null)
        {
            if (robotBase.ftcImu != null)
            {
                robotBase.ftcImu.setEnabled(true);
                // The following are performance counters, could be disabled for competition if you want.
                // But it might give you some insight if somehow autonomous wasn't performing as expected.
                robotBase.ftcImu.setElapsedTimerEnabled(true);
            }
        }
        // Track the target with tilt (hood) and pan in Autonomous only. The flywheel is tracked too if
        // Preferences.defaultTrackFlywheelOn is true, otherwise the AutoShoot task enables the flywheel.
        if (runMode == TrcRobot.RunMode.AUTO_MODE && shooterSubsystem != null)
        {
            shooterSubsystem.enableTargetTracking(RobotParams.Preferences.defaultTrackFlywheelOn, true, true);
        }
        // Start performance timers.
        TrcDigitalInput.setElapsedTimerEnabled(true);
        TrcMotor.setElapsedTimerEnabled(true);
        TrcServo.setElapsedTimerEnabled(true);
    }   //startMode

    /**
     * This method is call when the robot mode is about to end. It contains code to clean up robot hardware before
     * exiting the robot mode.
     *
     * @param runMode specifies the robot mode it is about to stop, can be used to clean up mode specific hardware.
     */
    public void stopMode(TrcRobot.RunMode runMode)
    {
        // Stop everything.
        cancelAll();
        if (robotBase != null)
        {
            if (runMode == TrcRobot.RunMode.AUTO_MODE)
            {
                if (modeStarted)
                {
                    // Save current robot location at the end of autonomous so subsequent teleop run can restore it.
                    endOfAutoRobotPose = robotBase.driveBase.getFieldPosition();
                    globalTracer.traceInfo(moduleName, "Saved robot pose=" + endOfAutoRobotPose);
                }
                else
                {
                    globalTracer.traceInfo(moduleName, "Auto stopped during init, robot pose not saved.");
                }
            }
            // Disable odometry.
            robotBase.driveBase.setOdometryEnabled(false);
            // Disable gyro task.
            if (robotBase.ftcImu != null)
            {
                robotBase.ftcImu.setEnabled(false);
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
        if (robotBase != null && robotBase.ftcImu != null)
        {
            robotBase.ftcImu.printElapsedTime(globalTracer);
            robotBase.ftcImu.setElapsedTimerEnabled(false);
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
    }   //periodic

    /**
     * This method is called to cancel all pending operations and release the ownership of all subsystems.
     */
    public void cancelAll()
    {
        globalTracer.traceInfo(moduleName, "Cancel all operations.");
        // Cancel commands and auto tasks.
        TrcCommand.cancelAll();
        TrcAutoTask.cancelAllTasks();
        // Cancel subsystems.
        if (robotBase != null) robotBase.cancel();
        TrcSubsystem.cancelAll();
    }   //cancelAll

    /**
     * This method turns the intake and first stage on or off. The last stage is run by the Shooter.
     *
     * @param on specifies true to run the intake and first stage, false to stop them.
     */
    public void setIntakeOn(boolean on)
    {
        if (intake != null)
        {
            if (on)
            {
                intake.setPower(Intake.Params.INTAKE_POWER);
            }
            else
            {
                intake.cancel();
            }
        }
    }   //setIntakeOn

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
     * This method relocalizes the robot by resetting its field pose to a known field position (e.g. an alliance-wall
     * corner). The robot must already be physically at that position.
     *
     * @param bluePose specifies the known robot pose in the blue alliance, adjusted for the current alliance.
     */
    public void relocalizeToPose(TrcPose2D bluePose)
    {
        if (robotBase != null)
        {
            TrcPose2D pose = adjustPoseByAlliance(Dashboard.DashboardParams.alliance, bluePose);
            robotBase.driveBase.setFieldPosition(pose);
            globalTracer.traceInfo(
                moduleName, "Relocalize: alliance=" + Dashboard.DashboardParams.alliance + ", pose=" + pose);
        }
    }   //relocalizeToPose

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
