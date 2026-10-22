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

package teamcode.subsystems;

import ftclib.drivebase.FtcMecanumBase;
import ftclib.drivebase.FtcRobotBase;
import ftclib.drivebase.FtcRobotBase.IndicatorInfo;
import ftclib.drivebase.FtcRobotBase.IndicatorType;
import ftclib.drivebase.FtcSwerveBase;
import ftclib.driverio.FtcDashboard;
import ftclib.motor.FtcMotorActuator;
import ftclib.sensor.GoBildaPinpointDriver;
import ftclib.vision.FtcLimelightVision;
import ftclib.vision.FtcVisionAprilTag;
import teamcode.Dashboard;
import teamcode.Robot;
import teamcode.RobotParams;
import teamcode.indicators.LEDIndicator;
import teamcode.vision.Vision;
import trclib.controller.TrcPidController;
import trclib.dataprocessor.TrcUtil;
import trclib.drivebase.TrcDriveBase;
import trclib.drivebase.TrcDriveBase.MotorIndex;
import trclib.motor.TrcMotor;
import trclib.pathdrive.TrcPose2D;
import trclib.robotcore.TrcEvent;
import trclib.robotcore.TrcRobot;
import trclib.robotcore.TrcTaskMgr;
import trclib.sensor.TrcTrigger;
import trclib.sensor.TrcTriggerGridZones;
import trclib.subsystem.TrcSubsystem;
import trclib.vision.TrcVisionRelocalize;

/**
 * This class creates the appropriate Robot Drive Base according to the specified robot type.
 */
public class DriveBase extends TrcSubsystem<DriveBase.Action>
{
    public static final String SUBSYSTEM_NAME = "DriveBase";
    private static final boolean NEED_ZERO_CAL = false;

    public enum Action
    {
        ToggleDriveMode,
        ToggleGyroAssist
    }   //enum Action

    /**
     * When the season starts, the competition robot may not be ready for programmers. It's crucial to save time by
     * developing code on robots of previous seasons. By adding previous robots to the list of RobotType, one can
     * easily switch the code to handle different robots.
     */
    public enum RobotType
    {
        BioBuzzRobot,
        DecodeRobot,
        // This is useful for developing Vision code where all you need is a Robot Controller and camera.
        VisionOnly
    }   //enum RobotType

    public enum LocalizationMode
    {
        Disabled,
        OneShot,
        Continuous
    }   //enum LocalizationMode

    /**
     * This class contains the 2027 BioBuzz Drive Base Parameters.
     */
    public static class BioBuzzRobotInfo extends FtcRobotBase.RobotInfo
    {
        public static final double ROBOT_LENGTH = 18.0;
        public static final double ROBOT_WIDTH = 17.5;

        // TODO: Need tuning
        private static final TrcPidController.PidCoefficients xDrivePidCoeffs =
            new TrcPidController.PidCoefficients(0.06, 0.0, 0.0001, 0.0, 0.0);
        // TODO: Need tuning
        private static final TrcPidController.PidCoefficients yDrivePidCoeffs =
            new TrcPidController.PidCoefficients(0.025, 0.02, 0.003, 0.0, 5.0);
        // TODO: Need tuning
        private static final TrcPidController.PidCoefficients turnPidCoeffs =
            new TrcPidController.PidCoefficients(0.04, 0.0, 0.002, 0.0, 0.0);
        // TODO: Need tuning
        private static final TrcPidController.PidCoefficients velPidCoeffs =
            new TrcPidController.PidCoefficients(0.0, 0.0, 0.0, 0.0, 0.0);

        public static TrcDriveBase.BaseParams baseParams = new TrcDriveBase.BaseParams()
            .setPidTolerances(2.0, 2.0)
            .setXPidParams(xDrivePidCoeffs, 1.0)
            .setYPidParams(yDrivePidCoeffs, 1.0)
            .setTurnPidParams(turnPidCoeffs, 0.5)
            .setVelocityPidParams(velPidCoeffs);

        public BioBuzzRobotInfo()
        {
            this.setBaseParams(baseParams)
                .setRobotInfo(ROBOT_LENGTH, ROBOT_WIDTH, 384.0*TrcUtil.INCHES_PER_MM, 312.0*TrcUtil.INCHES_PER_MM)
                .setDriveMotorInfo(
                    FtcMotorActuator.MotorType.DcMotor,
                    new String[] {"flDriveMotor", "frDriveMotor", "blDriveMotor", "brDriveMotor"},
                    new boolean[] {true, false, true, false})
                .setPinpointOdometry(
                    "pinpointOdo", -24.0*2, -24.0 * 6.5, GoBildaPinpointDriver.GoBildaOdometryPods.goBILDA_4_BAR_POD,
                    true, true, -180.0, 180.0)
                .setPidStallDetectionEnabled(true)
                .setPidDriveParams(false)
                .setPurePursuitDriveParams(6.0, true, false)
                .setVisionInfo(Vision.aprilTagWebcamInfo, null, Vision.limelightInfo)
                .setIndicators(
                    new IndicatorInfo(IndicatorType.GoBildaPrism, LEDIndicator.STATUS_LED_NAME),
                    new IndicatorInfo(IndicatorType.GoBildaIndicatorLight, LEDIndicator.INTAKE_LED_NAME),
                    new IndicatorInfo(IndicatorType.GoBildaIndicatorLight, LEDIndicator.SHOOTER_LED_NAME));
        }   //BioBuzzRobotInfo
    }   //class BioBuzzRobotInfo

    /**
     * This class contains the 2026 Decode Drive Base Parameters.
     */
    public static class DecodeRobotInfo extends FtcRobotBase.RobotInfo
    {
        public static final double ROBOT_LENGTH = 17.5;
        public static final double ROBOT_WIDTH = 15.5;

//        private static final double DRIVE_MOTOR_MAX_VEL = 2500.0;
//        private static final double DRIVE_MOTOR_VEL_PID_TOLERANCE = 10.0;

        private static final TrcPidController.PidCoefficients driveMotorVelPidCoeffs =
            new TrcPidController.PidCoefficients(0.0001, 0.0, 0.0, 0.5);
        private static final TrcPidController.PidCoefficients xDrivePidCoeffs =
            new TrcPidController.PidCoefficients(0.06, 0.0, 0.0001, 0.0, 0.0);
        private static final TrcPidController.PidCoefficients yDrivePidCoeffs =
            new TrcPidController.PidCoefficients(0.025, 0.02, 0.003, 0.0, 5.0);
        private static final TrcPidController.PidCoefficients turnPidCoeffs =
            new TrcPidController.PidCoefficients(0.04, 0.0, 0.002, 0.0, 0.0);
        private static final TrcPidController.PidCoefficients velPidCoeffs =
            new TrcPidController.PidCoefficients(0.0, 0.0, 0.0, 0.0, 0.0);

        public static TrcDriveBase.BaseParams baseParams = new TrcDriveBase.BaseParams()
//            .setDriveMotorVelocityControl(
//                DRIVE_MOTOR_MAX_VEL, driveMotorVelPidCoeffs, DRIVE_MOTOR_VEL_PID_TOLERANCE, true)
            .setPidTolerances(2.0, 2.0)
            .setXPidParams(xDrivePidCoeffs, 1.0)
            .setYPidParams(yDrivePidCoeffs, 1.0)
            .setTurnPidParams(turnPidCoeffs, 0.5)
            .setVelocityPidParams(velPidCoeffs);
//            .setDriveCharacteristics(80.0, 10000.0, 10000.0, 80.0);

        public DecodeRobotInfo()
        {
            this.setBaseParams(baseParams)
                .setRobotInfo(ROBOT_LENGTH, ROBOT_WIDTH, 336.0*TrcUtil.INCHES_PER_MM, 336.0*TrcUtil.INCHES_PER_MM)
                .setDriveMotorInfo(
                    FtcMotorActuator.MotorType.DcMotor,
                    new String[] {"flDriveMotor", "frDriveMotor", "blDriveMotor", "brDriveMotor"},
                    new boolean[] {true, false, true, false})
                .setPinpointOdometry(
                    "pinpointOdo", 0.0, -24.0 * 8, GoBildaPinpointDriver.GoBildaOdometryPods.goBILDA_4_BAR_POD,
                    true, true, -180.0, 180.0)
                .setPidStallDetectionEnabled(true)
                .setPidDriveParams(false)
                .setPurePursuitDriveParams(6.0, true, false)
                .setVisionInfo(Vision.aprilTagWebcamInfo, null, Vision.limelightInfo)
                .setIndicators(
                    new IndicatorInfo(IndicatorType.RevBlinkin, LEDIndicator.STATUS_LED_NAME),
                    new IndicatorInfo(IndicatorType.GoBildaIndicatorLight, LEDIndicator.INTAKE_LED_NAME),
                    new IndicatorInfo(IndicatorType.GoBildaIndicatorLight, LEDIndicator.SHOOTER_LED_NAME));
        }   //DecodeRobotInfo
    }   //class DecodeRobotInfo

    /**
     * This class contains the VisionOnly Parameters. This is for tuning vision with only the Control Hub and no
     * robot.
     */
    public static class VisionOnlyInfo extends FtcRobotBase.RobotInfo
    {
        public VisionOnlyInfo()
        {
            this.setVisionInfo(Vision.aprilTagWebcamInfo, Vision.limelightInfo);
        }   //VisionOnlyInfo
    }   //class VisionOnlyInfo

    private final Robot robot;
    private final FtcDashboard dashboard;
    private final FtcRobotBase.RobotInfo robotInfo;
    private final FtcRobotBase robotBase;
    //
    // Localization.
    //
    private LocalizationMode localizationMode = LocalizationMode.Disabled;
    private TrcVisionRelocalize trcVisionRelocalize = null;
    private TrcTaskMgr.TaskObject localizationTaskObj = null;
    //
    // FieldZoneTrigger support.
    //
    private final TrcTriggerGridZones fieldZoneTrigger;

    /**
     * Constructor: Creates an instance of the object.
     *
     * @param robot specifies the robot object to access other subsystems if necessary.
     */
    public DriveBase(Robot robot)
    {
        super(SUBSYSTEM_NAME, NEED_ZERO_CAL);

        this.robot = robot;
        dashboard = FtcDashboard.getInstance();
        switch (RobotParams.Preferences.robotType)
        {
            case BioBuzzRobot:
                robotInfo = new BioBuzzRobotInfo();
                robotBase = RobotParams.Preferences.useDriveBase? new FtcMecanumBase(robotInfo): null;
                break;

            case DecodeRobot:
                robotInfo = new DecodeRobotInfo();
                robotBase = RobotParams.Preferences.useDriveBase? new FtcMecanumBase(robotInfo): null;
                break;

            case VisionOnly:
                robotInfo = new VisionOnlyInfo();
                robotBase = null;
                break;

            default:
                robotInfo = null;
                robotBase = null;
                break;
        }

        if (robotBase != null)
        {
            robot.globalTracer.traceInfo(instanceName, "Creating FieldZoneTrigger.");
            fieldZoneTrigger =
                new TrcTriggerGridZones(
                    instanceName + ".fieldZoneTrigger",
                    ()->robotBase.driveBase.getXPosition(), ()->robotBase.driveBase.getYPosition(),
                    RobotParams.Game.fieldXThresholdPoints, RobotParams.Game.fieldYThresholdPoints);
        }
        else
        {
            fieldZoneTrigger = null;
        }
    }   //DriveBase

    /**
     * This method returns the created RobotInfo object.
     *
     * @return created robot info.
     */
    public FtcRobotBase.RobotInfo getRobotInfo()
    {
        return robotInfo;
    }   //getRobotInfo

    /**
     * This method returns the created RobotBase object.
     *
     * @return created robot drive.
     */
    public FtcRobotBase getRobotBase()
    {
        return robotBase;
    }   //getRobotBase

    /**
     * This method sets the drive orientation mode and updates the LED to indicate so.
     *
     * @param orientation specifies the drive orientation (FIELD, ROBOT, INVERTED).
     */
    public void setDriveOrientation(TrcDriveBase.DriveOrientation orientation)
    {
        if (robotBase != null)
        {
            robot.globalTracer.traceInfo(instanceName, "driveOrientation=" + orientation);
            robotBase.driveBase.setDriveOrientation(orientation, false);

            if (orientation == TrcDriveBase.DriveOrientation.Field)
            {
                robot.robotBase.driveBase.setFieldForwardHeading(
                    Dashboard.DashboardParams.alliance == Robot.Alliance.Red? 0.0: 180.0);
            }

            if (robot.ledIndicator != null)
            {
                robot.ledIndicator.setDriveOrientation(orientation);
            }
        }
    }   //setDriveOrientation

    //
    // Localization.
    //

    /**
     * This method creates the Vision Localizer.
     */
    public void createVisionLocalizer()
    {
        if (RobotParams.Preferences.visionLocalizationEnabled && robotBase != null && robot.vision != null)
        {
            trcVisionRelocalize = new TrcVisionRelocalize(100);
            localizationTaskObj = TrcTaskMgr.createTask(instanceName + ".localization", this::localizationTask);
        }
    }   //createVisionLocalizer

    /**
     * This method sets the localization mode.
     *
     * @param localizationMode specifies the localization mode.
     */
    public void setLocalizationMode(LocalizationMode localizationMode)
    {
        if (trcVisionRelocalize != null)
        {
            robot.globalTracer.traceInfo(instanceName, "setLocalizationMode to " + localizationMode);
            this.localizationMode = localizationMode;
            if (localizationMode == LocalizationMode.Disabled)
            {
                localizationTaskObj.unregisterTask();
            }
            else
            {
                localizationTaskObj.registerTask(TrcTaskMgr.TaskType.PRE_PERIODIC_TASK);
            }
        }
        else
        {
            robot.globalTracer.traceInfo(instanceName, "Localization is not enabled.");
            this.localizationMode = LocalizationMode.Disabled;
        }
    }   //setRelocalizationMode

    /**
     * This method localizes the robot using vision. This method assumes vision and localization is enabled.
     *
     * @return true if vision sees AprilTag and localizes successfully, false otherwise.
     */
    private boolean localizeRobot()
    {
        TrcPose2D robotPose = robotBase.driveBase.getFieldPosition();
        double currTimestampSec = System.nanoTime()/1_000_000_000.0;
        trcVisionRelocalize.addTimedPose(currTimestampSec, robotPose);

        String visionId = null;
        TrcPose2D visionPose = null;
        double visionTimestampSec = 0.0;
        if (robot.vision.isAprilTagWebcamVisionEnabled())
        {
            FtcVisionAprilTag.TargetInfo aprilTagInfo = robot.vision.getWebcamDetectedCluster(null, null, null);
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

        if (visionPose != null)
        {
            TrcPose2D robotVel = robotBase.driveBase.getRobotVelocity();
            TrcPose2D relocalizedPose =
                Math.hypot(robotVel.x, robotVel.y) > 0.01 || Math.abs(robotVel.angle) > 1.0?
                    trcVisionRelocalize.getRelocalizedPose(visionTimestampSec, visionPose, robotPose):
                    visionPose;

            robotBase.driveBase.setFieldPosition(relocalizedPose);
            robot.globalTracer.traceInfo(
                instanceName,
                "VisionRelocalize: currTime=%.3f, Relocalize %s->%s, VisionPose[%s](time=%.3f, pose=%s)",
                currTimestampSec, robotPose, relocalizedPose, visionId, visionTimestampSec, visionPose);
            return true;
        }

        return false;
    }   //localizeRobot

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
        // If localization mode is not disabled, we already checked vision is enabled, and we have
        // trcVisionRelocalize created.
        if (localizationMode != LocalizationMode.Disabled)
        {
            if (localizeRobot() && localizationMode == LocalizationMode.OneShot)
            {
                // We are doing one-shot localization. It's done, turn it off.
                localizationMode = LocalizationMode.Disabled;
            }
        }
    }   //localizationTask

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
            robot.globalTracer.traceInfo(instanceName, "setFieldZoneTriggerEnabled = " + enabled);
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

    /**
     * This method updates the Target Hive according to the robot's location (gridTriggerInfo).
     *
     * @param gridTriggerInfo specifies the gridTriggerInfo.
     */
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
                    robot.targetHiveCluster = RobotParams.Game.redScoringCluster;
                }
                else
                {
                    robot.targetHiveCluster = RobotParams.Game.redAudienceCluster;
                }

                if (robot.ledIndicator != null)
                {
                    robot.ledIndicator.setShootingZone(LEDIndicator.IN_RED_ZONE);
                }
            }
            else
            {
                if (gridTriggerInfo.xTriggerInfo.sensorValue < 0.0)
                {
                    robot.targetHiveCluster = RobotParams.Game.blueScoringCluster;
                }
                else
                {
                    robot.targetHiveCluster = RobotParams.Game.blueAudienceCluster;
                }

                if (robot.ledIndicator != null)
                {
                    robot.ledIndicator.setShootingZone(LEDIndicator.IN_BLUE_ZONE);
                }
            }
            robot.targetFieldPose = robot.targetHiveCluster.trcPose3d.toTrcPose2D();
        }
        else
        {
            robot.targetHiveCluster = null;
            robot.targetFieldPose = null;

            if (robot.ledIndicator != null)
            {
                robot.ledIndicator.setShootingZone(null);
            }
        }

        robot.globalTracer.traceInfo(
            instanceName, "xTriggerInfo=%s, yTriggerInfo=%s, inShootingZone=%s",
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

    //
    // Implements TrcSubsystem abstract methods.
    //

    /**
     * This method cancels any pending operations.
     */
    @Override
    public void cancel()
    {
        if (robotBase != null)
        {
            robotBase.cancel();
        }
    }   //cancel

    /**
     * This method starts zero calibrate of the subsystem.
     *
     * @param owner specifies the owner ID to check if the caller has ownership of the motor.
     * @param completionEvent specifies the event to signal when the zero calibration is done,
     *        can be null if not provided.
     */
    @Override
    public void zeroCalibrate(String owner, TrcEvent completionEvent)
    {
        // DriveBase does not need zero calibration.
    }   //zeroCalibrate

    /**
     * This method resets the subsystem state. Typically, this is used to retract the subsystem for turtle mode.
     */
    @Override
    public void resetState()
    {
        // DriveBase does not support resetState.
    }   //resetState

    /**
     * This method is called when gamepad analog control is operated on the subsystem.
     *
     * @param altFunc specifies true if the gamepad AltFunc button is pressed, false otherwise.
     * @param inputs specifies an array of analog values.
     */
    @Override
    public void subsystemControl(boolean altFunc, double... inputs)
    {
        if (robotBase.driveBase.supportsHolonomicDrive())
        {
            robotBase.driveBase.holonomicDrive(
                null, inputs[0], inputs[1], inputs[2], robotBase.driveBase.getDriveGyroAngle());
        }
        else
        {
            robotBase.driveBase.arcadeDrive(inputs[1], inputs[2]);
        }

        if (dashboard.isDashboardUpdateEnabled() && RobotParams.Preferences.showDriveBaseStatus)
        {
            dashboard.displayPrintf(
                14, "RobotDrive: Power=(x=%.2f,y=%.2f,rot=%.2f),Mode:%s",
                inputs[0], inputs[1], inputs[2], robotBase.driveBase.getDriveOrientation());
        }
    }   //subsystemControl

    /**
     * This method is called to perform the subsystem action.
     *
     * @param action specifies the subsystem action to perform.
     * @param context specifies the context object for the action (not used).
     */
    @Override
    public void subsystemAction(Action action, Object context)
    {
        switch (action)
        {
            case ToggleDriveMode:
                if (robotBase.driveBase.supportsHolonomicDrive())
                {
                    if (robotBase.driveBase.getDriveOrientation() != TrcDriveBase.DriveOrientation.Field)
                    {
                        setDriveOrientation(TrcDriveBase.DriveOrientation.Field);
                        robot.globalTracer.traceInfo(instanceName, ">>>>> Enabling FIELD mode.");
                    }
                    else
                    {
                        setDriveOrientation(TrcDriveBase.DriveOrientation.Robot);
                        robot.globalTracer.traceInfo(instanceName, ">>>>> Enabling ROBOT mode.");
                    }
                }
                break;

            case ToggleGyroAssist:
                if (robotBase.driveBase.isGyroAssistEnabled())
                {
                    robotBase.driveBase.setGyroAssistEnabled(null);
                    robot.globalTracer.traceInfo(instanceName, ">>>>> Disabling GyroAssist.");
                }
                else
                {
                    robotBase.driveBase.setGyroAssistEnabled(robotBase.purePursuitDrive.getTurnPidCtrl());
                    robot.globalTracer.traceInfo(instanceName, ">>>>> Enabling GyroAssist.");
                }
                break;

            default:
                break;
        }
    }   //subsystemAction

    /**
     * This method is called to perform the subsystem tune action.
     *
     * @param action specifies the subsystem tune action to perform.
     * @param tuneSubsystemName specifies the subsystem object to tune.
     */
    @Override
    public void tuneSubsystem(TuneAction action, String tuneSubsystemName)
    {
        // DriveBase doesn't support tuning.
    }   //tuneSubsystem

    /**
     * This method publishes the NetworkTable entries for the subsystem to the Dashboard.
     */
    @Override
    public void publishToDashboard()
    {
        // Not applicable for FTC.
    }   //publishToDashboard

    /**
     * This method update the dashboard with the subsystem status.
     *
     * @param lineNum specifies the starting line number to print the subsystem status.
     * @param slowLoop specifies true if this is a slow loop, false otherwise.
     * @return updated line number for the next subsystem to print.
     */
    @Override
    public int updateStatus(int lineNum, boolean slowLoop)
    {
        if (robotBase == null)
        {
            return lineNum;
        }

        if (slowLoop && RobotParams.Preferences.showDriveBaseStatus)
        {
            dashboard.displayPrintf(lineNum++, "Robot: %s", robotBase.driveBase.getFieldPosition());
            dashboard.displayPrintf(
                lineNum++, "DriveEnc: fl=%.0f,fr=%.0f,bl=%.0f,br=%.0f",
                robotBase.driveMotors[MotorIndex.FrontLeft.value].getPosition(),
                robotBase.driveMotors[MotorIndex.FrontRight.value].getPosition(),
                robotBase.driveMotors[MotorIndex.BackLeft.value].getPosition(),
                robotBase.driveMotors[MotorIndex.BackRight.value].getPosition());

            if (robotBase instanceof FtcSwerveBase)
            {
                FtcSwerveBase swerveDrive = (FtcSwerveBase) robotBase;
                dashboard.displayPrintf(
                    lineNum++, "SteerEnc: fl=%.2f, fr=%.2f, bl=%.2f, br=%.2f",
                    swerveDrive.steerEncoders[MotorIndex.FrontLeft.value].getScaledPosition(),
                    swerveDrive.steerEncoders[MotorIndex.FrontRight.value].getScaledPosition(),
                    swerveDrive.steerEncoders[MotorIndex.BackLeft.value].getScaledPosition(),
                    swerveDrive.steerEncoders[MotorIndex.BackRight.value].getScaledPosition());
                dashboard.displayPrintf(
                    lineNum++, "SteerRaw: fl=%.2f, fr=%.2f, bl=%.2f, br=%.2f",
                    swerveDrive.steerEncoders[MotorIndex.FrontLeft.value].getRawPosition(),
                    swerveDrive.steerEncoders[MotorIndex.FrontRight.value].getRawPosition(),
                    swerveDrive.steerEncoders[MotorIndex.BackLeft.value].getRawPosition(),
                    swerveDrive.steerEncoders[MotorIndex.BackRight.value].getRawPosition());
            }

            if (robotBase.gyro != null)
            {
                dashboard.displayPrintf(
                    lineNum++, "Gyro(x,y,z): Heading=(%.1f,%.1f,%.1f), Rate=(%.3f,%.3f,%.3f)",
                    robotBase.gyro.getXHeading().value, robotBase.gyro.getYHeading().value,
                    robotBase.gyro.getZHeading().value, robotBase.gyro.getXRotationRate().value,
                    robotBase.gyro.getYRotationRate().value,
                    robotBase.gyro.getZRotationRate().value);
            }

            if (RobotParams.Preferences.showPidDrive)
            {
                TrcPidController xPidCtrl = robotBase.pidDrive.getXPidCtrl();
                if (xPidCtrl != null)
                {
                    xPidCtrl.displayPidInfo(lineNum);
                    lineNum += 2;
                }
                robotBase.pidDrive.getYPidCtrl().displayPidInfo(lineNum);
                lineNum += 2;
                robotBase.pidDrive.getTurnPidCtrl().displayPidInfo(lineNum);
                lineNum += 2;
            }
        }

        if (RobotParams.Preferences.showDriveBaseGraph)
        {
            for (TrcMotor motor : robotBase.driveMotors)
            {
                dashboard.putNumber(motor.getName() + ".Velocity", motor.getVelocity());
                dashboard.putNumber(motor.getName() + ".TargetVel", motor.getPidTarget());
            }
            dashboard.putNumber("DriveMotorMaxVel", robotInfo.baseParams.driveMotorMaxVelocity);
            dashboard.putNumber("DriveMotorMinVel", 0.0);

            if (robotBase instanceof FtcSwerveBase)
            {
                FtcSwerveBase swerveDrive = (FtcSwerveBase) robotBase;
                for (TrcMotor motor : swerveDrive.steerMotors)
                {
                    dashboard.putNumber(motor.getName() + ".Angle", motor.getPosition()%360.0);
                    dashboard.putNumber(motor.getName() + ".TargetAngle", motor.getPidTarget()%360.0);
                }
                dashboard.putNumber("SteerMinAngle", 0.0);
                dashboard.putNumber("SteerMaxAngle", 360.0);
            }
        }

        return lineNum;
    }   //updateStatus

    /**
     * This method is called to update subsystem parameter to the Dashboard.
     *
     * @param subsystemName specifies the name of the subsystem to be updated.
     */
    @Override
    public void updateParamsToDashboard(String subsystemName)
    {
        // DriveBase doesn't support tuning.
    }   //updateParamsToDashboard

    /**
     * This method is called to update subsystem parameters from the Dashboard.
     *
     * @param subsystemName specifies the name of the subsystem to be updated.
     */
    @Override
    public void updateParamsFromDashboard(String subsystemName)
    {
    }   //updateParamsFromDashboard

}   //class DriveBase
