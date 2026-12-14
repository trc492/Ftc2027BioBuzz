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

import com.qualcomm.hardware.gobilda.GoBildaPinpointDriver;
import com.qualcomm.hardware.rev.RevHubOrientationOnRobot;

import ftclib.drivebase.FtcMecanumBase;
import ftclib.drivebase.FtcRobotBase;
import ftclib.drivebase.FtcRobotBase.IndicatorInfo;
import ftclib.drivebase.FtcRobotBase.IndicatorType;
import ftclib.drivebase.FtcSwerveBase;
import ftclib.driverio.FtcDashboard;
import ftclib.motor.FtcMotorActuator;
import ftclib.sensor.FtcPinpointOdometry;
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
import trclib.robotcore.TrcEvent;
import trclib.subsystem.TrcSubsystem;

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
        ToggleGyroAssist,
        SetSlowDrive,
        ResetSwerveSteering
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

    /**
     * This class contains the 2027 BioBuzz Drive Base Parameters.
     */
    public static class BioBuzzRobotInfo extends FtcRobotBase.RobotInfo
    {
        public static final double ROBOT_LENGTH = 18.0;
        public static final double ROBOT_WIDTH = 17.5;

        private static final TrcPidController.PidCoefficients xDrivePidCoeffs =
            new TrcPidController.PidCoefficients(0.06, 0.0, 0.0001, 0.0, 0.0);
        private static final TrcPidController.PidCoefficients yDrivePidCoeffs =
            new TrcPidController.PidCoefficients(0.025, 0.02, 0.003, 0.0, 5.0);
        private static final TrcPidController.PidCoefficients turnPidCoeffs =
            new TrcPidController.PidCoefficients(0.04, 0.0, 0.002, 0.0, 0.0);
        private static final TrcPidController.PidCoefficients pathVelPidCoeffs =
            new TrcPidController.PidCoefficients(0.0, 0.0, 0.0, 0.0, 0.0);

        public static TrcDriveBase.BaseParams baseParams = new TrcDriveBase.BaseParams()
            .setPidTolerances(2.0, 2.0)
            .setXPidParams(xDrivePidCoeffs, 1.0)
            .setYPidParams(yDrivePidCoeffs, 1.0)
            .setTurnPidParams(turnPidCoeffs, 0.5)
            .setPathVelocityPidParams(pathVelPidCoeffs);

        public BioBuzzRobotInfo()
        {
            this.setBaseParams(baseParams)
                .setRobotInfo(ROBOT_WIDTH, ROBOT_LENGTH, 390.0*TrcUtil.INCHES_PER_MM, 312.0*TrcUtil.INCHES_PER_MM)
                .setDriveMotorInfo(
                    FtcMotorActuator.MotorType.DcMotor,
                    new String[] {"flDriveMotor", "frDriveMotor", "blDriveMotor", "brDriveMotor"},
                    new boolean[] {true, false, true, false})
                .setIMUInfo(
                    "imu",
                    RevHubOrientationOnRobot.LogoFacingDirection.LEFT,
                    RevHubOrientationOnRobot.UsbFacingDirection.DOWN,
                    false)
                .setPinpointOdometry(
                    "pinpointOdo", -24.0*2, -24.0*6.5 - 20.6,   //offsets from robot (sizing box) center in mm
                    GoBildaPinpointDriver.GoBildaOdometryPods.goBILDA_4_BAR_POD, true, true, -180.0, 180.0)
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
        private static final TrcPidController.PidCoefficients pathVelPidCoeffs =
            new TrcPidController.PidCoefficients(0.0, 0.0, 0.0, 0.0, 0.0);

        public static TrcDriveBase.BaseParams baseParams = new TrcDriveBase.BaseParams()
//            .setDriveMotorVelocityControl(
//                DRIVE_MOTOR_MAX_VEL, driveMotorVelPidCoeffs, DRIVE_MOTOR_VEL_PID_TOLERANCE, true)
            .setPidTolerances(2.0, 2.0)
            .setXPidParams(xDrivePidCoeffs, 1.0)
            .setYPidParams(yDrivePidCoeffs, 1.0)
            .setTurnPidParams(turnPidCoeffs, 0.5)
            .setPathVelocityPidParams(pathVelPidCoeffs);
//            .setDriveCharacteristics(80.0, 10000.0, 10000.0, 80.0);

        public DecodeRobotInfo()
        {
            this.setBaseParams(baseParams)
                .setRobotInfo(ROBOT_WIDTH, ROBOT_LENGTH, 336.0*TrcUtil.INCHES_PER_MM, 336.0*TrcUtil.INCHES_PER_MM)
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
    private boolean slowDrive = false;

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

        if (robotBase != null && RobotParams.Preferences.usePinpointHeadingCheck && robotInfo.imuName != null &&
            robotInfo.absoluteOdometry instanceof FtcPinpointOdometry)
        {
            // Check the Pinpoint heading against the Control Hub IMU (see FtcPinpointOdometry.enableHeadingCheck).
            ((FtcPinpointOdometry) robotInfo.absoluteOdometry).enableHeadingCheck(
                robotInfo.imuName, robotInfo.hubLogoDirection, robotInfo.hubUsbDirection,
                RobotParams.Preferences.correctPinpointHeading);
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
     * @param inputs specifies the unscaled x, y and rotation powers (e.g. from FtcGamepad.getDriveInputs). They are
     *        scaled by the Dashboard normal or slow scales according to the slow drive mode (see SetSlowDrive).
     */
    @Override
    public void subsystemControl(boolean altFunc, double... inputs)
    {
        double driveScale, turnScale;

        if (slowDrive)
        {
            driveScale = Dashboard.SubsystemDrivebase.driveSlowScale;
            turnScale = Dashboard.SubsystemDrivebase.turnSlowScale;
        }
        else
        {
            driveScale = Dashboard.SubsystemDrivebase.driveNormalScale;
            turnScale = Dashboard.SubsystemDrivebase.turnNormalScale;
        }
        double xPower = inputs[0]*driveScale;
        double yPower = inputs[1]*driveScale;
        double turnPower = inputs[2]*turnScale;

        if (robotBase.driveBase.supportsHolonomicDrive())
        {
            robotBase.driveBase.holonomicDrive(
                null, xPower, yPower, turnPower, robotBase.driveBase.getDriveGyroAngle());
        }
        else
        {
            robotBase.driveBase.arcadeDrive(yPower, turnPower);
        }

        if (dashboard.isDashboardUpdateEnabled() && RobotParams.Preferences.showDriveBaseStatus)
        {
            dashboard.displayPrintf(
                14, "RobotDrive: Power=(x=%.2f,y=%.2f,rot=%.2f),Mode:%s",
                xPower, yPower, turnPower, robotBase.driveBase.getDriveOrientation());
        }
    }   //subsystemControl

    /**
     * This method is called to perform the subsystem action.
     *
     * @param action specifies the subsystem action to perform.
     * @param context specifies the context object for the action: Boolean true/false to turn slow drive on/off for
     *        SetSlowDrive, not used by the other actions.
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

            case SetSlowDrive:
                slowDrive = (Boolean) context;
                robot.globalTracer.traceInfo(instanceName, ">>>>> DrivePower " + (slowDrive? "slow.": "normal."));
                break;

            case ResetSwerveSteering:
                // Point all swerve wheels forward. Does nothing if the drive base is not a Swerve Drive.
                if (robotBase instanceof FtcSwerveBase)
                {
                    robot.globalTracer.traceInfo(instanceName, ">>>>> Set SteerAngle to zero.");
                    ((FtcSwerveBase) robotBase).setSteerAngle(0.0, false, false);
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

            if (robotBase.ftcImu != null)
            {
                dashboard.displayPrintf(
                    lineNum++, "Imu(x,y,z): Heading=(%.1f,%.1f,%.1f), Rate=(%.3f,%.3f,%.3f)",
                    robotBase.ftcImu.getXHeading().value, robotBase.ftcImu.getYHeading().value,
                    robotBase.ftcImu.getZHeading().value, robotBase.ftcImu.getXRotationRate().value,
                    robotBase.ftcImu.getYRotationRate().value,
                    robotBase.ftcImu.getZRotationRate().value);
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
            if (robotBase.driveBase.isDriveVelocityControlEnabled())
            {
                // Wheel velocity graph: only meaningful when the drive base commands wheel velocities.
                for (TrcMotor motor : robotBase.driveMotors)
                {
                    dashboard.putNumber(motor.getName() + ".Velocity", motor.getVelocity());
                    dashboard.putNumber(motor.getName() + ".TargetVel", motor.getPidTarget());
                }
                dashboard.putNumber(
                    "DriveMotorMaxVel", robotBase.driveBase.getDriveVelocityParams().maxWheelVelocity);
                dashboard.putNumber("DriveMotorMinVel", 0.0);
            }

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
