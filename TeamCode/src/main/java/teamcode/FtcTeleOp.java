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

import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import java.util.Locale;

import ftclib.drivebase.FtcSwerveBase;
import ftclib.driverio.FtcGamepad;
import ftclib.robotcore.FtcOpMode;
import teamcode.indicators.RumbleIndicator;
import teamcode.subsystems.DriveBase;
import teamcode.subsystems.Intake;
import teamcode.subsystems.Shooter;
import teamcode.vision.VisionLocalizer;
import trclib.robotcore.TrcDbgTrace;
import trclib.robotcore.TrcRobot;
import trclib.timer.TrcTimer;

/**
 * This class contains the TeleOp Mode program.
 */
@TeleOp(name="FtcTeleOp", group="Ftc3543")
public class FtcTeleOp extends FtcOpMode
{
    private final String moduleName = getClass().getSimpleName();
    protected static final boolean traceButtonEvents = true;
    private static final double TRIGGER_THRESHOLD = 0.5;

    protected Robot robot;
    protected FtcGamepad driverGamepad;
    protected FtcGamepad operatorGamepad;
    protected RumbleIndicator driverRumble;
    protected RumbleIndicator operatorRumble;
    private double drivePowerScale;
    private double turnPowerScale;
    protected boolean driverAltFunc = false;
    // True if the intake trigger started the transfer, so releasing it won't stop a transfer started by a shoot.
    private boolean intakeTransferOn = false;
    protected boolean operatorAltFunc = false;
    protected boolean controlsEnabled = false;

    //
    // Implements FtcOpMode abstract method.
    //

    /**
     * This method is called to initialize the robot. In FTC, this is called when the "Init" button on the Driver
     * Station is pressed.
     */
    @Override
    public void robotInit()
    {
        // Create and initialize robot object.
        robot = new Robot(TrcRobot.getRunMode());
        // Open trace log.
        if (RobotParams.Preferences.useTraceLog)
        {
            String filePrefix = Robot.matchInfo != null?
                String.format(Locale.US, "%s%02d_TeleOp", Robot.matchInfo.matchType, Robot.matchInfo.matchNumber):
                "Standalone_TeleOp";
            TrcDbgTrace.openTraceLog(RobotParams.Robot.logFolderPath, filePrefix);
        }
        // Create and initialize Gamepads.
        driverGamepad = new FtcGamepad("DriverGamepad", gamepad1);
        driverGamepad.setLeftStickInverted(false, true);
        driverGamepad.setRightStickInverted(false, true);
        driverGamepad.setTriggerThresholds(TRIGGER_THRESHOLD, TRIGGER_THRESHOLD);

        operatorGamepad = new FtcGamepad("OperatorGamepad", gamepad2);
        operatorGamepad.setLeftStickInverted(false, true);
        operatorGamepad.setRightStickInverted(false, true);

        if (RobotParams.Preferences.useRumble)
        {
            driverRumble = new RumbleIndicator("DriverRumble", driverGamepad);
            operatorRumble = new RumbleIndicator("OperatorRumble", operatorGamepad);
        }

        drivePowerScale = Dashboard.SubsystemDrivebase.driveNormalScale;
        turnPowerScale = Dashboard.SubsystemDrivebase.turnNormalScale;
        robot.robotDriveBase.setDriveOrientation(Dashboard.SubsystemDrivebase.driveOrientation);
    }   //robotInit

    //
    // Overrides TrcRobot.RobotMode methods.
    //

    /**
     * This method is called when the competition mode is about to start. In FTC, this is called when the "Play"
     * button on the Driver Station is pressed. Typically, you put code that will prepare the robot for start of
     * competition here such as resetting the encoders/sensors and enabling some sensors to start sampling.
     *
     * @param prevMode specifies the previous RunMode it is coming from (always null for FTC).
     * @param nextMode specifies the next RunMode it is going into.
     */
    @Override
    public void startMode(TrcRobot.RunMode prevMode, TrcRobot.RunMode nextMode)
    {
        if (TrcDbgTrace.isTraceLogOpened())
        {
            TrcDbgTrace.setTraceLogEnabled(true);
        }
        robot.globalTracer.traceInfo(
            moduleName, "***** Starting TeleOp: " + TrcTimer.getCurrentTimeString() + " *****");
        robot.dashboard.clearDisplay();
        //
        // Tell robot object opmode is about to start so it can do the necessary start initialization for the mode.
        //
        robot.startMode(nextMode);
        //
        // Enabling gamepads.
        //
        setControlsEnabled(true);
    }   //startMode

    /**
     * This method is called when competition mode is about to end. Typically, you put code that will do clean
     * up here such as disabling the sampling of some sensors.
     *
     * @param prevMode specifies the previous RunMode it is coming from.
     * @param nextMode specifies the next RunMode it is going into (always null for FTC).
     */
    @Override
    public void stopMode(TrcRobot.RunMode prevMode, TrcRobot.RunMode nextMode)
    {
        //
        // Disabling gamepads.
        //
        setControlsEnabled(false);
        //
        // Tell robot object opmode is about to stop so it can do the necessary cleanup for the mode.
        //
        robot.stopMode(prevMode);
        robot.globalTracer.traceInfo(
            moduleName, "***** Stopping TeleOp: " + TrcTimer.getCurrentTimeString() + " *****");
        printPerformanceMetrics();

        if (TrcDbgTrace.isTraceLogOpened())
        {
            TrcDbgTrace.closeTraceLog(null);
        }
    }   //stopMode

    /**
     * This method is called periodically on the main robot thread. Typically, you put TeleOp control code here that
     * doesn't require frequent update For example, TeleOp joystick code or status display code can be put here since
     * human responses are considered slow.
     *
     * @param elapsedTime specifies the elapsed time since the mode started.
     * @param slowPeriodicLoop specifies true if it is running the slow periodic loop on the main robot thread,
     *        false otherwise.
     */
    @Override
    public void periodic(double elapsedTime, boolean slowPeriodicLoop)
    {
        robot.periodic(elapsedTime, slowPeriodicLoop);

        if (slowPeriodicLoop)
        {
//            if (robot.shooter != null && robot.shooter.isTargetTrackingEnabled())
//            {
//                robot.shooterSubsystem.getVisionAimError();
//            }

            if (controlsEnabled)
            {
                //
                // DriveBase subsystem.
                //
                if (robot.robotBase != null)
                {
                    double[] inputs = driverGamepad.getDriveInputs(
                        Dashboard.SubsystemDrivebase.driveMode, true, drivePowerScale, turnPowerScale);

                    robot.robotDriveBase.subsystemControl(driverAltFunc, inputs);
                }
                //
                // Other subsystems.
                //
                if (RobotParams.Preferences.useSubsystems)
                {
                    // Analog control of subsystems.
                    if (robot.shooterSubsystem != null)
                    {
                        robot.shooterSubsystem.subsystemControl(
                            operatorAltFunc,
                            operatorGamepad.getLeftStickY(true),
                            operatorGamepad.getRightStickX(true));
                        if (RobotParams.Preferences.debugTurret)
                        {
                            robot.shooterSubsystem.traceTurret("TeleOp");
                        }
                    }
                }
            }
        }
    }   //periodic

    /**
     * This method enables/disables gamepad controls.
     *
     * @param enabled specifies true to enable gamepad controls, false to disable.
     */
    protected void setControlsEnabled(boolean enabled)
    {
        controlsEnabled = enabled;
        if (enabled)
        {
            driverGamepad.setButtonEventHandler(this::driverButtonEvent);
            operatorGamepad.setButtonEventHandler(this::operatorButtonEvent);
        }
        else
        {
            driverGamepad.setButtonEventHandler(null);
            operatorGamepad.setButtonEventHandler(null);
        }
    }   //setControlsEnabled

    //
    // Implements TrcGameController.ButtonHandler interface.
    //

    /**
     * This method is called when driver gamepad button event is detected.
     *
     * @param button specifies the button that generates the event.
     * @param pressed specifies true if the button is pressed, false otherwise.
     */
    public void driverButtonEvent(FtcGamepad.ButtonType button, boolean pressed)
    {
        if (traceButtonEvents)
        {
            robot.globalTracer.traceInfo(moduleName, "##### button=" + button + ", pressed=" + pressed);
        }
        robot.dashboard.displayPrintf(15, "Driver: " + button + "=" + (pressed? "pressed": "released"));
        switch (button)
        {
            case A:
                // Toggle the transfer manually, reversed when AltFunc is held.
                if (pressed && robot.shooterSubsystem != null)
                {
                    robot.shooterSubsystem.subsystemAction(
                        driverAltFunc?
                            Shooter.Action.ToggleManualReverseTransfer: Shooter.Action.ToggleManualTransfer,
                        null);
                }
                break;

            case B:
                // Toggle Field/Robot drive modes.
                if (pressed)
                {
                    if (driverAltFunc)
                    {
                        robot.robotDriveBase.subsystemAction(DriveBase.Action.ToggleGyroAssist, null);
                    }
                    else
                    {
                        robot.robotDriveBase.subsystemAction(DriveBase.Action.ToggleDriveMode, null);
                    }
                }
                break;

            case X:
                // Fail-safe wall shot (toggle): fixed turret angle, no target tracking. Alt+X deploys the intake.
                if (pressed)
                {
                    if (driverAltFunc)
                    {
                        if (robot.intakeSubsystem != null)
                        {
                            robot.intakeSubsystem.subsystemAction(Intake.Action.DeployIntake, null);
                        }
                    }
                    else if (robot.shooterSubsystem != null)
                    {
                        robot.shooterSubsystem.subsystemAction(Shooter.Action.ToggleWallShoot, null);
                    }
                }
                break;

            case Y:
                if (pressed && robot.shooterSubsystem != null)
                {
                    robot.shooterSubsystem.subsystemAction(Shooter.Action.ToggleTargetTracking, null);
                }
                break;

            case LeftBumper:
                driverAltFunc = pressed;
                robot.globalTracer.traceInfo(moduleName, ">>>>> DriverAltFunc=" + driverAltFunc);
                break;

            case RightBumper:
                setDriveSpeedMode(pressed, driverAltFunc);
                break;

            case LeftTriggerButton:
                if (robot.intakeSubsystem != null)
                {
                    if (pressed)
                    {
                        robot.intakeSubsystem.subsystemAction(
                            driverAltFunc? Intake.Action.SetManualEject: Intake.Action.SetManualIntake, true);
                    }
                    else
                    {
                        // Release both so changing AltFunc while held can't leave the intake running.
                        robot.intakeSubsystem.subsystemAction(Intake.Action.SetManualIntake, false);
                        robot.intakeSubsystem.subsystemAction(Intake.Action.SetManualEject, false);
                    }
                }

                if (robot.shooterSubsystem != null)
                {
                    if (pressed)
                    {
                        // Run the transfer along with the intake, reversed when ejecting (AltFunc).
                        robot.shooterSubsystem.subsystemAction(
                            driverAltFunc? Shooter.Action.SetManualReverseTransfer: Shooter.Action.SetManualTransfer,
                            true);
                        intakeTransferOn = true;
                    }
                    else if (intakeTransferOn)
                    {
                        // Stop it either way (transfer cancel is the same for forward and reverse).
                        robot.shooterSubsystem.subsystemAction(Shooter.Action.SetManualTransfer, false);
                        intakeTransferOn = false;
                    }
                }
                break;

            case RightTriggerButton:
                if (robot.shooterSubsystem != null)
                {
                    robot.shooterSubsystem.subsystemAction(
                        driverAltFunc? Shooter.Action.SetManualShoot: Shooter.Action.SetAutoShoot, pressed);
                }
                break;

            case DpadUp:
                // This is for testing/tuning Shooter subsystem, replace this code for competition control.
                if (robot.shooterSubsystem != null)
                {
                    if (pressed)
                    {
                        robot.shooterSubsystem.subsystemAction(Shooter.Action.IncShootVelocity, null);
                    }
                }
                break;

            case DpadDown:
                // This is for testing/tuning Shooter subsystem, replace this code for competition control.
                if (robot.shooterSubsystem != null)
                {
                    if (pressed)
                    {
                        robot.shooterSubsystem.subsystemAction(Shooter.Action.DecShootVelocity, null);
                    }
                }
                break;

            case DpadLeft:
                if (pressed)
                {
                    if (!driverAltFunc)
                    {
                        robot.relocalizeToPose(RobotParams.Game.CORNER_POSE_BLUE_LEFT);
                    }
                    else if (robot.shooterSubsystem != null)
                    {
                        // This is for testing/tuning Shooter subsystem.
                        robot.shooterSubsystem.subsystemAction(Shooter.Action.DecShootVelIncrement, null);
                    }
                }
                break;

            case DpadRight:
                if (pressed)
                {
                    if (!driverAltFunc)
                    {
                        robot.relocalizeToPose(RobotParams.Game.CORNER_POSE_BLUE_RIGHT);
                    }
                    else if (robot.shooterSubsystem != null)
                    {
                        // This is for testing/tuning Shooter subsystem.
                        robot.shooterSubsystem.subsystemAction(Shooter.Action.IncShootVelIncrement, null);
                    }
                }
                break;

            case Back:
                if (pressed)
                {
                    if (!driverAltFunc)
                    {
                        if (robot.visionLocalizer != null)
                        {
                            robot.visionLocalizer.setLocalizationMode(VisionLocalizer.LocalizationMode.OneShot, true);
                        }
                    }
                    else
                    {
                        zeroCalibrate();
                    }
                }
                break;

            case Start:
                if (pressed)
                {
                    if (!driverAltFunc)
                    {
                        robot.cancelAll();
                        robot.globalTracer.traceInfo(moduleName, ">>>>> Cancel All");
                    }
                    else
                    {
                        Dashboard.DashboardParams.alliance = Dashboard.DashboardParams.alliance == Robot.Alliance.Blue?
                            Robot.Alliance.Red: Robot.Alliance.Blue;
                        robot.globalTracer.traceInfo(
                            moduleName, ">>>>> Toggle alliance: alliance=" + Dashboard.DashboardParams.alliance);
                    }
                }
                break;

            default:
                break;
        }
    }   //driverButtonEvent

    /**
     * This method is called when operator gamepad button event is detected.
     *
     * @param button specifies the button that generates the event.
     * @param pressed specifies true if the button is pressed, false otherwise.
     */
    public void operatorButtonEvent(FtcGamepad.ButtonType button, boolean pressed)
    {
        if (traceButtonEvents)
        {
            robot.globalTracer.traceInfo(moduleName, "##### button=" + button + ", pressed=" + pressed);
        }
        robot.dashboard.displayPrintf(15, "Operator: " + button + "=" + (pressed? "pressed": "released"));
        switch (button)
        {
            case A:
                if (pressed && robot.intakeSubsystem != null)
                {
                    if (operatorAltFunc)
                    {
                        robot.intakeSubsystem.subsystemAction(Intake.Action.ToggleManualEject, null);
                    }
                    else
                    {
                        robot.intakeSubsystem.subsystemAction(Intake.Action.ToggleManualIntake, null);
                    }
                }
                break;

            case B:
                if (pressed && robot.shooterSubsystem != null)
                {
                    if (operatorAltFunc || robot.autoShootTask == null)
                    {
                        robot.shooterSubsystem.subsystemAction(Shooter.Action.ToggleManualShoot, null);
                    }
                    else
                    {
                        robot.shooterSubsystem.subsystemAction(Shooter.Action.ToggleAutoShoot, null);
                    }
                }
                break;

            case X:
                if (pressed && robot.shooterSubsystem != null)
                {
                    robot.shooterSubsystem.subsystemAction(Shooter.Action.ToggleTargetTracking, null);
                }
                break;

            case Y:
                if (pressed && robot.intakeSubsystem != null)
                {
                    robot.intakeSubsystem.subsystemAction(Intake.Action.DeployIntake, null);
                }
                break;

            case LeftBumper:
                operatorAltFunc = pressed;
                robot.globalTracer.traceInfo(moduleName, ">>>>> OperatorAltFunc=" + operatorAltFunc);
                break;

            case RightBumper:
            case DpadUp:
            case DpadDown:
            case DpadLeft:
            case DpadRight:
                break;

            case Back:
                if (pressed)
                {
                    zeroCalibrate();
                }
                break;

            case Start:
                if (pressed)
                {
                    robot.cancelAll();
                    robot.globalTracer.traceInfo(moduleName, ">>>>> Cancel All");
                }
                break;

            default:
                break;
        }
    }   //operatorButtonEvent

    /**
     * This method is called to set drive speed modes.
     *
     * @param pressed specifies true if the button is pressed, false if released.
     * @param altFunc specifies true if AltFunc is pressed, false otherwise.
     */
    private void setDriveSpeedMode(boolean pressed, boolean altFunc)
    {
        if (!altFunc)
        {
            // Press and hold for slow drive.
            if (pressed)
            {
                drivePowerScale = Dashboard.SubsystemDrivebase.driveSlowScale;
                turnPowerScale = Dashboard.SubsystemDrivebase.turnSlowScale;
                robot.globalTracer.traceInfo(moduleName, ">>>>> DrivePower slow.");
            }
            else
            {
                drivePowerScale = Dashboard.SubsystemDrivebase.driveNormalScale;
                turnPowerScale = Dashboard.SubsystemDrivebase.turnNormalScale;
                robot.globalTracer.traceInfo(moduleName, ">>>>> DrivePower normal.");
            }
        }
        else
        {
            if (pressed)
            {
                toggleDashboardUpdateMode();
            }
        }
    }   //setDriveSpeedMode

    /**
     * This method is called to zero calibrate all subsystems.
     */
    private void zeroCalibrate()
    {
        // Cancel all operations and zero calibrate all subsystems (arm, elevator and turret).
        robot.cancelAll();
        robot.zeroCalibrate(null, null);
        robot.globalTracer.traceInfo(moduleName, ">>>>> ZeroCalibrating.");
    }   //zeroCalibrate

    /**
     * This method is called to set all swerve steering to zero angle.
     */
    private void resetSwerveSteering()
    {
        // If drive base is SwerveDrive, set all wheels pointing forward.
        if (robot.robotBase != null && robot.robotBase instanceof FtcSwerveBase)
        {
            // Drive base is a Swerve Drive, align all steering wheels forward.
            robot.globalTracer.traceInfo(moduleName, ">>>>> Set SteerAngle to zero.");
            ((FtcSwerveBase) robot.robotBase).setSteerAngle(0.0, false, false);
        }
    }   //resetSwerveSteering

    /**
     * This method is called to toggle DashboardUpdate mode.
     */
    private void toggleDashboardUpdateMode()
    {
        boolean enabled = !robot.dashboard.isDashboardUpdateEnabled();
        robot.globalTracer.traceInfo(moduleName, ">>>>> setUpdateDashboardEnable=" + enabled);
        if (enabled)
        {
            robot.dashboard.enableDashboardUpdate(1, true);
        }
        else
        {
            robot.dashboard.disableDashboardUpdate();
        }
    }   //toggleDashboardUpdateMode

}   //class FtcTeleOp
