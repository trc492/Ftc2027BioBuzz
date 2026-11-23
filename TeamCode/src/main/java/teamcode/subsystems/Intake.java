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

import ftclib.driverio.FtcDashboard;
import ftclib.motor.FtcMotorActuator.MotorType;
import ftclib.motor.FtcServoActuator;
import ftclib.subsystem.FtcRollerIntake;
import teamcode.Dashboard;
import teamcode.Robot;
import trclib.motor.TrcServo;
import trclib.robotcore.TrcEvent;
import trclib.subsystem.TrcRollerIntake;
import trclib.subsystem.TrcSubsystem;

/**
 * This class implements an Intake Subsystem. This implementation consists of a single roller motor (no sensors) and
 * a servo that deploys the intake once at the start of the match.
 */
public class Intake extends TrcSubsystem<Intake.Action>
{
    public static final String SUBSYSTEM_NAME = "Intake";
    private static final boolean NEED_ZERO_CAL = false;

    public static final class Params
    {
        private static final boolean HAS_DEPLOYER               = true;

        public static final MotorType MOTOR_TYPE                = MotorType.DcMotor;

        public static final String MOTOR_NAME                   = SUBSYSTEM_NAME + ".Motor";
        public static final boolean MOTOR_INVERTED              = true;
        public static final boolean MOTOR_VOLTCOMP_ENABLED      = true;
        public static final boolean MOTOR_BRAKE_ENABLED         = true;

        public static final String DEPLOYER_SERVO_NAME          = SUBSYSTEM_NAME + ".Deployer";
        public static final boolean DEPLOYER_SERVO_INVERTED     = true;
        public static final double DEPLOYER_STOW_POS            = 0.37;
        public static final double DEPLOYER_DEPLOY_POS          = 0.45;

        public static final double INTAKE_POWER                 = 1.0;  // Intake forward
        public static final double EJECT_POWER                  = -1.0; // Eject (reverse of intake)
        public static final double RETAIN_POWER                 = 0.0;
        public static final double INTAKE_FINISH_DELAY          = 0.0;
        public static final double EJECT_FINISH_DELAY           = 0.5;
    }   //class Params

    public enum Action
    {
        ToggleAutoPickup,
        ToggleManualIntake,
        ToggleManualEject,
        SetManualIntake,
        SetManualEject,
        DeployIntake
    }   //enum Action

    private final Robot robot;
    private final FtcDashboard dashboard;
    private final TrcRollerIntake intake;
    private final TrcServo deployer;
    private boolean manualIntakeOn = false;
    private boolean manualEjectOn = false;

    /**
     * Constructor: Creates an instance of the object.
     *
     * @param robot specifies the robot object to access other subsystems if necessary.
     */
    public Intake(Robot robot)
    {
        super(SUBSYSTEM_NAME, NEED_ZERO_CAL);

        this.robot = robot;
        dashboard = FtcDashboard.getInstance();
        FtcRollerIntake.Params intakeParams = new FtcRollerIntake.Params()
            .setPrimaryMotor(
                Params.MOTOR_NAME, Params.MOTOR_TYPE, Params.MOTOR_INVERTED,
                Params.MOTOR_VOLTCOMP_ENABLED, Params.MOTOR_BRAKE_ENABLED)
            .setPowerLevels(Params.INTAKE_POWER, Params.EJECT_POWER, Params.RETAIN_POWER)
            .setFinishDelays(Params.INTAKE_FINISH_DELAY, Params.EJECT_FINISH_DELAY);
        intake = new FtcRollerIntake(SUBSYSTEM_NAME, intakeParams).getIntake();

        if (Params.HAS_DEPLOYER)
        {
            FtcServoActuator.Params deployerParams = new FtcServoActuator.Params()
                .setPrimaryServo(Params.DEPLOYER_SERVO_NAME, Params.DEPLOYER_SERVO_INVERTED);
            deployer = new FtcServoActuator(deployerParams).getServo();
        }
        else
        {
            deployer = null;
        }
    }   //Intake

    /**
     * This method returns the created TrcRollerIntake.
     *
     * @return created Roller Intake.
     */
    public TrcRollerIntake getIntake()
    {
        return intake;
    }   //getIntake

    /**
     * This method deploys the intake to the Dashboard deployPos. Deployment is a one-time operation, so subsequent
     * calls are ignored.
     */
    public void deploy()
    {
        if (deployer != null && !isDeployed())
        {
            deployer.setPosition(Dashboard.SubsystemIntake.deployPos);
            intake.tracer.traceInfo(instanceName, ">>>>> Deploy Intake.");
        }
    }   //deploy

    /**
     * This method stows the intake to the stow position.
     */
    public void stow()
    {
        if (deployer != null)
        {
            deployer.setPosition(Dashboard.SubsystemIntake.stowPos);
            intake.tracer.traceInfo(instanceName, ">>>>> Stow Intake.");
        }
    }   //stow

    /**
     * This method returns whether the intake has been deployed.
     *
     * @return true if deployed, false otherwise.
     */
    public boolean isDeployed()
    {
        return deployer != null && deployer.getPosition() == Dashboard.SubsystemIntake.deployPos;
    }   //isDeployed

    //
    // Implements TrcSubsystem abstract methods.
    //

    /**
     * This method cancels any pending operations.
     */
    @Override
    public void cancel()
    {
        manualIntakeOn = false;
        intake.cancel();
        if (deployer != null)
        {
            deployer.cancel();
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
        // Intake does not need zero calibration.
    }   //zeroCalibrate

    /**
     * This method resets the subsystem state. Typically, this is used to retract the subsystem for turtle mode.
     */
    @Override
    public void resetState()
    {
        // Intake does not support resetState.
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
        // Intake does not support analog control.
    }   //subsystemControl

    /**
     * This method is called to perform the subsystem action.
     *
     * @param action specifies the subsystem action to perform.
     * @param context specifies the context object for the action.
     */
    @Override
    public void subsystemAction(Action action, Object context)
    {
        switch (action)
        {
            case ToggleAutoPickup:
                if (robot.autoPickupTask.isActive())
                {
                    robot.autoPickupTask.cancel();
                    intake.tracer.traceInfo(instanceName, ">>>>> Cancel Auto Pickup.");
                }
                else
                {
                    boolean useVision = context != null && (Boolean) context;

                    robot.autoPickupTask.autoPickup(
                        instanceName, null, Dashboard.DashboardParams.alliance, useVision);
                    intake.tracer.traceInfo(
                        instanceName, ">>>>> Auto Pickup (useVision=" + useVision + ").");
                }
                break;

            case ToggleManualIntake:
                if (intake.getPower() == 0.0)
                {
                    intake.setPower(Params.INTAKE_POWER);
                    intake.tracer.traceInfo(instanceName, ">>>>> Manual Intake.");
                }
                else
                {
                    intake.cancel();
                    intake.tracer.traceInfo(instanceName, ">>>>> Cancel Manual Intake.");
                }
                break;

            case ToggleManualEject:
                if (intake.getPower() == 0.0)
                {
                    intake.setPower(Params.EJECT_POWER);
                    intake.tracer.traceInfo(instanceName, ">>>>> Manual Eject.");
                }
                else
                {
                    intake.cancel();
                    intake.tracer.traceInfo(instanceName, ">>>>> Cancel Manual Eject.");
                }
                break;

            case SetManualIntake:
                boolean enabled = context != null && (Boolean) context;

                if (enabled != manualIntakeOn)
                {
                    manualIntakeOn = enabled;
                    if (enabled)
                    {
                        intake.setPower(Params.INTAKE_POWER);
                    }
                    else
                    {
                        intake.cancel();
                    }
                    intake.tracer.traceInfo(instanceName, ">>>>> Manual Intake " + (enabled? "On": "Off"));
                }
                break;

            case SetManualEject:
                boolean ejectEnabled = context != null && (Boolean) context;

                if (ejectEnabled != manualEjectOn)
                {
                    manualEjectOn = ejectEnabled;
                    if (ejectEnabled)
                    {
                        intake.setPower(Params.EJECT_POWER);
                    }
                    else
                    {
                        intake.cancel();
                    }
                    intake.tracer.traceInfo(instanceName, ">>>>> Manual Eject " + (ejectEnabled? "On": "Off"));
                }
                break;

            case DeployIntake:
                if (deployer != null)
                {
                    deploy();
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
        // Intake subsystem doesn't need tuning.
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
        if (slowLoop)
        {
            dashboard.displayPrintf(
                lineNum++, "%s: power=%.3f, current=%.3f, deployed=%s",
                SUBSYSTEM_NAME, intake.getPower(), intake.getCurrent(), isDeployed());
        }

        return lineNum;
    }   //updateStatus

    /**
     * This method is called to update subsystem parameter to the Dashboard. This can be used for tuning subsystem
     * parameters using Dashboard.
     *
     * @param subsystemName specifies the name of the subsystem to be updated.
     */
    @Override
    public void updateParamsToDashboard(String subsystemName)
    {
        // Intake subsystem doesn't need tuning.
    }   //updateParamsToDashboard

    /**
     * This method is called to update subsystem parameters from the Dashboard. This can be used for tuning subsystem
     * parameters using Dashboard.
     *
     * @param subsystemName specifies the name of the subsystem to be updated.
     */
    @Override
    public void updateParamsFromDashboard(String subsystemName)
    {
        // Intake subsystem doesn't need tuning.
    }   //updateParamsFromDashboard

}   //class Intake
