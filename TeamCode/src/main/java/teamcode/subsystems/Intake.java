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
import trclib.robotcore.TrcDataLog;
import trclib.robotcore.TrcEvent;
import trclib.subsystem.TrcRollerIntake;
import trclib.subsystem.TrcSubsystem;

/**
 * This class implements an Intake Subsystem. This implementation consists of one or two intake motors which drives
 * the intake as well as the first stage transfer belted to it, and two mirrored servos (a primary and a follower) that
 * extend the flower intake.
 */
public class Intake extends TrcSubsystem<Intake.Action>
{
    public static final String SUBSYSTEM_NAME = "Intake";
    private static final boolean NEED_ZERO_CAL = false;

    public static final class Params
    {
        private static final boolean HAS_TWO_MOTORS             = true;
        private static final boolean HAS_FLOWER_INTAKE          = true;

        public static final MotorType MOTOR_TYPE                = MotorType.DcMotor;

        public static final String MOTOR1_NAME                  = SUBSYSTEM_NAME + ".Motor1";
        public static final boolean MOTOR1_INVERTED             = true;
        public static final boolean MOTOR_VOLTCOMP_ENABLED      = true;
        public static final boolean MOTOR_BRAKE_ENABLED         = true;

        public static final String MOTOR2_NAME                  = SUBSYSTEM_NAME + ".Motor2";
        public static final boolean MOTOR2_INVERTED             = MOTOR1_INVERTED;  // same as motor1.

        public static final String FLOWER_SERVO_NAME            = SUBSYSTEM_NAME + ".FlowerIntake1";
        public static final boolean FLOWER_SERVO_INVERTED       = false;
        public static final String FLOWER_SERVO2_NAME           = SUBSYSTEM_NAME + ".FlowerIntake2";
        public static final boolean FLOWER_SERVO2_INVERTED      = !FLOWER_SERVO_INVERTED;   // mounted mirrored.
        public static final double FLOWER_RETRACT_POS           = 0.79;
        public static final double FLOWER_EXTEND_POS            = 0.31;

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
        ToggleFlowerIntake,
        SetFlowerIntake
    }   //enum Action

    private final Robot robot;
    private final FtcDashboard dashboard;
    private final TrcRollerIntake intake;
    private final TrcServo flowerIntake;
    private boolean flowerIntakeExtended = false;
    private boolean manualIntakeOn = false;
    private boolean manualEjectOn = false;
    // Data log entries (see updateDataLog). updateStatus displays their last values instead of reading the hardware.
    private final TrcDataLog.DoubleEntry powerEntry = new TrcDataLog.DoubleEntry(SUBSYSTEM_NAME + "/power", null);
    private final TrcDataLog.DoubleEntry currentEntry = new TrcDataLog.DoubleEntry(SUBSYSTEM_NAME + "/current", "A");
    private final TrcDataLog.BooleanEntry flowerExtendedEntry =
        new TrcDataLog.BooleanEntry(SUBSYSTEM_NAME + "/flowerExtended");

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
                Params.MOTOR1_NAME, Params.MOTOR_TYPE, Params.MOTOR1_INVERTED,
                Params.MOTOR_VOLTCOMP_ENABLED, Params.MOTOR_BRAKE_ENABLED)
            .setPowerLevels(Params.INTAKE_POWER, Params.EJECT_POWER, Params.RETAIN_POWER)
            .setFinishDelays(Params.INTAKE_FINISH_DELAY, Params.EJECT_FINISH_DELAY);

        if (Params.HAS_TWO_MOTORS)
        {
            intakeParams.addFollowerMotor(
                Params.MOTOR2_NAME, Params.MOTOR_TYPE, Params.MOTOR2_INVERTED,
                Params.MOTOR_VOLTCOMP_ENABLED, Params.MOTOR_BRAKE_ENABLED);
        }

        intake = new FtcRollerIntake(SUBSYSTEM_NAME, intakeParams).getIntake();

        if (Params.HAS_FLOWER_INTAKE)
        {
            FtcServoActuator.Params flowerParams = new FtcServoActuator.Params()
                .setPrimaryServo(Params.FLOWER_SERVO_NAME, Params.FLOWER_SERVO_INVERTED)
                .setFollowerServo(Params.FLOWER_SERVO2_NAME, Params.FLOWER_SERVO2_INVERTED);
            flowerIntake = new FtcServoActuator(flowerParams).getServo();
            retractFlowerIntake();
        }
        else
        {
            flowerIntake = null;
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
     * This method extends the flower intake.
     */
    public void extendFlowerIntake()
    {
        if (flowerIntake != null)
        {
            flowerIntake.setPosition(Dashboard.SubsystemIntake.flowerExtendPos);
            flowerIntakeExtended = true;
            intake.tracer.traceInfo(instanceName, ">>>>> Extend Flower Intake.");
        }
    }   //extendFlowerIntake

    /**
     * This method retracts the flower intake.
     */
    public void retractFlowerIntake()
    {
        if (flowerIntake != null)
        {
            flowerIntake.setPosition(Dashboard.SubsystemIntake.flowerRetractPos);
            flowerIntakeExtended = false;
            intake.tracer.traceInfo(instanceName, ">>>>> Retract Flower Intake.");
        }
    }   //retractFlowerIntake

    /**
     * This method returns whether the flower intake is extended.
     *
     * @return true if extended, false if retracted or there is no flower intake.
     */
    public boolean isFlowerIntakeExtended()
    {
        return flowerIntake != null && flowerIntakeExtended;
    }   //isFlowerIntakeExtended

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
        retractFlowerIntake();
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
        retractFlowerIntake();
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

            case ToggleFlowerIntake:
                if (isFlowerIntakeExtended())
                {
                    retractFlowerIntake();
                }
                else
                {
                    extendFlowerIntake();
                }
                break;

            case SetFlowerIntake:
                if (context != null && (Boolean) context)
                {
                    extendFlowerIntake();
                }
                else
                {
                    retractFlowerIntake();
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
     * This method appends the intake state to its data log entries. The current costs a hardware read (not in the
     * bulk cache), so it is logged only on the slow loop.
     *
     * @param slowLoop specifies true if this is a slow loop, false otherwise.
     */
    @Override
    public void updateDataLog(boolean slowLoop)
    {
        powerEntry.append(intake.getPower());
        if (slowLoop)
        {
            currentEntry.append(intake.getCurrent());
        }
        flowerExtendedEntry.append(isFlowerIntakeExtended());
    }   //updateDataLog

    /**
     * This method update the dashboard with the subsystem status, from the data log entries (updateDataLog).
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
                lineNum++, "%s: power=%.3f, current=%.3f, flowerExtended=%s",
                SUBSYSTEM_NAME, powerEntry.getLastValue(), currentEntry.getLastValue(),
                flowerExtendedEntry.getLastValue());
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
