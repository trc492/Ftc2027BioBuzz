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

import androidx.annotation.NonNull;

import com.qualcomm.robotcore.hardware.VoltageSensor;

import java.text.SimpleDateFormat;
import java.util.ArrayList;
import java.util.Date;
import java.util.List;
import java.util.Locale;

import ftclib.driverio.FtcDashboard;
import ftclib.motor.FtcMotorActuator;
import ftclib.motor.FtcMotorActuator.MotorType;
import ftclib.motor.FtcServoMotor;
import ftclib.robotcore.FtcOpMode;
import ftclib.sensor.FtcAnalogEncoder;
import ftclib.sensor.FtcMotorEncoder;
import ftclib.subsystem.FtcShooter;
import ftclib.vision.FtcVisionAprilTag;
import teamcode.Dashboard;
import teamcode.FtcAuto;
import teamcode.Robot;
import teamcode.RobotParams;
import trclib.controller.TrcPidController;
import trclib.dataprocessor.TrcDiscreteValue;
import trclib.dataprocessor.TrcLookupTable;
import trclib.dataprocessor.TrcUtil;
import trclib.motor.TrcMotor;
import trclib.motor.TrcServoMotor;
import trclib.pathdrive.TrcPose2D;
import trclib.robotcore.TrcBufferLogger;
import trclib.robotcore.TrcEvent;
import trclib.robotcore.TrcRobot;
import trclib.robotcore.TrcTaskMgr;
import trclib.sensor.TrcEncoder;
import trclib.sensor.TrcTrigger;
import trclib.sensor.TrcTriggerThresholdRange;
import trclib.subsystem.TrcShooter;
import trclib.subsystem.TrcSubsystem;
import trclib.timer.TrcTimer;

/**
 * This class implements a Shooter Subsystem. This implementation consists of one or two shooter motors. For
 * two-motor shooter, the two motors can be arranged to spin in the same direction (2-stage shooting) or in opposite
 * directions. For opposite spinning motor arrangement, one can spin the motors at different speed to create backspin
 * when shooting the object. In the two-motor configuration, because the two motors may not be identical (even if they
 * are the same model), the subsystem allows you to tune different PID coefficients for each motor. The shooter
 * subsystem also supports optionally mounting on a pan and tilt platform. This allows for aiming the shooter at
 * the shooting target.
 */
public class Shooter extends TrcSubsystem<Shooter.Action>
{
    public static final String SUBSYSTEM_NAME = "Shooter";
    private static final boolean NEED_ZERO_CAL = true;
    private static final double TURRET_DIAG_INTERVAL = 0.1;   // in seconds

    // An unpowered Axon servo encoder reads 0 V, and its output ramps up for ~50-100 msec after power is applied.
    private static final double ABS_ENC_MIN_VALID_READING = 0.002;
    private static final double ABS_ENC_SETTLE_TOLERANCE = 0.002;   // normalized (~0.7 deg on pan)
    private static final double ABS_ENC_SETTLE_TIME = 0.1;          // in seconds
    private static final double ABS_ENC_WAIT_TIMEOUT = 1.0;         // in seconds

    private static final boolean HAS_PAN = true;
    private static final boolean HAS_TILT = true;
    private static final boolean HAS_TRANSFER = true;

    public static final class ShootMotorParams
    {
        public static final MotorType MOTOR_TYPE                = MotorType.DcMotor;
        public static final boolean MOTOR_VOLTCOMP_ENABLED      = false;
        public static final boolean MOTOR_BRAKE_ENABLED         = false;
        public static final String MOTOR1_NAME                  = SUBSYSTEM_NAME + ".ShootMotor1";
        public static final boolean MOTOR1_INVERTED             = false;
        public static final String MOTOR2_NAME                  = SUBSYSTEM_NAME + ".ShootMotor2";
        public static final boolean MOTOR2_INVERTED             = MOTOR1_INVERTED;  // Same direction as motor1
        public static final double BANGBANG_LOW_POWER           = 0.0;
        public static final double BANGBANG_HIGH_POWER          = 1.0;
        public static final double BANGBANG_EXIT_ERROR          = 0.0;    // in RPM, PID takes over at this error

        public static final double PID_KP                       = 0.15;
        public static final double PID_KI                       = 0.0;
        public static final double PID_KD                       = 0.0;
        public static final double PID_KF                       = 0.0125;
        public static final double PID_IZONE                    = 0.0;
        public static final double PID_TOLERANCE                = 1.0;      // in RPS (60 RPM)
        public static final boolean USE_SOFTWARE_PID            = true;
        public static final TrcMotor.PidParams motorPidParams   =
            new TrcMotor.PidParams()
                .setPidCoefficients(PID_KP, PID_KI, PID_KD, PID_KF, PID_IZONE)
                .setPidControlParams(PID_TOLERANCE, USE_SOFTWARE_PID);

        // output->motor: 30T->20T
        public static final double GEAR_RATIO                   = 1.0;  // 30.0/20.0;
        public static final double ENCODER_CPR                  = RobotParams.MotorSpec.GOBILDA_5000_ENC_PPR;
        public static final double REV_PER_COUNT                = 1.0/(ENCODER_CPR * GEAR_RATIO);
        public static final double OFF_DELAY                    = 0.5;      // in sec

        // These are for tuning shooter motor with gamepad.
        public static final double MIN_VEL                      = 10.0;     // in RPM
        public static final double MAX_VEL                      = 4500.0;   //3000.0;   // in RPM
        public static final double MIN_VEL_INC                  = 1.0;      // in RPM
        public static final double MAX_VEL_INC                  = 1000.0;   // in RPM
        public static final double DEF_VEL                      = 2200.0;   // in RPM
        public static final double DEF_VEL_INC                  = 100.0;    // in RPM
        public static final double VEL_TRIGGER_THRESHOLD        = 150.0;    // in RPM, must exceed steady-state noise
        public static final double VEL_RECOVER_TOLERANCE        = 50.0;     // in RPM, "back up to speed"
        public static final double VEL_TRIGGER_SETTLING         = 0.01;     // in seconds
        // Stagger feed: intake time after a ball is shot to move the next ball up to the gate. Tune it to about the
        // flywheel recovery time so neither waits long on the other.
        public static final double STAGGER_LOAD_TIME            = 0.2;      // in seconds
        // Watchdog for the stagger load timer: if the load timer has not fired this long after it should have (a lost
        // TrcTimer), load the next ball anyway so the shoot doesn't stall until the shoot timeout.
        public static final double STAGGER_LOAD_WATCHDOG_GRACE = 0.15;      // in seconds
        // Intake pulse before the first ball. Keep it short: a long pulse packs the first two balls against the gate
        // and they leave together.
        public static final double STAGGER_FIRST_LOAD_TIME      = 0.0;      // in seconds, 0 to feed right away
        // Keep the intake running this long after the transfer starts feeding, so the intake roller hands the ball
        // to the transfer wheel instead of the ball stalling between them. Keep it shorter than the time the ball
        // needs to reach the flywheel, or two balls may leave together.
        public static final double STAGGER_FEED_INTAKE_OVERLAP  = 0.05;      // in seconds, 0 to disable
        // Transfer power for the first ball only. The first two balls tend to be packed together and leave as a pair,
        // so feed the first one gently. Set it to TransferParams.TRANSFER_POWER to disable.
        public static final double STAGGER_FIRST_FEED_POWER     = 0.7;
        // Transfer power for the later balls. At full power two touching balls pass the wheel about 0.1 s apart,
        // faster than the shot detector can stop the transfer, so the ball behind leaves with the one in front.
        // Set it to TransferParams.TRANSFER_POWER to disable.
        public static final double STAGGER_FEED_POWER           = 0.7;
        // If no ball is detected this long after a feed starts, the ball is not reaching the flywheel (a lone ball
        // sits below the gate, or it is jammed), so run the intake to push it up until the shot is detected.
        public static final double STAGGER_FEED_ASSIST_DELAY    = 0.4;      // in seconds
        // Last resort: stop shooting if no ball is detected this long after a feed starts (no balls left).
        public static final double STAGGER_FEED_TIMEOUT         = 3.0;      // in seconds
        public static final double STAGGER_FIRST_FEED_TIMEOUT   = 3.0;      // in seconds
        // If still no ball is detected this long after a feed starts, the ball is probably wedged: briefly reverse
        // the transfer and intake, then feed again at full power. Tried once per feed. 0 to disable.
        public static final double STAGGER_FEED_UNJAM_DELAY     = 1.0;      // in seconds
        public static final double STAGGER_UNJAM_TIME           = 0.15;     // in seconds
        // Only start a feed when the flywheel RPM is within this of the target, so every ball starts from the same
        // speed (bang-bang recovery overshoots, and a higher start means a deeper dip). If the RPM is not in range
        // after STAGGER_FEED_GATE_MAX_WAIT, feed anyway. A tolerance of 0 disables the gate.
        // RPM reads in 43 RPM steps, so keep the tolerance at least 50.
        public static final double STAGGER_FEED_RPM_TOLERANCE     = 50.0;       // in RPM
        public static final double STAGGER_FEED_GATE_MAX_WAIT     = 0.3;        // in seconds
        public static final double STAGGER_FEED_GATE_POLL         = 0.01;       // in seconds
        // Two balls can leave together (two dips ~0.15 s apart). If the RPM rises at least DOUBLE_DIP_RISE after a
        // dip and then falls DOUBLE_DIP_DROP from the peak before it recovers, count an extra ball. RPM reads in
        // 43 RPM steps, so keep both well above that. DOUBLE_DIP_DROP of 0 disables the detector.
        public static final double DOUBLE_DIP_RISE              = 80.0;     // in RPM
        public static final double DOUBLE_DIP_DROP              = 130.0;    // in RPM
        public static final double DOUBLE_DIP_POLL              = 0.02;     // in seconds
        public static final double EXIT_DELAY                   = 0.0;      // in seconds
    }   //class ShootMotorParams

    public static final class PanMotorParams
    {
        public static final boolean USE_MELONBOTIC_ENC          = true;
        public static final boolean USE_POS_SERVO_MODE          = false;
        public static final MotorType MOTOR_TYPE                =
            USE_POS_SERVO_MODE? MotorType.ServoMotor: MotorType.CRServo;
        public static final boolean MOTOR_VOLTCOMP_ENABLED      = false;    // Servo power is regulated
        public static final boolean MOTOR_BRAKE_ENABLED         = false;    // not applicable for Servo
        // Each Axon has its own PWM and analog ports. The unused servo must be unplugged.
        public static final String MOTOR_NAME                   =
            SUBSYSTEM_NAME + (USE_POS_SERVO_MODE? ".PanPosServo": ".PanCRServo");
        public static final boolean MOTOR_INVERTED              = false;
        // Servo mode: logical position (0-1) to turret angle. Independent of the Melonbotics encoder map; the two
        // must agree within PID_TOLERANCE. Nominal values assume Axon range 500-2500 us (350 deg) with neutral at
        // travel center (90 deg); measure and replace.
        public static final double SERVO_DEG_PER_LOGICAL        = 350.0;
        public static final double SERVO_FRONT_LOGICAL          = 0.5 - 90.0/SERVO_DEG_PER_LOGICAL;  // ~0.242857
        public static final double SERVO_MIN_PULSE_WIDTH        = 500.0;    // in microseconds
        public static final double SERVO_MAX_PULSE_WIDTH        = 2500.0;   // in microseconds
        // Initial guess: Axon MAX MK2 no-load speed at 6V is 0.12 sec/60 deg (500 deg/sec), derated to 80% for the
        // turret load. Keep it at or below the real speed, otherwise the stepped command runs ahead of the servo and
        // a power limit has no effect. Measure and replace.
        public static final double SERVO_MAX_SPEED              = 400.0;    // in deg/sec
        // Narrows both soft limits in position servo mode so an uncalibrated servo map can't drive the turret into a
        // hard stop. Set to 0.0 after the servo map is calibrated.
        public static final double SERVO_CAL_MARGIN             = 20.0;     // in degrees
        public static final String ABS_ENCODER_NAME             =
            SUBSYSTEM_NAME + (USE_POS_SERVO_MODE? ".PanPosAbsEncoder": ".PanCRAbsEncoder");
        public static final boolean ABS_ENCODER_INVERTED        = MOTOR_INVERTED;
        public static final boolean ABS_ENCODER_WRAPPED         = false;

        public static final double PID_KP                       = 0.015;
        public static final double PID_KI                       = 0.2;
        public static final double PID_KD                       = 0.0005;
        public static final double PID_KF                       = 0.0;
        public static final double PID_IZONE                    = 8.0;
        public static final double PID_TOLERANCE                = 2.0;
        public static final boolean USE_SOFTWARE_PID            = true;
        public static final boolean ENABLE_INTEGRAL_RESET       = true;
        public static final double HOLD_DEADBAND                = 3.0;  // in degrees
        public static final double STATIC_FRICTION_POWER        = 0.04;
        public static final double STATIC_FRICTION_RAMP         = 3.0;  // in degrees
        public static final TrcMotor.PidParams absEncPidParams  =
            new TrcMotor.PidParams()
                .setPidCoefficients(PID_KP, PID_KI, PID_KD, PID_KF, PID_IZONE)
                .setPidControlParams(PID_TOLERANCE, USE_SOFTWARE_PID)
                .setIntegralResetEnabled(ENABLE_INTEGRAL_RESET)
                .setHoldDeadband(HOLD_DEADBAND);
        // The position servo runs its own position loop, so there are no PID coefficients.
        public static final TrcMotor.PidParams servoPidParams   =
            new TrcMotor.PidParams().setPidControlParams(PID_TOLERANCE, false);
        public static final String QUAD_ENCODER_NAME            = SUBSYSTEM_NAME + ".PanQuadEncoder";
        public static final boolean QUAD_ENCODER_INVERTED       = !Intake.Params.MOTOR2_INVERTED;
        public static final double MELONBOTICS_KP               = 0.011; //0.0115
        public static final double MELONBOTICS_KI               = 0.032; //0.05
        public static final double MELONBOTICS_KD               = 0.000375; //0.000250
        public static final double MELONBOTICS_KF               = 0.0;
        public static final double MELONBOTICS_IZONE            = 9.0; // 9.0
        public static final TrcMotor.PidParams melonboticsPidParams =
            new TrcMotor.PidParams()
                .setPidCoefficients(MELONBOTICS_KP, MELONBOTICS_KI, MELONBOTICS_KD, MELONBOTICS_KF, MELONBOTICS_IZONE)
                .setPidControlParams(PID_TOLERANCE, USE_SOFTWARE_PID)
                .setIntegralResetEnabled(ENABLE_INTEGRAL_RESET)
                .setHoldDeadband(HOLD_DEADBAND);

        // HARD_STOP_OFFSET is the angle taken up by each hard stop (turret range is 360 - 2*HARD_STOP_OFFSET).
        // It is measured by(360 - (posAtMaxHardStop - posAtMinHardStop))/2
        public static final double ABS_ENC_DEG_PER_COUNT        = 360.0;
        public static final double HARD_STOP_OFFSET             = 4.2625;
        public static final double POS_OFFSET                   = -90.0 + HARD_STOP_OFFSET;
        // Raw reading at the min hard stop. Each servo has its own because its spline engages the gear differently.
        public static final double CR_ABS_ENC_ZERO_OFFSET       = 0.705152;
        public static final double POS_ABS_ENC_ZERO_OFFSET      = 0.703346; // TODO: measure for the position servo
        public static final double ABS_ENC_ZERO_OFFSET          =
            USE_POS_SERVO_MODE? POS_ABS_ENC_ZERO_OFFSET: CR_ABS_ENC_ZERO_OFFSET;
        // Melonbotics encoder Scale
        public static final double MELONBOTICS_CPR              = 4096.0;
        public static final double MELONBOTICS_GEAR_RATIO       = 2.0;
        public static final double MELONBOTICS_DEG_PER_COUNT    = 360.0/(MELONBOTICS_CPR*MELONBOTICS_GEAR_RATIO);
        public static final double SOFT_LIMIT_MARGIN            = 2.0;
        public static final double MIN_POS                      = POS_OFFSET + SOFT_LIMIT_MARGIN;
        // POS_OFFSET is the min hard stop position. The max hard stop is 360.0 - 2.0*HARD_STOP_OFFSET degrees from it.
        // Each soft limit is SOFT_LIMIT_MARGIN inside its hard stop.
        public static final double MAX_POS                      =
            POS_OFFSET + 360.0 - 2.0*HARD_STOP_OFFSET - SOFT_LIMIT_MARGIN;
        public static final double FRONT_POS                    = 0.0;
        // Turret angles facing the hive at the Auto start positions (same for both alliances).
        public static final double START_POS_LEFT               = 0.0;
        public static final double START_POS_RIGHT              = 90.0;
        // The turret can't be inside the hard stop, so put the encoder wrap point at its center. Every absolute
        // reading then maps to a unique angle in [ABS_SYNC_MIN, ABS_SYNC_MIN + 360).
        public static final double ABS_SYNC_MIN                 = POS_OFFSET - HARD_STOP_OFFSET;   // = -90.0
        public static final double POS_PRESET_TOLERANCE         = 10.0;
        public static final double[] posPresets                 =
            {MIN_POS, -45.0, 0.0, 45.0, 90.0, 135.0, 180.0, 225.0, MAX_POS};

        public static final double POWER_LIMIT                  = 0.5;
        public static final double ZERO_CAL_POWER               = -0.3;
        public static final double ZERO_CAL_ABS_TOLERANCE       = 6.0;  // in degrees
        public static final double ZERO_CAL_TIMEOUT             = 10.0; // in sec, tune to ~1.5x worst-case travel time
        public static final double STALL_MIN_POWER              = Math.abs(ZERO_CAL_POWER);
        public static final double STALL_TOLERANCE              = 0.5;          // in degrees
        public static final double STALL_TIMEOUT                = 0.25;         // in seconds
        public static final double STALL_RESET_TIMEOUT          = 0.0;          // not used
        // Offsets are distances from robot center in inches
        public static double TURRET_X_OFFSET                    = 0.0;          // inches
        public static double TURRET_Y_OFFSET                    = -3.2;         // inches
        public static double CAM_DISTANCE_FROM_TURRET           = -2.769732478; // inches from turret center
        public static TrcPose2D camPoseOnTurret                 =
            new TrcPose2D(0.0, CAM_DISTANCE_FROM_TURRET, 0.0);
        public static TrcPose2D shooterPoseOnRobot              =
            new TrcPose2D(TURRET_X_OFFSET, TURRET_Y_OFFSET, 0.0);
    }   //class PanMotorParams

    public static final class TiltMotorParams
    {
        public static final MotorType MOTOR_TYPE                = MotorType.CRServo;
        public static final boolean MOTOR_VOLTCOMP_ENABLED      = false;    // Servo power is regulated
        public static final boolean MOTOR_BRAKE_ENABLED         = false;    // not applicable for Servo
        public static final String MOTOR_NAME                   = SUBSYSTEM_NAME + ".TiltMotor";
        public static final boolean MOTOR_INVERTED              = false;
        public static final String ENCODER_NAME                 = SUBSYSTEM_NAME + ".TiltEncoder";
        public static final boolean ENCODER_INVERTED            = MOTOR_INVERTED;
        public static final boolean ENCODER_WRAPPED             = false;

        public static final double PID_KP                       = 0.145;
        public static final double PID_KI                       = 0.7;
        public static final double PID_KD                       = 0.003;
        public static final double PID_KF                       = 0.0;
        public static final double PID_IZONE                    = 0.5;
        public static final double PID_TOLERANCE                = 0.5;
        public static final boolean USE_SOFTWARE_PID            = true;
        public static final TrcMotor.PidParams motorPidParams   =
            new TrcMotor.PidParams()
                .setPidCoefficients(PID_KP, PID_KI, PID_KD, PID_KF, PID_IZONE)
                .setPidControlParams(PID_TOLERANCE, USE_SOFTWARE_PID);

        public static final double GEAR_RATIO                   = (182.0/13.0) * (24.0/30.0);
        public static final double ENCODER_CPR                  = 1.0;  //Axon servo analog encoder (0.0 to 1.0 range)
        public static final double DEG_PER_COUNT                = 360.0 / (ENCODER_CPR * GEAR_RATIO);
        public static final double ENC_ZERO_OFFSET              = 0.097879;
        public static final double POS_OFFSET                   = 5.0;
        public static final double MIN_POS                      = 5.0;
        public static final double MAX_POS                      = 15.1;
        // Put the encoder wrap point half a servo revolution from the middle of travel, i.e. in the middle of the
        // unreachable range. DEG_PER_COUNT is the tilt angle of one servo revolution (~32.1 deg).
        public static final double UNWRAP_MIN_POS               = (MIN_POS + MAX_POS)/2.0 - DEG_PER_COUNT/2.0; // ~-6
        private static final double TILT_SANITY_MARGIN          = 2.0; // in degrees, about one hood gear tooth.
        public static final double POS_PRESET_TOLERANCE         = 0.5;
        public static final double[] posPresets                 = {MIN_POS, 7.0, 9.0, 11.0, 13.0, MAX_POS};

        public static final double POWER_LIMIT                  = 0.5;
    }   //class TiltMotorParams

    public static final class TransferParams
    {
        public static final MotorType MOTOR_TYPE                = MotorType.DcMotor;
        public static final boolean MOTOR_VOLTCOMP_ENABLED      = true;
        public static final boolean MOTOR_BRAKE_ENABLED         = true;
        public static final String MOTOR_NAME                   = SUBSYSTEM_NAME + ".TransferMotor";
        public static final boolean MOTOR_INVERTED              = true;
        public static final double TRANSFER_POWER               = 1.0;
        public static final double BACKOFF_POWER                = 1.0;
        public static final double BACKOFF_TIME                 = 0.13;  // in seconds
    }   //class TransferParams

    public static class ShootAction
    {
        String owner = null;
        TrcEvent completionEvent = null;
        int ballsToShoot;
        double timeout;
        // Set to false to feed the old way (no stagger) for this shoot, e.g. when tuning the shoot table.
        public boolean useStaggerFeed = true;

        public ShootAction(int ballsToShoot, double timeout)
        {
            this.ballsToShoot = ballsToShoot;
            this.timeout = timeout;
        }   //ShootAction

        @NonNull
        @Override
        public String toString()
        {
            return "(owner=" + owner +
                   ",event=" + completionEvent +
                   ",ballsToShoot=" + ballsToShoot +
                   ",timeout=" + timeout +
                   ",useStaggerFeed=" + useStaggerFeed + ")";
        }   //toString

        @NonNull
        @Override
        public ShootAction clone()
        {
            ShootAction copy = new ShootAction(this.ballsToShoot, this.timeout);

            copy.useStaggerFeed = this.useStaggerFeed;
            return copy;
        }   //clone
    }   //class ShootAction

    public enum Action
    {
        ToggleAutoShoot,
        ToggleManualShoot,
        SetAutoShoot,
        SetManualShoot,
        ToggleManualTransfer,
        SetManualTransfer,
        SetManualReverseTransfer,
        ToggleManualReverseTransfer,
        ToggleTargetTracking,
        IncShootVelocity,
        DecShootVelocity,
        IncShootVelIncrement,
        DecShootVelIncrement
    }   //enum Action

    /**
     * This class contains the parameters for a manual shot from a given spot. It does not use target tracking, pose,
     * shooting zone, or vision. The turret is optionally locked at a fixed angle with its PID and the flywheel/tilt
     * come from one shoot table row.
     */
    public static final class ManualShootParams
    {
        public final String shootTableEntryName;
        public final Double panAngle;
        public final ShootAction shootAction;

        /**
         * Constructor: Creates an instance of the object.
         *
         * @param entryName specifies the entry name of the shoot table to be used in manual shoot.
         * @param panAngle specifies the optional pan angle, null to leave the turret where it is.
         * @param ballsToShoot specifies the number of balls to shoot.
         * @param timeout specifies shooting timeout in seconds.
         */
        public ManualShootParams(String entryName, Double panAngle, int ballsToShoot, double timeout)
        {
            this.shootTableEntryName = entryName;
            this.panAngle = panAngle;
            this.shootAction = new ShootAction(ballsToShoot, timeout);
        }   //ManualShootParams

        @NonNull
        @Override
        public String toString()
        {
            return "entry=" + shootTableEntryName +
                   ", panAngle=" + panAngle +
                   ", shootAction=(" + shootAction + ")";
        }   //toString
    }   //class ManualShootParams

    public static final String WALL_SHOT = "WallShot";

    private static final TrcLookupTable.Region region =
        new TrcLookupTable.Region(0.0, new double[][] {null, null, null});

    // Keys: vision x error 7.33 removed, shooter offset +4.41 -> -4.41. Comments: new dx/dy.
    public static final TrcLookupTable shootParamsTable = new TrcLookupTable()
        //        name,                 distance,   region,         ShooterVel(RPM), TiltAngle, ToF
        // dx 25.18+1.49, dy 0.98
        .addEntry(null,                 25.8,       region,         2165.0, 5.0, 1.0)
        // dx 35.49+1.49, dy 0.98
        .addEntry(null,                 35.2,       region,         2265.0, 8.0, 1.0)
        // dx 48.49+1.49, dy 0.98
        .addEntry(WALL_SHOT,            47.5,       region,         2365.0, 12.0, 1.0)
        // dx 49.98, dy 17.35
        .addEntry(null,                 51.5,       region,         2415.0, 13.0, 1.0)
        // dx 49.98, dy 32.18
        .addEntry(null,                 58.4,       region,         2465.0, 14.0, 1.0)
        // dx 49.98, dy 46.24
        .addEntry(null,                 67.5,       region,         2540.0, 14.0, 1.0);

    public static final ManualShootParams wallShotParams =
        new ManualShootParams(WALL_SHOT, 0.0, 4, 5.0);
    // Melonbotics raw count at the min hard stop from the last pan zero calibration, survives Auto -> TeleOp.
    private static Double panZeroCalRawCount = null;

    private final Robot robot;
    private final FtcDashboard dashboard;
    private final TrcShooter shooter;
    private final FtcAnalogEncoder turretAbsEnc;
    // True once the pan position has a valid zero (Axon sync, Auto restore or zero calibration). Pan commands are
    // blocked until then because an unsynced turret angle would aim at the wrong place.
    private volatile boolean panZeroValid = false;
    private final TrcTriggerThresholdRange shootVelTrigger;
    public final TrcDiscreteValue shootMotorVelocity;
    private final TrcMotor transfer;
    // The feed/shoot timers are LoopTimers, checked every robot loop by loopTimerTask, instead of TrcTimers. TrcTimer's
    // shared timer thread can lose or delay a timer when several are set in a burst (as at the start of a feed), which
    // made the intake overlap late and the feed assist, unjam and feed timeout never fire.
    private final Object loopTimerLock = new Object();
    private final ArrayList<LoopTimer> loopTimers = new ArrayList<>();
    private final TrcTaskMgr.TaskObject loopTimerTaskObj;
    private final LoopTimer shootTimer;
    private final LoopTimer staggerTimer;
    private final LoopTimer feedTimeoutTimer;
    private final LoopTimer feedAssistTimer;
    private final LoopTimer feedUnjamTimer;
    private final LoopTimer feedGateTimer;
    private double feedGateWaitStart = 0.0;     // 0 if not waiting for the RPM gate
    // Double-shot detector: watches the flywheel RPM after a feed starts for a second dip while it is recovering.
    private final LoopTimer doubleDipTimer;
    private int doubleDipState = 0;     // 0: wait for dip, 1: falling, 2: rising, 3: done
    private double doubleDipCenter = 0.0;
    private double doubleDipMin = 0.0;
    private double doubleDipPeak = 0.0;
    // True once the shot of the current stagger feed was counted, by the trigger or by the poll, whichever saw it
    // first.
    private boolean feedShotCounted = false;
    private double feedStartTime = 0.0;
    private double preFeedRPM = 0.0;
    private final Object staggerLock = new Object();
    private boolean staggerBallLoaded = false;
    // Time the current stagger load started, 0 if none is pending. The watchdog task checks it. Guarded by staggerLock.
    private double staggerLoadStartTime = 0.0;
    private boolean staggerWatchdogRegistered = false;
    private final TrcTaskMgr.TaskObject staggerWatchdogTaskObj;
    private boolean staggerFlywheelReady = false;
    private boolean staggerFirstFeed = false;
    // Latched from Preferences.useStaggerFeed at the start of each shoot so toggling it mid-shoot can't mix paths.
    private boolean staggerFeedActive = false;

    private final ShootAction defShootAction = new ShootAction(4, 3.0);
    private ShootAction shootAction = null;

    private String tuneSubsystemName = null;
    private double prevTiltPower = 0.0;
    private double prevPanPower = 0.0;
    private boolean triggerShoot = false;
    private boolean triggerManual = false;
    private boolean shootStartedIntake = false;
    private double nextTurretDiagTime = 0.0;

    /**
     * Constructor: Creates an instance of the object.
     *
     * @param robot specifies the robot object to access other subsystems if necessary.
     */
    public Shooter(Robot robot)
    {
        super(SUBSYSTEM_NAME, NEED_ZERO_CAL);

        this.robot = robot;
        dashboard = FtcDashboard.getInstance();
        FtcShooter.Params shooterParams = new FtcShooter.Params()
            .setShootMotor1(
                ShootMotorParams.MOTOR1_NAME, ShootMotorParams.MOTOR_TYPE, ShootMotorParams.MOTOR1_INVERTED,
                ShootMotorParams.MOTOR_VOLTCOMP_ENABLED, ShootMotorParams.MOTOR_BRAKE_ENABLED);

        TrcEncoder quadEncoder = null;
        if (HAS_PAN)
        {
            if (PanMotorParams.USE_MELONBOTIC_ENC)
            {
                turretAbsEnc = new FtcAnalogEncoder(PanMotorParams.ABS_ENCODER_NAME, false);
                turretAbsEnc.setInverted(PanMotorParams.ABS_ENCODER_INVERTED);
                turretAbsEnc.setScaleAndOffset(
                    PanMotorParams.ABS_ENC_DEG_PER_COUNT, PanMotorParams.POS_OFFSET,
                    PanMotorParams.ABS_ENC_ZERO_OFFSET);
                turretAbsEnc.setUnwrapWindow(PanMotorParams.ABS_SYNC_MIN);
                // Melonbotics encoder is connected to Intake motor 2 encoder port. Robot must create Intake before
                // Shooter so that we can share the Intake's motor 2 object instead of creating a second one on the
                // same port.
                TrcMotor intakeFollower = robot.intake != null? robot.intake.motor.getFollower(0): null;
                if (intakeFollower != null)
                {
                    quadEncoder = new FtcMotorEncoder(PanMotorParams.QUAD_ENCODER_NAME, intakeFollower);
                }
                else
                {
                    // Intake does not exist, or it has no follower, use its motor 2 name directly.
                    quadEncoder = new FtcMotorEncoder(PanMotorParams.QUAD_ENCODER_NAME, Intake.Params.MOTOR2_NAME);
                }

                shooterParams.setPanMotor(
                    PanMotorParams.MOTOR_NAME, PanMotorParams.MOTOR_TYPE, PanMotorParams.MOTOR_INVERTED,
                    PanMotorParams.MOTOR_VOLTCOMP_ENABLED, PanMotorParams.MOTOR_BRAKE_ENABLED, quadEncoder,
                    PanMotorParams.QUAD_ENCODER_INVERTED,
                    new TrcShooter.PanTiltParams(
                        PanMotorParams.POWER_LIMIT, PanMotorParams.MIN_POS, PanMotorParams.MAX_POS));
            }
            else
            {
                turretAbsEnc = null;
                shooterParams.setPanMotor(
                    PanMotorParams.MOTOR_NAME, PanMotorParams.MOTOR_TYPE, PanMotorParams.MOTOR_INVERTED,
                    PanMotorParams.MOTOR_VOLTCOMP_ENABLED, PanMotorParams.MOTOR_BRAKE_ENABLED,
                    PanMotorParams.ABS_ENCODER_NAME, PanMotorParams.ABS_ENCODER_INVERTED,
                    PanMotorParams.ABS_ENCODER_WRAPPED,
                    new TrcShooter.PanTiltParams(
                        PanMotorParams.POWER_LIMIT, PanMotorParams.MIN_POS, PanMotorParams.MAX_POS));
            }

            shooterParams.setPanMotorPosPresets(PanMotorParams.POS_PRESET_TOLERANCE, PanMotorParams.posPresets);
        }
        else
        {
            turretAbsEnc = null;
        }

        if (HAS_TILT)
        {
            shooterParams.setTiltMotor(
                TiltMotorParams.MOTOR_NAME, TiltMotorParams.MOTOR_TYPE, TiltMotorParams.MOTOR_INVERTED,
                TiltMotorParams.MOTOR_VOLTCOMP_ENABLED, TiltMotorParams.MOTOR_BRAKE_ENABLED,
                TiltMotorParams.ENCODER_NAME, TiltMotorParams.ENCODER_INVERTED, TiltMotorParams.ENCODER_WRAPPED,
                new TrcShooter.PanTiltParams(
                    TiltMotorParams.POWER_LIMIT, TiltMotorParams.MIN_POS, TiltMotorParams.MAX_POS))
                .setTiltMotorPosPresets(TiltMotorParams.POS_PRESET_TOLERANCE, TiltMotorParams.posPresets);
        }

        shooter = new FtcShooter(SUBSYSTEM_NAME, shooterParams).getShooter();
        shootVelTrigger = new TrcTriggerThresholdRange(
            SUBSYSTEM_NAME + ".shootVelTrigger", shooter::getShootMotor1RPM);
        // For tuning shoot motor PID.
        shootMotorVelocity = new TrcDiscreteValue(
            SUBSYSTEM_NAME + ".motorTargetVel",
            ShootMotorParams.MIN_VEL, ShootMotorParams.MAX_VEL,
            ShootMotorParams.MIN_VEL_INC, ShootMotorParams.MAX_VEL_INC,
            ShootMotorParams.DEF_VEL, ShootMotorParams.DEF_VEL_INC);

        // Configure shoot motor.
        TrcMotor motor = shooter.getShootMotor1();
        motor.setPositionSensorScaleAndOffset(ShootMotorParams.REV_PER_COUNT, 0.0);
        motor.setVelocityPidParameters(ShootMotorParams.motorPidParams, null);

        // Configure pan motor.
        motor = shooter.getPanMotor();
        if (motor != null)
        {
            if (turretAbsEnc != null)
            {
                quadEncoder.setScaleAndOffset(
                    PanMotorParams.MELONBOTICS_DEG_PER_COUNT, PanMotorParams.POS_OFFSET, 0.0);
                motor.setPositionPidParameters(
                    PanMotorParams.USE_POS_SERVO_MODE?
                        PanMotorParams.servoPidParams: PanMotorParams.melonboticsPidParams,
                    null);
            }
            else
            {
                motor.setPositionSensorScaleAndOffset(
                    PanMotorParams.ABS_ENC_DEG_PER_COUNT, PanMotorParams.POS_OFFSET,
                    PanMotorParams.ABS_ENC_ZERO_OFFSET);
                if (motor.getEncoder() instanceof FtcAnalogEncoder)
                {
                    ((FtcAnalogEncoder) motor.getEncoder()).setUnwrapWindow(PanMotorParams.ABS_SYNC_MIN);
                }
                motor.setPositionPidParameters(
                    PanMotorParams.USE_POS_SERVO_MODE?
                        PanMotorParams.servoPidParams: PanMotorParams.absEncPidParams,
                    null);
            }

            motor.setPositionPidPowerComp(
                (m, currPower) ->
                {
                    double error = m.getPidTarget() - m.getPosition();
                    double absErr = Math.abs(error);
                    // Static friction compensation, ramped in over STATIC_FRICTION_RAMP degrees past the hold
                    // deadband so it doesn't push while holding.
                    return absErr <= PanMotorParams.HOLD_DEADBAND? 0.0:
                        Math.signum(error)*PanMotorParams.STATIC_FRICTION_POWER*
                        Math.min(1.0, (absErr - PanMotorParams.HOLD_DEADBAND)/PanMotorParams.STATIC_FRICTION_RAMP);
                });

            if (PanMotorParams.USE_POS_SERVO_MODE)
            {
                // Set the servo mode scale to convert degrees to servo logical position.
                // This is separate from motor.setPositionSensorScaleAndOffset.
                // Must precede setSoftPositionLimits, which converts the limits with this map.
                // The PWM range sets the logical scale, so it must be set before the map is calibrated.
                ((FtcServoMotor) motor).setPwmRange(
                    PanMotorParams.SERVO_MIN_PULSE_WIDTH, PanMotorParams.SERVO_MAX_PULSE_WIDTH);
                motor.setMotorSensorScaleAndOffset(
                    PanMotorParams.SERVO_DEG_PER_LOGICAL, 0.0, PanMotorParams.SERVO_FRONT_LOGICAL);
                // Simulates power limits by stepping the commanded position at powerLimit*maxSpeed.
                ((FtcServoMotor) motor).setMaxSpeed(PanMotorParams.SERVO_MAX_SPEED);
            }

            double softLimitMargin = PanMotorParams.USE_POS_SERVO_MODE? PanMotorParams.SERVO_CAL_MARGIN: 0.0;
            motor.setSoftPositionLimits(
                PanMotorParams.MIN_POS + softLimitMargin, PanMotorParams.MAX_POS - softLimitMargin, false);
        }

        // Configure tilt motor.
        motor = shooter.getTiltMotor();
        if (motor != null)
        {
            motor.setPositionSensorScaleAndOffset(
                TiltMotorParams.DEG_PER_COUNT, TiltMotorParams.POS_OFFSET, TiltMotorParams.ENC_ZERO_OFFSET);
            if (motor.getEncoder() instanceof FtcAnalogEncoder)
            {
                ((FtcAnalogEncoder) motor.getEncoder()).setUnwrapWindow(TiltMotorParams.UNWRAP_MIN_POS);
            }
            motor.setPositionPidParameters(TiltMotorParams.motorPidParams, null);
            motor.setSoftPositionLimits(TiltMotorParams.MIN_POS, TiltMotorParams.MAX_POS, false);
        }

        if (HAS_TRANSFER)
        {
            FtcMotorActuator.Params transferParams = new FtcMotorActuator.Params()
                .setMotor(
                    TransferParams.MOTOR_NAME, TransferParams.MOTOR_TYPE, TransferParams.MOTOR_INVERTED,
                    TransferParams.MOTOR_VOLTCOMP_ENABLED, TransferParams.MOTOR_BRAKE_ENABLED);
            transfer = new FtcMotorActuator(transferParams).getMotor();
        }
        else
        {
            transfer = null;
        }

        loopTimerTaskObj = TrcTaskMgr.createTask(SUBSYSTEM_NAME + ".loopTimerTask", this::loopTimerTask);
        shootTimer = new LoopTimer(SUBSYSTEM_NAME + ".shootTimer");
        staggerTimer = new LoopTimer(SUBSYSTEM_NAME + ".staggerTimer");
        feedTimeoutTimer = new LoopTimer(SUBSYSTEM_NAME + ".feedTimeoutTimer");
        feedAssistTimer = new LoopTimer(SUBSYSTEM_NAME + ".feedAssistTimer");
        feedUnjamTimer = new LoopTimer(SUBSYSTEM_NAME + ".feedUnjamTimer");
        feedGateTimer = new LoopTimer(SUBSYSTEM_NAME + ".feedGateTimer");
        doubleDipTimer = new LoopTimer(SUBSYSTEM_NAME + ".doubleDipTimer");
        staggerWatchdogTaskObj = TrcTaskMgr.createTask(
            SUBSYSTEM_NAME + ".staggerWatchdogTask", this::staggerWatchdogTask);
    }   //Shooter

    /**
     * This method returns the created shooter.
     *
     * @return created shooter.
     */
    public TrcShooter getShooter()
    {
        return shooter;
    }   //getShooter

    /**
     * This method traces the turret state for debugging: absolute angle, quadrature angle and counts, PID target and
     * power. It is throttled to TURRET_DIAG_INTERVAL.
     *
     * @param label specifies the label to identify the caller.
     */
    public void traceTurret(String label)
    {
        double currTime = TrcTimer.getCurrentTime();
        TrcMotor panMotor = shooter.getPanMotor();

        if (panMotor != null && currTime >= nextTurretDiagTime)
        {
            nextTurretDiagTime = currTime + TURRET_DIAG_INTERVAL;
            shooter.tracer.traceInfo(
                instanceName, "TurretDiag[%s] abs=%.1f, quad=%.1f, rawCount=%.0f, target=%.1f, power=%.2f",
                label, turretAbsEnc != null? turretAbsEnc.getScaledPosition(): Double.NaN, panMotor.getPosition(),
                panMotor.getEncoder() != null? panMotor.getEncoder().getRawPosition(): Double.NaN,
                panMotor.getPidTarget(), panMotor.getPower());
        }
    }   //traceTurret

    /**
     * This method traces the flywheel state for plotting the velocity dip and recovery when shooting.
     *
     * @param label specifies the label to identify the caller.
     */
    public void traceFlywheel(String label)
    {
        TrcMotor motor = shooter.getShootMotor1();
        TrcPidController velPidCtrl = motor.getVelPidCtrl();

        shooter.tracer.traceInfo(
            instanceName, "FlywheelDiag[%s] t=%.3f, rpm=%.0f, targetRpm=%.0f, power=%.2f, bangBang=%s, balls=%d",
            label, TrcTimer.getCurrentTime(), shooter.getShootMotor1RPM(), shooter.getShootMotor1TargetRPM(),
            motor.getPower(), velPidCtrl != null && velPidCtrl.isBangBangModeEnabled(),
            shootAction != null? shootAction.ballsToShoot: 0);
    }   //traceFlywheel

    /**
     * This method initializes the pan and tilt from the Axon absolute encoders. The Axon encoders read 0 until the
     * servos are powered, and the servo power injector may not power them until a servo command is sent. So this
     * method wakes the servos, waits for settled encoder readings, then syncs the pan quadrature encoder if used.
     * The analog encoders use fixed unwrap windows, so they need no reset. It must be called once during init,
     * before Target Tracking is enabled.
     */
    public void initAbsoluteEncoders()
    {
        TrcMotor panMotor = shooter.getPanMotor();
        TrcMotor tiltMotor = shooter.getTiltMotor();

        // Send a servo command to wake up the servo power injector. A pulse on any channel powers all channels, so
        // waking one servo powers all the Axon encoders. A CR servo is woken with zero power (no motion). A position
        // servo has no pulse that doesn't move it, and setPower(0.0) sends none. So pan in position servo mode is not
        // woken here: its Axon is powered by the tilt pulse, the turret stays limp, and its first command comes after
        // the sync. Tilt in position servo mode is woken by moving the hood to its min position.
        if (panMotor != null && !(panMotor instanceof TrcServoMotor))
        {
            panMotor.setPower(0.0);
        }

        if (tiltMotor instanceof TrcServoMotor)
        {
            // No power limit: stepping would start from the not-yet-valid encoder reading.
            tiltMotor.setPosition(TiltMotorParams.MIN_POS, true, null);
        }
        else if (tiltMotor != null)
        {
            tiltMotor.setPower(0.0);
        }
        else if (panMotor instanceof TrcServoMotor)
        {
            shooter.tracer.traceWarn(
                instanceName, "No tilt servo to wake the power injector, the pan Axon may stay unpowered.");
        }

        if (panMotor != null)
        {
            if (turretAbsEnc != null)
            {
                // Melonbotics: sync the quadrature encoder to the absolute encoder.
                boolean absSettled = waitForAbsEncoder("Pan", turretAbsEnc);
                double absAngle = turretAbsEnc.getScaledPosition();
                String syncType;

                if (panZeroCalRawCount != null)
                {
                    // TeleOp after Auto: hardware counts persist, restore the zero from the saved hard stop count.
                    // This doesn't need the Axon.
                    TrcEncoder panEncoder = panMotor.getEncoder();
                    panEncoder.reset(panEncoder.getRawPosition() - panZeroCalRawCount);
                    panZeroValid = true;
                    syncType = "restore";
                }
                else if (absSettled)
                {
                    panMotor.resetScaledPosition(absAngle);
                    panZeroValid = true;
                    syncType = "sync";
                }
                else
                {
                    // An unpowered Axon reads ~0, syncing to it would put the turret angle in the wrong frame.
                    // In CR mode, zero calibration can still provide the zero. Position servo mode has no zero cal.
                    shooter.tracer.traceErr(
                        instanceName, "Turret Axon not settled (injector off or unplugged?), pan is disabled%s.",
                        PanMotorParams.USE_POS_SERVO_MODE? "": " until zero calibration");
                    syncType = "NOT synced";
                }
                shooter.tracer.traceInfo(
                    instanceName, "Turret %s: absRaw=%f, absAngle=%f, quadAngle=%f",
                    syncType, turretAbsEnc.getRawPosition(), absAngle, panMotor.getPosition());
            }
            else if (panMotor.getEncoder() instanceof FtcAnalogEncoder)
            {
                // The Axon is the position sensor, so it must be valid.
                panZeroValid = waitForAbsEncoder("Pan", (FtcAnalogEncoder) panMotor.getEncoder());
                if (!panZeroValid)
                {
                    shooter.tracer.traceErr(
                        instanceName, "Turret Axon not settled (injector off or unplugged?), pan is disabled.");
                }
            }
        }

        TrcEncoder tiltEncoder = tiltMotor != null? tiltMotor.getEncoder(): null;
        if (tiltEncoder instanceof FtcAnalogEncoder)
        {
            waitForAbsEncoder("Tilt", (FtcAnalogEncoder) tiltEncoder);

            double tiltPos = tiltMotor.getPosition();
            if (tiltPos < TiltMotorParams.MIN_POS - TiltMotorParams.TILT_SANITY_MARGIN ||
                tiltPos > TiltMotorParams.MAX_POS + TiltMotorParams.TILT_SANITY_MARGIN)
            {
                shooter.tracer.traceWarn(
                    instanceName,
                    "Tilt reads %.1f deg at init, outside its travel: check hood gear mesh/zero offset.", tiltPos);
            }
        }
    }   //initAbsoluteEncoders

    /**
     * This method waits for an Axon analog encoder to report a valid and settled reading. An unpowered Axon reads 0
     * and its output ramps up after power is applied, so the reading must stay within tolerance for a settle period.
     *
     * @param name specifies the encoder name for tracing.
     * @param encoder specifies the analog encoder.
     * @return true if the reading settled, false if timed out.
     */
    private boolean waitForAbsEncoder(String name, FtcAnalogEncoder encoder)
    {
        double expiredTime = TrcTimer.getCurrentTime() + ABS_ENC_WAIT_TIMEOUT;
        double settleStartTime = 0.0;
        double refRaw = -1.0;
        double raw = 0.0;
        boolean settled = false;
        FtcOpMode opMode = FtcOpMode.getInstance();

        // Give up if Stop is pressed: stopping cuts servo power, so the Axon would never settle and this loop would
        // run to its timeout, long enough for the SDK to force stop the OpMode as stuck.
        while (!settled && TrcTimer.getCurrentTime() < expiredTime && !opMode.isStopRequested())
        {
            opMode.clearBulkCacheInManualMode();
            raw = encoder.getRawPosition();
            double currTime = TrcTimer.getCurrentTime();

            if (raw <= ABS_ENC_MIN_VALID_READING || Math.abs(raw - refRaw) > ABS_ENC_SETTLE_TOLERANCE)
            {
                // Not powered yet or still changing, restart the settle window from this reading.
                refRaw = raw;
                settleStartTime = currTime;
            }
            else if (currTime - settleStartTime >= ABS_ENC_SETTLE_TIME)
            {
                settled = true;
            }

            if (!settled)
            {
                Thread.yield();
            }
        }

        if (!settled)
        {
            if (opMode.isStopRequested())
            {
                shooter.tracer.traceInfo(instanceName, "%s abs encoder wait cancelled by Stop.", name);
            }
            else
            {
                shooter.tracer.traceWarn(
                    instanceName, "%s abs encoder not settled after %.1f sec (raw=%f).", name, ABS_ENC_WAIT_TIMEOUT,
                    raw);
            }
        }

        return settled;
    }   //waitForAbsEncoder

    //
    // Target Tracking.
    //

    /**
     * This method enables Target Tracking.
     *
     * @param trackFlywheel specifies true to track flywheel velocity, false if not.
     * @param trackTilt specifies true to track tilt position, false if not.
     * @param trackPan specifies true to track pan position, false if not.
     */
    public void enableTargetTracking(boolean trackFlywheel, boolean trackTilt, boolean trackPan)
    {
        shooter.enableTargetTracking(
            new TrcShooter.TargetTrackingParams(trackFlywheel, trackTilt, trackPan), this::getAimInfo);
    }   //enableTargetTracking

    /**
     * This method disable Target Tracking.
     */
    public void disableTargetTracking()
    {
        shooter.disableTargetTracking();
    }   //disableTargetTracking

    /**
     * This method checks if Target Tracking is enabled.
     *
     * @return true if Target Tracking is enabled, false if disabled.
     */
    public boolean isTargetTrackingEnabled()
    {
        return shooter.isTargetTrackingEnabled();
    }   //isTargetTrackingEnabled

    /**
     * This method checks if the pan position has a valid zero. Pan commands are blocked until it does.
     *
     * @return true if the pan zero is valid, false otherwise.
     */
    public boolean isPanZeroValid()
    {
        return panZeroValid;
    }   //isPanZeroValid

    /**
     * This method checks if the pan angle can be trusted, e.g. for vision localization: the pan has a valid zero and
     * is not zero calibrating. Without a pan motor, there is no turret angle to distrust.
     *
     * @return true if the pan angle is valid, false otherwise.
     */
    public boolean isPanAngleValid()
    {
        TrcMotor panMotor = shooter.getPanMotor();
        return panMotor == null || panZeroValid && !panMotor.isCalibrating();
    }   //isPanAngleValid

    /**
     * This method is called by TargetTracking task periodically to get AimInfo for tracking the target.
     * We are doing target tracking by odometry.
     *
     * @return AimInfo containing information to aim at the target.
     */
    public TrcShooter.AimInfo getAimInfo()
    {
        TrcShooter.AimInfo aimInfo = null;

        updatePanVelocity();
        TrcPose2D targetPose = getShooterToTargetPose(Dashboard.SubsystemShooter.aimByVision);
        if (targetPose != null && !isPositionValid(targetPose))
        {
            // A NaN in the pose (e.g. a bad odometry read) makes the shoot table lookup return null. Skip aiming for
            // this loop instead of crashing; the trackers keep their last targets.
            shooter.tracer.traceErr(
                instanceName, "Invalid target pose, skip aiming this loop (targetPose=%s, robotPose=%s).",
                targetPose, robot.robotBase.driveBase.getFieldPosition());
            targetPose = null;
        }

        if (targetPose != null)
        {
            TrcLookupTable.Entry shootParams =
                shootParamsTable.get(
                    Math.hypot(targetPose.x, targetPose.y), Dashboard.SubsystemShooter.interpolation);
            // Do robot motion compensation if enabled (aka SOTM).
            if (Dashboard.SubsystemShooter.useSOTM)
            {
                // Compensate for robot motion.
                TrcShooter.TargetInfo targetInfo = shooter.compensateRobotMotion(
                    robot.robotBase.driveBase,
                    PanMotorParams.TURRET_X_OFFSET, PanMotorParams.TURRET_Y_OFFSET,
                    this::getTargetInfo,
                    new TrcShooter.TargetInfo(
                        targetPose,
                        new TrcShooter.AimInfo(
                            shootParams.outputs[0], //flywheelVel
                            null, null, //compensateRobotMotion does not need panAngle
                           shootParams.outputs[1]), //tiltAngle
                        shootParams.outputs[2]),    //ToF
                    0.0, 0.0001, 15, ShootMotorParams.EXIT_DELAY);
                if (isPositionValid(targetInfo.targetPose))
                {
                    targetPose = targetInfo.targetPose;
                    shootParams = shootParamsTable.get(
                        Math.hypot(targetPose.x, targetPose.y), Dashboard.SubsystemShooter.interpolation);
                }
                else
                {
                    // E.g. a NaN robot velocity or turn rate. Aim without motion compensation for this loop.
                    shooter.tracer.traceErr(
                        instanceName, "Invalid SOTM target pose, aim without SOTM this loop (targetPose=%s).",
                        targetInfo.targetPose);
                }
            }

            double panAngle = Math.toDegrees(Math.atan2(targetPose.x, targetPose.y));
            double targetPanAngle = shooter.adjustPanAngleToAvoidCrossover(
                panAngle, PanMotorParams.MIN_POS, PanMotorParams.MAX_POS);

            // No pan angle without a valid zero, the flywheel and tilt still track.
            aimInfo = new TrcShooter.AimInfo(
                shootParams.outputs[0], null, panZeroValid? targetPanAngle: null, shootParams.outputs[1]);
            shooter.tracer.traceDebug(
                instanceName, "aimInfo=%s, distance=%f, bearing=%f",
                aimInfo, Math.hypot(targetPose.x, targetPose.y), targetPanAngle);
        }

        return aimInfo;
    }   //getAimInfo

    /**
     * This method computes the turret aiming error from the vision bearing of the target cluster. It is a diagnostic
     * for target tracking accuracy and does not change the turret or the robot pose.
     *
     * @return aim error in degrees (positive means the target is to the right of where the turret points), null if
     *         the target cluster is not visible.
     */
    public Double getVisionAimError()
    {
        Double aimError = null;

        if (robot.vision != null && robot.vision.isAprilTagWebcamVisionEnabled() &&
            robot.fieldZoneTrigger != null && robot.fieldZoneTrigger.targetHiveCluster != null)
        {
            FtcVisionAprilTag.TargetInfo targetInfo = robot.vision.getWebcamDetectedCluster(
                null, robot.fieldZoneTrigger.targetHiveCluster.name, null);
            if (targetInfo != null)
            {
                // Target position is relative to the camera. Shift it to the turret center so the bearing is
                // measured along the turret's aim line.
                TrcPose2D targetPose = targetInfo.getTargetPose();
                aimError = Math.toDegrees(
                    Math.atan2(targetPose.x, targetPose.y + PanMotorParams.CAM_DISTANCE_FROM_TURRET));
                shooter.tracer.traceInfo(
                    instanceName,
                    "AimCheck: aimError=%.2f, panAngle=%.2f, panTarget=%s, targetPose=%s, robotPose=%s, frameTime=%.3f",
                    aimError, shooter.getPanAngle(), shooter.getPanAngleTarget(), targetPose,
                    robot.robotBase.driveBase.getFieldPosition(), targetInfo.timestampSec);
            }
        }

        return aimError;
    }   //getVisionAimError

    private static final double PAN_VEL_MAX_GAP = 0.2;      // in seconds
    private static final double MAX_VISION_LATENCY = 0.3;   // in seconds
    private Double prevPanAngle = null;
    private double prevPanTime = 0.0;
    private double panVelocity = 0.0;

    /**
     * This method updates the turret angular velocity from the change in pan angle between calls. It works with
     * either the Axon absolute encoder or the Melonbotics encoder. It must be called once per tracking loop.
     */
    private void updatePanVelocity()
    {
        Double currAngle = shooter.getPanAngle();
        double currTime = TrcTimer.getNanoTime()/1_000_000_000.0;

        if (currAngle == null)
        {
            prevPanAngle = null;
            panVelocity = 0.0;
        }
        else
        {
            double deltaTime = currTime - prevPanTime;
            // Skip the first sample and samples after a long gap (e.g. tracking was off).
            panVelocity = prevPanAngle != null && deltaTime > 0.0 && deltaTime < PAN_VEL_MAX_GAP?
                (currAngle - prevPanAngle)/deltaTime: 0.0;
            prevPanAngle = currAngle;
            prevPanTime = currTime;
        }
    }   //updatePanVelocity

    /**
     * This method returns the relative target pose from the shooter by Vision or by Odometry.
     *
     * @param useVision specifies true to use Vision, false to use Odometry.
     * @return relative target pose from the shooter.
     */
    public TrcPose2D getShooterToTargetPose(boolean useVision)
    {
        TrcPose2D targetPose = null;

        if (useVision)
        {
            if (robot.vision != null && robot.vision.isAprilTagWebcamVisionEnabled() &&
                robot.fieldZoneTrigger != null && robot.fieldZoneTrigger.targetHiveCluster != null &&
                shooter.getPanMotor() != null)
            {
                FtcVisionAprilTag.TargetInfo targetInfo = robot.vision.getWebcamDetectedCluster(
                    null, robot.fieldZoneTrigger.targetHiveCluster.name, null);
                TrcPose2D camToTargetPose = targetInfo != null? targetInfo.getTargetPose(): null;

                if (camToTargetPose != null)
                {
                    // The camera is on the turret, so the detected pose is in the turret's rotated frame. Rotate it by
                    // the turret angle and shift it to the turret center, so it is in the same robot-oriented frame
                    // as the odometry path. The frame was captured earlier: estimate the turret angle at capture
                    // time from its velocity.
                    double latency = TrcUtil.clipRange(
                        TrcTimer.getNanoTime()/1_000_000_000.0 - targetInfo.timestampSec, 0.0, MAX_VISION_LATENCY);
                    double panAtFrame = shooter.getPanAngle() - panVelocity*latency;
                    TrcPose2D turretHeading = new TrcPose2D(0.0, 0.0, panAtFrame);
                    targetPose = turretHeading.addRelativePose(PanMotorParams.camPoseOnTurret)
                        .addRelativePose(camToTargetPose);
                    shooter.tracer.traceDebug(
                        instanceName, "Vision: latency=%.3f, camToTarget=%s, panAngle=%.1f, targetPose=%s",
                        latency, camToTargetPose, turretHeading.angle, targetPose);
                }
            }
        }
        // We only track target when the robot is in Shooting zone. Shooting zone is tracked only if fieldZoneTrigger
        // is enabled. If fieldZoneTrigger is not enabled, we are not tracking target and will return null.
        if (targetPose == null && robot.fieldZoneTrigger != null && robot.fieldZoneTrigger.targetFieldPose != null)
        {
            TrcPose2D robotFieldPose = robot.robotBase.driveBase.getFieldPosition();
            TrcPose2D shooterFieldPose = robotFieldPose.addRelativePose(PanMotorParams.shooterPoseOnRobot);
            targetPose = robot.fieldZoneTrigger.targetFieldPose.relativeTo(shooterFieldPose);
            shooter.tracer.traceDebug(
                instanceName, "Odometry: robotPose=%s, shooterPose=%s, targetFieldPose=%s, targetPose=%s",
                robotFieldPose, shooterFieldPose, robot.fieldZoneTrigger.targetFieldPose, targetPose);
        }

        return targetPose;
    }   //getShooterToTargetPose

    /**
     * This method is called by compensateRobotMotion to get the TargetInfo of a given target distance.
     *
     * @param targetPose specifies the targetPose for looking up TOF in the shooting table. This is used by
     *        compensateRobotMotion. This assumes the caller has acquired the goalTrackingState lock.
     * @return targetInfo with the specified targetPose.
     */
    private TrcShooter.TargetInfo getTargetInfo(TrcPose2D targetPose)
    {
        // Called by compensateRobotMotion.
        TrcLookupTable.Entry shootParams = isPositionValid(targetPose)?
            shootParamsTable.get(Math.hypot(targetPose.x, targetPose.y), Dashboard.SubsystemShooter.interpolation):
            null;

        shooter.tracer.traceDebug(instanceName, "targetPose=" + targetPose + ", shootParams=" + shootParams);
        // An invalid pose has no table entry. Return NaN values instead of crashing: compensateRobotMotion then returns
        // a NaN target pose, which getAimInfo rejects.
        return new TrcShooter.TargetInfo(
            targetPose,
            new TrcShooter.AimInfo(
                shootParams != null? shootParams.outputs[0]: Double.NaN,
                null,
                Math.toDegrees(Math.atan2(targetPose.x, targetPose.y)),
                shootParams != null? shootParams.outputs[1]: Double.NaN),
            shootParams != null? shootParams.outputs[2]: Double.NaN);
    }   //getTargetInfo

    /**
     * This method checks if the X and Y of a pose are valid numbers (not NaN or infinite). The shoot table lookup
     * returns null for a NaN distance.
     *
     * @param pose specifies the pose to check.
     * @return true if X and Y are valid numbers, false otherwise.
     */
    private static boolean isPositionValid(TrcPose2D pose)
    {
        return !Double.isNaN(pose.x) && !Double.isInfinite(pose.x) && !Double.isNaN(pose.y) &&
               !Double.isInfinite(pose.y);
    }   //isPositionValid

    /**
     * This method is called to transfer the game piece into the shooter, typically when TrcShooter has reached shooting
     * velocity and Pan/Tilt have aimed at the target and ready to shoot.
     *
     * @param owner specifies the owner that acquired the subsystem ownerships.
     * @param completionEvent specifies the event to signal when shooting is done, can be null.
     * @param context specifies ShootAction passed to the ShootOp method, can be null if not provided in which case
     *                the default ShootAction is used.
     */
    public void shoot(String owner, TrcEvent completionEvent, Object context)
    {
        if (completionEvent != null)
        {
            completionEvent.clear();
        }

        if (transfer != null)
        {
            shootAction = context != null? ((ShootAction) context).clone(): defShootAction.clone();
            shootAction.owner = owner;
            shootAction.completionEvent = completionEvent;
            shooter.tracer.traceInfo(instanceName, "shootAction" + shootAction);

            staggerFeedActive = RobotParams.Preferences.useStaggerFeed && shootAction.useStaggerFeed;
            armDipTrigger();
            if (shootAction.timeout > 0.0)
            {
                shootTimer.set(shootAction.timeout, this::shootTimedout);
            }
            if (staggerFeedActive)
            {
                // Stagger feed: pulse the intake first to bring the first ball up to the gate, then the transfer
                // feeds it (see resumeStaggerIfReady). The flywheel is already on target when the shoot starts.
                startStaggerFirstLoad();
            }
            else
            {
                startIntakeForShoot();
                transfer.setPower(
                    owner, 0.0, TransferParams.TRANSFER_POWER, 0.0, null);
            }
            shooter.tracer.traceInfo(SUBSYSTEM_NAME, "Shooting: ballsRemaining=" + shootAction.ballsToShoot);
        }
        else if (completionEvent != null)
        {
            shooter.tracer.traceInfo(instanceName, "There is no transfer, signal completion anyway.");
            completionEvent.signal();
        }
    }   //shoot

    /**
     * This method turns on the intake if it is off, so balls keep feeding up while shooting.
     */
    private void startIntakeForShoot()
    {
        if (robot.intake != null && robot.intake.getPower() == 0.0)
        {
            robot.intake.setPower(Intake.Params.INTAKE_POWER);
            shootStartedIntake = true;
            shooter.tracer.traceInfo(instanceName, "Shooting: intake and first stage on.");
        }
    }   //startIntakeForShoot

    /**
     * This method turns off the intake if shooting turned it on.
     */
    private void stopIntakeForShoot()
    {
        if (shootStartedIntake)
        {
            shootStartedIntake = false;
            if (robot.intake != null)
            {
                robot.intake.cancel();
                shooter.tracer.traceInfo(instanceName, "Shooting done: intake and first stage off.");
            }
        }
    }   //stopIntakeForShoot

    /**
     * This method returns the flywheel target RPM, or the measured RPM if there is no target. The trigger bands are
     * centered on the target because the measured RPM is quantized and can read high or low.
     *
     * @return flywheel RPM to center the trigger bands on.
     */
    private double getShootCenterRPM()
    {
        double flywheelRPM = shooter.getShootMotor1TargetRPM();

        return flywheelRPM > 0.0? flywheelRPM: shooter.getShootMotor1RPM();
    }   //getShootCenterRPM

    /**
     * This method arms the "flywheel is back up to speed" detector. It fires once the flywheel velocity stays within
     * +/-VEL_RECOVER_TOLERANCE of the target, and resumes the transfer.
     */
    private void armRecoverTrigger()
    {
        double flywheelRPM = getShootCenterRPM();

        shootVelTrigger.disableTrigger();
        shootVelTrigger.setTrigger(
            flywheelRPM - ShootMotorParams.VEL_RECOVER_TOLERANCE,
            flywheelRPM + ShootMotorParams.VEL_RECOVER_TOLERANCE,
            ShootMotorParams.VEL_TRIGGER_SETTLING);
        shootVelTrigger.enableTrigger(TrcTrigger.TriggerMode.OnActive, this::resumeTransfer);
    }   //armRecoverTrigger

    /**
     * This method (re)arms the ball-shot detector. It fires when the flywheel velocity exits the band of
     * +/-VEL_TRIGGER_THRESHOLD around the target (i.e. a ball went through). It is armed fresh for every ball so no
     * stale trigger state can carry over from the previous ball.
     */
    private void armDipTrigger()
    {
        double flywheelRPM = getShootCenterRPM();

        shootVelTrigger.disableTrigger();
        shootVelTrigger.setTrigger(
            flywheelRPM - ShootMotorParams.VEL_TRIGGER_THRESHOLD,
            flywheelRPM + ShootMotorParams.VEL_TRIGGER_THRESHOLD,
            ShootMotorParams.VEL_TRIGGER_SETTLING);
        shootVelTrigger.enableTrigger(TrcTrigger.TriggerMode.OnInactive, this::velTriggerCallback);
    }   //armDipTrigger

    /**
     * This method is called when the flywheel velocity drops below the threshold, i.e. a ball was shot. It is also
     * called by shootTimedout and cancelShootAction with canceled set to true.
     *
     * @param context specifies the trigger state (not used).
     * @param canceled specifies true if the shoot is canceled, false it's a ball-shot trigger event.
     */
    private void velTriggerCallback(Object context, boolean canceled)
    {
        if (!canceled && staggerFeedActive && !claimFeedShot())
        {
            // This feed's shot was already counted by the other detector.
            return;
        }

        if (shootAction != null)
        {
            // A ball was detected (or we are ending), so the no-ball watchdog is not needed.
            feedTimeoutTimer.cancel();
            feedAssistTimer.cancel();
            feedUnjamTimer.cancel();
            shooter.tracer.traceInfo(
                instanceName, "Shot trigger (canceled=%s): rpm=%.0f, rpmAtFeedStart=%.0f, target=%.0f, " +
                "feedToTrigger=%.3fs, ballsRemainingBefore=%d.",
                canceled, shooter.getShootMotor1RPM(), preFeedRPM, shooter.getShootMotor1TargetRPM(),
                TrcTimer.getCurrentTime() - feedStartTime, shootAction.ballsToShoot);
            if (canceled || --shootAction.ballsToShoot <= 0)
            {
                // We are done either because we are canceled or we shot the specified number of balls.
                endShoot(canceled);
            }
            else
            {
                // A ball was shot and the flywheel dropped out of range. Hold the next ball until it recovers.
                if (staggerFeedActive)
                {
                    startStaggerLoad();
                }
                else if (RobotParams.Preferences.useShootRecovery)
                {
                    holdTransferUntilReady();
                }
                else
                {
                    // No recovery wait: keep the transfer running and re-arm the detector for the next ball.
                    armDipTrigger();
                }
                if (RobotParams.Preferences.useBangBangMode)
                {
                    // Recover with Bang-Bang.
                    shooter.shootMotor1.getVelPidCtrl().enableBangBangMode(
                        ShootMotorParams.BANGBANG_LOW_POWER, ShootMotorParams.BANGBANG_HIGH_POWER,
                        ShootMotorParams.BANGBANG_EXIT_ERROR / 60.0);   // The PID controller works in RPS.
                }
            }
        }
    }   //velTriggerCallback

    /**
     * This method claims the shot of the current stagger feed. The dip trigger and the RPM poll both watch for it, so
     * whichever sees it first counts it and the other one is ignored.
     *
     * @return true if the caller claimed the shot and must count it, false if it was already counted.
     */
    private boolean claimFeedShot()
    {
        synchronized (staggerLock)
        {
            boolean claimed = !feedShotCounted;

            feedShotCounted = true;
            return claimed;
        }
    }   //claimFeedShot

    /**
     * This method ends the shoot: it stops the detectors, timers, transfer and intake, and signals the completion
     * event.
     *
     * @param canceled specifies true if the shoot was canceled, false if all the balls were shot.
     */
    private void endShoot(boolean canceled)
    {
        ShootAction action = shootAction;

        if (action != null)
        {
            shootVelTrigger.disableTrigger();
            if (RobotParams.Preferences.useBangBangMode)
            {
                shooter.shootMotor1.getVelPidCtrl().disableBangBangMode();
            }
            shootTimer.cancel();
            resetStaggerState();
            feedTimeoutTimer.cancel();
            feedAssistTimer.cancel();
            feedUnjamTimer.cancel();
            stopTransfer(action.owner);
            stopIntakeForShoot();
            // Don't cancel shooter if GoalTracking is enabled.
            if (!shooter.isTargetTrackingEnabled())
            {
                shooter.cancel();
            }

            if (action.completionEvent != null)
            {
                if (canceled)
                {
                    action.completionEvent.cancel();
                }
                else
                {
                    action.completionEvent.signal();
                }
                action.completionEvent = null;
            }
            shootAction = null;
        }
    }   //endShoot

    /**
     * This method is called after a ball is shot and more balls remain. It stops the transfer, then waits for the
     * flywheel velocity to be back at target before resuming it. Only the flywheel velocity is waited on (not
     * pan/tilt) so the hold can never get stuck on turret position.
     */
    private void holdTransferUntilReady()
    {
        if (transfer != null && shootAction != null)
        {
            shooter.tracer.traceInfo(instanceName, "Ball shot, holding transfer until flywheel is back on target.");
            transfer.cancel();
            armRecoverTrigger();
        }
    }   //holdTransferUntilReady

    /**
     * This method is called when the flywheel velocity is back at target after shooting a ball. It resumes the
     * transfer to feed the next ball.
     *
     * @param context specifies the trigger state (not used).
     * @param canceled specifies true if the trigger was canceled.
     */
    private void resumeTransfer(Object context, boolean canceled)
    {
        if (staggerFeedActive)
        {
            shooter.tracer.traceInfo(
                instanceName, "Stagger: flywheel back on target (canceled=%s, rpm=%.0f).",
                canceled, shooter.getShootMotor1RPM());
            if (!canceled && shootAction != null)
            {
                synchronized (staggerLock)
                {
                    staggerFlywheelReady = true;
                }
                resumeStaggerIfReady();
            }
            return;
        }

        if (!canceled && shootAction != null && transfer != null)
        {
            shooter.tracer.traceInfo(instanceName, "Shooter back on target, resuming transfer.");
            transfer.setPower(shootAction.owner, 0.0, TransferParams.TRANSFER_POWER, 0.0, null);
            shooter.tracer.traceInfo(SUBSYSTEM_NAME, "ResumeShooting: ballsRemaining=" + shootAction.ballsToShoot);
            // Shooter is on target now, so arm the detector for the next ball.
            armDipTrigger();
        }
    }   //resumeTransfer

    /**
     * This method cancels the stagger timer and clears the stagger flags so no stale state or late timer callback
     * carries over to the next shoot.
     */
    private void resetStaggerState()
    {
        boolean unregister;

        staggerTimer.cancel();
        doubleDipTimer.cancel();
        feedGateTimer.cancel();
        synchronized (staggerLock)
        {
            feedGateWaitStart = 0.0;
            staggerBallLoaded = false;
            staggerFlywheelReady = false;
            staggerFirstFeed = false;
            staggerLoadStartTime = 0.0;
            unregister = staggerWatchdogRegistered;
            staggerWatchdogRegistered = false;
        }

        if (unregister)
        {
            staggerWatchdogTaskObj.unregisterTask();
        }
    }   //resetStaggerState

    /**
     * This method starts the stagger feed for the first ball. It pulses the intake to bring the ball up to the gate.
     * The flywheel is already on target at this point, so the transfer starts as soon as the load time expires.
     */
    private void startStaggerFirstLoad()
    {
        synchronized (staggerLock)
        {
            staggerBallLoaded = false;
            staggerFlywheelReady = true;
            staggerFirstFeed = true;
        }
        if (ShootMotorParams.STAGGER_FIRST_LOAD_TIME <= 0.0)
        {
            // The first ball is already at the gate, any intake pulse packs the second ball against it.
            synchronized (staggerLock)
            {
                staggerBallLoaded = true;
            }
            resumeStaggerIfReady();
            return;
        }
        if (robot.intake != null)
        {
            robot.intake.setPower(Intake.Params.INTAKE_POWER);
            shootStartedIntake = true;
        }
        staggerTimer.set(ShootMotorParams.STAGGER_FIRST_LOAD_TIME, this::staggerLoadDone);
    }   //startStaggerFirstLoad

    /**
     * This method is called after a ball is shot and more balls remain (stagger feed). It stops the transfer and runs
     * the intake to load the next ball up to the gate while the flywheel recovers. The transfer resumes once both
     * the ball is loaded and the flywheel is back on target.
     */
    private void startStaggerLoad()
    {
        if (transfer != null && shootAction != null)
        {
            shooter.tracer.traceInfo(
                instanceName, "Ball shot, loading next ball while the flywheel recovers (rpm=%.0f, target=%.0f, " +
                "ballsRemaining=%d).",
                shooter.getShootMotor1RPM(), shooter.getShootMotor1TargetRPM(), shootAction.ballsToShoot);
            transfer.cancel();
            synchronized (staggerLock)
            {
                staggerBallLoaded = false;
                staggerFlywheelReady = false;
                staggerLoadStartTime = TrcTimer.getCurrentTime();
            }
            startStaggerWatchdog();
            if (robot.intake != null)
            {
                robot.intake.setPower(Intake.Params.INTAKE_POWER);
                shootStartedIntake = true;
            }
            staggerTimer.set(ShootMotorParams.STAGGER_LOAD_TIME, this::staggerLoadDone);
            armRecoverTrigger();
        }
    }   //startStaggerLoad

    /**
     * This method is called when the stagger load time has expired, i.e. the next ball is at the gate.
     *
     * @param context specifies the timer context (not used).
     * @param canceled specifies true if the timer was canceled.
     */
    private void staggerLoadDone(Object context, boolean canceled)
    {
        shooter.tracer.traceInfo(
            instanceName, "Stagger: next ball loaded (canceled=%s, rpm=%.0f).", canceled, shooter.getShootMotor1RPM());
        if (!canceled && shootAction != null)
        {
            synchronized (staggerLock)
            {
                staggerBallLoaded = true;
                staggerLoadStartTime = 0.0;
            }
            resumeStaggerIfReady();
        }
    }   //staggerLoadDone

    /**
     * This method registers the stagger watchdog task if it is not already registered. The task runs every loop and
     * does not depend on TrcTimer, so it still works if the stagger load timer is lost.
     */
    private void startStaggerWatchdog()
    {
        boolean register;

        synchronized (staggerLock)
        {
            register = !staggerWatchdogRegistered;
            staggerWatchdogRegistered = true;
        }

        if (register)
        {
            staggerWatchdogTaskObj.registerTask(TrcTaskMgr.TaskType.PRE_PERIODIC_TASK);
        }
    }   //startStaggerWatchdog

    /**
     * This method is called periodically while the stagger watchdog is registered. If the stagger load timer should
     * have fired by now but didn't (a lost timer), it cancels that timer and loads the next ball anyway.
     *
     * @param taskType specifies the task type (not used).
     * @param runMode specifies the robot run mode (not used).
     * @param slowPeriodicLoop specifies true if it is running the slow periodic loop (not used).
     */
    private void staggerWatchdogTask(TrcTaskMgr.TaskType taskType, TrcRobot.RunMode runMode, boolean slowPeriodicLoop)
    {
        boolean expired = false;
        double elapsed = 0.0;

        synchronized (staggerLock)
        {
            if (staggerLoadStartTime > 0.0 && !staggerBallLoaded && shootAction != null)
            {
                elapsed = TrcTimer.getCurrentTime() - staggerLoadStartTime;
                if (elapsed >= ShootMotorParams.STAGGER_LOAD_TIME + ShootMotorParams.STAGGER_LOAD_WATCHDOG_GRACE)
                {
                    staggerLoadStartTime = 0.0;
                    expired = true;
                }
            }
        }

        if (expired)
        {
            shooter.tracer.traceWarn(
                instanceName, "Stagger load timer did not fire after %.3fs (lost timer?), loading the next ball now.",
                elapsed);
            // Cancel the stale timer so it can't fire late and mark a later ball as loaded.
            staggerTimer.cancel();
            staggerLoadDone(null, false);
        }
    }   //staggerWatchdogTask

    /**
     * This method stops the intake and feeds the next ball with the transfer if the next ball is loaded and the
     * flywheel is back on target. Otherwise it does nothing and the other condition will call it later.
     */
    private void resumeStaggerIfReady()
    {
        boolean ready;
        boolean firstFeed = false;
        boolean gated = false;

        synchronized (staggerLock)
        {
            ready = staggerBallLoaded && staggerFlywheelReady;
            if (ready && ShootMotorParams.STAGGER_FEED_RPM_TOLERANCE > 0.0 && shootAction != null)
            {
                double now = TrcTimer.getCurrentTime();

                if (Math.abs(shooter.getShootMotor1RPM() - getShootCenterRPM()) >
                    ShootMotorParams.STAGGER_FEED_RPM_TOLERANCE)
                {
                    // Not at the same starting speed yet (probably overshooting), wait a little.
                    if (feedGateWaitStart == 0.0)
                    {
                        feedGateWaitStart = now;
                    }
                    if (now - feedGateWaitStart < ShootMotorParams.STAGGER_FEED_GATE_MAX_WAIT)
                    {
                        ready = false;
                        gated = true;
                    }
                }
            }

            if (ready)
            {
                feedGateWaitStart = 0.0;
                firstFeed = staggerFirstFeed;
                staggerFirstFeed = false;
                staggerBallLoaded = false;
                staggerFlywheelReady = false;
            }
        }

        if (gated)
        {
            feedGateTimer.cancel();
            feedGateTimer.set(ShootMotorParams.STAGGER_FEED_GATE_POLL, this::feedGateRecheck);
        }

        if (ready && shootAction != null && transfer != null)
        {
            feedStartTime = TrcTimer.getCurrentTime();
            preFeedRPM = shooter.getShootMotor1RPM();
            shooter.tracer.traceInfo(
                instanceName, "Ball loaded and flywheel on target, feeding next ball (first=%s, rpm=%.0f, " +
                "target=%.0f, ballsRemaining=%d, power=%.2f).",
                firstFeed, preFeedRPM, shooter.getShootMotor1TargetRPM(), shootAction.ballsToShoot,
                firstFeed? ShootMotorParams.STAGGER_FIRST_FEED_POWER: ShootMotorParams.STAGGER_FEED_POWER);
            transfer.setPower(
                shootAction.owner, 0.0,
                firstFeed? ShootMotorParams.STAGGER_FIRST_FEED_POWER: ShootMotorParams.STAGGER_FEED_POWER, 0.0, null);
            armDipTrigger();
            startDoubleDipWatch();
            feedTimeoutTimer.set(
                firstFeed? ShootMotorParams.STAGGER_FIRST_FEED_TIMEOUT: ShootMotorParams.STAGGER_FEED_TIMEOUT,
                this::feedTimedOut);
            feedAssistTimer.set(ShootMotorParams.STAGGER_FEED_ASSIST_DELAY, this::feedAssist);
            if (ShootMotorParams.STAGGER_FEED_UNJAM_DELAY > 0.0)
            {
                feedUnjamTimer.set(ShootMotorParams.STAGGER_FEED_UNJAM_DELAY, this::feedUnjam);
            }
            if (firstFeed)
            {
                // No overlap on the first ball: the intake would push the second ball up with it.
                if (robot.intake != null)
                {
                    robot.intake.cancel();
                }
            }
            else
            {
                // Intake keeps pushing the ball into the transfer wheel for a short time before stopping.
                if (ShootMotorParams.STAGGER_FEED_INTAKE_OVERLAP > 0.0)
                {
                    staggerTimer.set(ShootMotorParams.STAGGER_FEED_INTAKE_OVERLAP, this::staggerOverlapDone);
                }
                else if (robot.intake != null)
                {
                    robot.intake.cancel();
                }
            }
        }
    }   //resumeStaggerIfReady

    /**
     * This method is called while a feed is waiting for the flywheel RPM to be within range of the target. It checks
     * again and starts the feed if it is ready.
     *
     * @param context specifies the timer context (not used).
     * @param canceled specifies true if the timer was canceled.
     */
    private void feedGateRecheck(Object context, boolean canceled)
    {
        if (!canceled && shootAction != null)
        {
            resumeStaggerIfReady();
        }
    }   //feedGateRecheck

    /**
     * This method starts watching the flywheel RPM for a double shot (two balls leaving together). It is called
     * when a feed starts.
     */
    private void startDoubleDipWatch()
    {
        synchronized (staggerLock)
        {
            feedShotCounted = false;
        }
        if (ShootMotorParams.DOUBLE_DIP_DROP > 0.0)
        {
            doubleDipTimer.cancel();
            synchronized (staggerLock)
            {
                doubleDipState = 0;
                doubleDipCenter = getShootCenterRPM();
            }
            doubleDipTimer.set(ShootMotorParams.DOUBLE_DIP_POLL, this::doubleDipPoll);
        }
    }   //startDoubleDipWatch

    /**
     * This method samples the flywheel RPM. It follows the dip (falling), the recovery (rising) and looks for a
     * second dip before the flywheel is back on target. If it sees one, a second ball left, so it counts it.
     *
     * @param context specifies the timer context (not used).
     * @param canceled specifies true if the timer was canceled.
     */
    private void doubleDipPoll(Object context, boolean canceled)
    {
        if (!canceled && shootAction != null)
        {
            double rpm = shooter.getShootMotor1RPM();
            boolean detected = false;
            boolean done = false;
            boolean firstDip = false;

            synchronized (staggerLock)
            {
                switch (doubleDipState)
                {
                    case 0:
                        if (rpm <= doubleDipCenter - ShootMotorParams.VEL_TRIGGER_THRESHOLD)
                        {
                            doubleDipState = 1;
                            doubleDipMin = rpm;
                            firstDip = true;
                        }
                        break;

                    case 1:
                        doubleDipMin = Math.min(doubleDipMin, rpm);
                        if (rpm >= doubleDipMin + ShootMotorParams.DOUBLE_DIP_RISE)
                        {
                            doubleDipState = 2;
                            doubleDipPeak = rpm;
                        }
                        break;

                    case 2:
                        doubleDipPeak = Math.max(doubleDipPeak, rpm);
                        if (rpm >= doubleDipCenter - ShootMotorParams.VEL_RECOVER_TOLERANCE)
                        {
                            // Back on target, a ripple from here on is not a ball.
                            doubleDipState = 3;
                        }
                        else if (doubleDipPeak - rpm >= ShootMotorParams.DOUBLE_DIP_DROP)
                        {
                            doubleDipState = 3;
                            detected = true;
                        }
                        break;

                    default:
                        break;
                }
                done = doubleDipState == 3;
            }

            if (firstDip && !feedShotCounted)
            {
                // The dip trigger has not reported this ball yet. Count it here (the callback ignores it if the trigger
                // wins the race).
                shooter.tracer.traceInfo(instanceName, "Shot seen by the RPM poll (rpm=%.0f).", rpm);
                velTriggerCallback(null, false);
            }

            if (detected)
            {
                ShootAction action = shootAction;

                if (action != null)
                {
                    action.ballsToShoot--;
                    shooter.tracer.traceInfo(
                        instanceName, "Double shot: second dip while recovering (rpm=%.0f, min=%.0f, peak=%.0f), " +
                        "counting an extra ball, ballsRemaining=%d.",
                        rpm, doubleDipMin, doubleDipPeak, action.ballsToShoot);
                    if (action.ballsToShoot <= 0)
                    {
                        endShoot(false);
                    }
                }
            }
            else if (!done && shootAction != null)
            {
                doubleDipTimer.set(ShootMotorParams.DOUBLE_DIP_POLL, this::doubleDipPoll);
            }
        }
    }   //doubleDipPoll

    /**
     * This method is called when no ball was detected a while after a feed started. The ball is probably sitting
     * below the gate or stalled, so run the intake to push it up. The intake stops when the shot is detected.
     *
     * @param context specifies the timer context (not used).
     * @param canceled specifies true if the timer was canceled.
     */
    private void feedAssist(Object context, boolean canceled)
    {
        if (!canceled && shootAction != null && robot.intake != null)
        {
            shooter.tracer.traceInfo(
                instanceName, "No ball detected %.3fs after feeding, running intake to push the ball up (rpm=%.0f).",
                TrcTimer.getCurrentTime() - feedStartTime, shooter.getShootMotor1RPM());
            robot.intake.setPower(Intake.Params.INTAKE_POWER);
            shootStartedIntake = true;
            if (transfer != null)
            {
                // The ball is stalled at the gentle feed power, so give it full power. A stalled ball has not
                // reached the wheel yet, so there is no double-shot risk.
                transfer.setPower(shootAction.owner, 0.0, TransferParams.TRANSFER_POWER, 0.0, null);
            }
        }
    }   //feedAssist

    /**
     * This method is called when no ball was detected a long time after a feed started even after the assist, i.e.
     * the ball is probably wedged. It briefly reverses the transfer and intake to free it. feedUnjamDone then
     * feeds again at full power.
     *
     * @param context specifies the timer context (not used).
     * @param canceled specifies true if the timer was canceled.
     */
    private void feedUnjam(Object context, boolean canceled)
    {
        if (!canceled && shootAction != null && transfer != null)
        {
            shooter.tracer.traceInfo(
                instanceName, "No ball detected %.3fs after feeding, reversing to free a wedged ball (rpm=%.0f).",
                TrcTimer.getCurrentTime() - feedStartTime, shooter.getShootMotor1RPM());
            transfer.setPower(shootAction.owner, 0.0, -TransferParams.TRANSFER_POWER, 0.0, null);
            if (robot.intake != null)
            {
                robot.intake.setPower(Intake.Params.EJECT_POWER);
                shootStartedIntake = true;
            }
            feedUnjamTimer.set(ShootMotorParams.STAGGER_UNJAM_TIME, this::feedUnjamDone);
        }
    }   //feedUnjam

    /**
     * This method is called when the unjam reverse time has expired. It feeds the ball again at full power with
     * the intake pushing.
     *
     * @param context specifies the timer context (not used).
     * @param canceled specifies true if the timer was canceled.
     */
    private void feedUnjamDone(Object context, boolean canceled)
    {
        if (!canceled && shootAction != null && transfer != null)
        {
            shooter.tracer.traceInfo(instanceName, "Unjam done, feeding again at full power.");
            transfer.setPower(shootAction.owner, 0.0, TransferParams.TRANSFER_POWER, 0.0, null);
            if (robot.intake != null)
            {
                robot.intake.setPower(Intake.Params.INTAKE_POWER);
                shootStartedIntake = true;
            }
        }
    }   //feedUnjamDone

    /**
     * This method is called when no ball was detected after a feed started, i.e. there are no balls left or the ball
     * jammed. It ends the shoot.
     *
     * @param context specifies the timer context (not used).
     * @param canceled specifies true if the timer was canceled.
     */
    private void feedTimedOut(Object context, boolean canceled)
    {
        if (!canceled && shootAction != null)
        {
            shooter.tracer.traceWarn(
                instanceName, "No ball detected %.3fs after feeding, ending shoot (rpm=%.0f, rpmAtFeedStart=%.0f, " +
                "target=%.0f, ballsRemaining=%d).",
                TrcTimer.getCurrentTime() - feedStartTime, shooter.getShootMotor1RPM(), preFeedRPM,
                shooter.getShootMotor1TargetRPM(), shootAction.ballsToShoot);
            velTriggerCallback(null, true);
        }
    }   //feedTimedOut

    /**
     * This method is called when the intake overlap during a stagger feed has expired. It stops the intake.
     *
     * @param context specifies the timer context (not used).
     * @param canceled specifies true if the timer was canceled.
     */
    private void staggerOverlapDone(Object context, boolean canceled)
    {
        if (!canceled && shootAction != null && robot.intake != null)
        {
            shooter.tracer.traceInfo(instanceName, "Stagger: intake overlap done, intake off.");
            robot.intake.cancel();
        }
    }   //staggerOverlapDone

    /**
     * This method is called when the shoot action timed out.
     *
     * @param context specifies the trigger state (not used).
     * @param canceled specifies true if the trigger is canceled, false it's a trigger event.
     */
    private void shootTimedout(Object context, boolean canceled)
    {
        if (!canceled)
        {
            // Timed out, cancel the shoot action.
            velTriggerCallback(null, true);
        }
    }   //shootTimedout

    /**
     * This method checks if the flywheel is commanded to run.
     *
     * @return true if the flywheel has a non-zero target velocity, false otherwise.
     */
    private boolean isFlywheelOn()
    {
        return shooter.getShootMotor1TargetRPM() > 0.0;
    }   //isFlywheelOn

    /**
     * This method stops the transfer. If the flywheel is not running, it backs off the transfer briefly so that no
     * ball is left pressed against the flywheel, which would otherwise shoot out before the flywheel is up to speed.
     *
     * @param owner specifies the owner ID to check if the caller has ownership of the transfer, null if none.
     */
    public void stopTransfer(String owner)
    {
        if (transfer != null)
        {
            transfer.cancel();
//            if (isFlywheelOn())
//            {
//                transfer.cancel();
//            }
//            else
//            {
//                // Flywheel is off: back off so no ball is left pressed against the flywheel.
//                transfer.setPower(owner, 0.0, -TransferParams.BACKOFF_POWER, TransferParams.BACKOFF_TIME, null);
//            }
        }
    }   //stopTransfer

    /**
     * This method cancels the shoot action in progress if any. It does not change Target Tracking.
     */
    public void cancelShootAction()
    {
        if (shootAction != null)
        {
            velTriggerCallback(null, true);
        }
    }   //cancelShootAction

    /**
     * This method starts the manual shoot. It does not use target tracking. Optionally, the turret is locked at a
     * fixed angle by its PID and is not waited on, so a misbehaving turret can't block the shot. The flywheel and
     * tilt use one shoot table row and the shot waits for both to be on target. Then it runs the normal shoot
     * (velocity recovery between balls etc.). It is toggled off with cancelManualShoot.
     * Note: target tracking is turned off during the shot and the previous tracking mode is restored when the shot is
     * done or canceled.
     *
     * @param manualShootParams specifies the manual shoot parameters.
     */
    private void startManualShoot(ManualShootParams manualShootParams)
    {
        final TrcShooter.TargetTrackingParams savedTrackingParams = shooter.getTargetTrackingParams();
        // Make sure target tracking isn't fighting us for the turret.
        if (isTargetTrackingEnabled())
        {
            disableTargetTracking();
        }

        TrcLookupTable.Entry shootParams = shootParamsTable.get(manualShootParams.shootTableEntryName);
        TrcEvent shootDoneEvent = new TrcEvent(instanceName + ".shootDone");
        Double shootOffDelay =
            savedTrackingParams != null && savedTrackingParams.trackFlywheelVel? null: ShootMotorParams.OFF_DELAY;
        shootDoneEvent.setCallback(
            (ctxt, canceled) ->
            {
                if (savedTrackingParams != null)
                {
                    shooter.enableTargetTracking(savedTrackingParams, this::getAimInfo);
                }
            },
            null);
        // Flywheel and tilt only (pan is null so it is not waited on). Turn the flywheel off OFF_DELAY after shooting,
        // unless the restored tracking mode tracks the flywheel.
        shooter.aimShooter(
            instanceName, shootParams.outputs[0], null, null, shootParams.outputs[1], shootDoneEvent, 0.0,
            this::shoot, manualShootParams.shootAction, shootOffDelay);
        // Lock the turret at the fixed angle with its PID.
        if (manualShootParams.panAngle != null)
        {
            if (panZeroValid)
            {
                shooter.setPanAngle(instanceName, manualShootParams.panAngle);
            }
            else
            {
                shooter.tracer.traceWarn(instanceName, "Pan zero is not valid, turret not locked.");
            }
        }
        shooter.tracer.traceInfo(
            instanceName,
            ">>>>> Manual Shoot (rpm=" + shootParams.outputs[0] +
            ", tilt=" + shootParams.outputs[1] +
            ", pan=" + manualShootParams.panAngle + ")");
    }   //startManualShoot

    /**
     * This method cancels a manual shoot operation. In addition to canceling the shooter, it must also stop the
     * transfer, since TrcShooter knows nothing about it and a manual shoot has no ShootAction to stop it.
     */
    private void cancelManualShoot()
    {
        shooter.cancel(instanceName);
        shootVelTrigger.disableTrigger();
        shooter.shootMotor1.getVelPidCtrl().disableBangBangMode();
        shootTimer.cancel();
        resetStaggerState();
        feedTimeoutTimer.cancel();
        feedAssistTimer.cancel();
        feedUnjamTimer.cancel();
        shootAction = null;
        if (transfer != null)
        {
            stopTransfer(null);
        }
        stopIntakeForShoot();
    }   //cancelManualShoot

    /**
     * This method computes the camera pose on the robot given the turret heading.
     *
     * @param turretAngleDeg specifies the turret heading in degrees.
     * @return camera pose relative to the robot center.
     */
    public TrcPose2D getRobotToCamPose(double turretAngleDeg)
    {
        TrcPose2D turretPoseOnRobot =
            new TrcPose2D(PanMotorParams.shooterPoseOnRobot.x, PanMotorParams.shooterPoseOnRobot.y, turretAngleDeg);
        return turretPoseOnRobot.addRelativePose(PanMotorParams.camPoseOnTurret);
    }   //getRobotToCamPose

    /**
     * This method returns the Robot Field position adjusted by the camera position on the robot's turret.
     *
     * @param camFieldPose specifies the camera's field position from Vision.
     * @return robot's field position.
     */
    public TrcPose2D adjustRobotFieldPosition(TrcPose2D camFieldPose)
    {
        TrcPose2D robotFieldPose = null;

        if (camFieldPose != null)
        {
            Double panAngle = shooter.getPanAngle();
            // No pan motor means the camera faces forward.
            double turretAngleDeg = panAngle != null? panAngle: 0.0;

            TrcPose2D camPoseOnRobot = getRobotToCamPose(turretAngleDeg);
            robotFieldPose = camFieldPose.addRelativePose(camPoseOnRobot.inverse());
            shooter.tracer.traceDebug(
                instanceName, "turretAngle=%f, camFieldPose=%s, camPoseOnRobot=%s, robotFieldPose=%s",
                turretAngleDeg, camFieldPose, camPoseOnRobot, robotFieldPose);
        }

        return robotFieldPose;
    }   //adjustRobotFieldPosition

    //
    // Implements TrcSubsystem abstract methods.
    //

    /**
     * This method cancels any pending operations.
     */
    @Override
    public void cancel()
    {
        triggerShoot = false;
        shooter.cancel();
        if (transfer != null)
        {
            shootTimer.cancel();
            resetStaggerState();
            feedTimeoutTimer.cancel();
            feedAssistTimer.cancel();
            feedUnjamTimer.cancel();
            stopTransfer(null);
        }
        stopIntakeForShoot();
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
        // Shooter does not need zero calibration.
        // Tilter has absolute encoder and therefore no need for zero calibration.
        // Only do Pan Motor zero calibration if we are using Melonbotics encoder. A position servo can't stall
        // against the hard stop, so in position servo mode initAbsoluteEncoders syncs Melonbotics to the Axon instead.
        if (shooter.panMotor != null && turretAbsEnc != null && !PanMotorParams.USE_POS_SERVO_MODE)
        {
            TrcEvent panZeroCalEvent = new TrcEvent(instanceName + ".panZeroCal");

            panZeroCalEvent.setCallback(
                (ctxt, canceled) ->
                {
                    // ZeroCal is done, turn off stall detection.
                    shooter.panMotor.setStallProtection(0.0, 0.0, 0.0, 0.0);
                    if (!canceled)
                    {
                        panZeroCalRawCount = shooter.panMotor.getEncoder().getRawPosition();
                        panZeroValid = true;
                        // Sanity check: Axon should also read the min hard stop. A large error means the zero cal
                        // stalled somewhere else (e.g. pigtail snag).
                        double absAngle = turretAbsEnc.getScaledPosition();
                        shooter.tracer.traceInfo(
                            instanceName, "Pan zero cal: quadAngle=%.2f, rawCount=%.0f, absAngle=%.2f, absRaw=%f",
                            shooter.panMotor.getPosition(), panZeroCalRawCount, absAngle,
                            turretAbsEnc.getRawPosition());
                        if (Math.abs(absAngle - PanMotorParams.POS_OFFSET) > PanMotorParams.ZERO_CAL_ABS_TOLERANCE)
                        {
                            shooter.tracer.traceWarn(
                                instanceName, "Pan zero cal suspect: Axon reads %.1f, expected %.1f at the hard stop.",
                                absAngle, PanMotorParams.POS_OFFSET);
                        }
                        moveTurretToStartPosition(owner);
                    }

                    if (completionEvent != null)
                    {
                        if (canceled)
                        {
                            completionEvent.cancel();
                        }
                        else
                        {
                            completionEvent.signal();
                        }
                    }
                },
                null);
            shooter.panMotor.setStallProtection(
                PanMotorParams.STALL_MIN_POWER, PanMotorParams.STALL_TOLERANCE, PanMotorParams.STALL_TIMEOUT,
                PanMotorParams.STALL_RESET_TIMEOUT);
            shooter.panMotor.zeroCalibrate(
                owner, PanMotorParams.ZERO_CAL_POWER, panZeroCalEvent, PanMotorParams.ZERO_CAL_TIMEOUT);
        }
        else if (completionEvent != null)
        {
            completionEvent.signal();
        }
    }   //zeroCalibrate

    /**
     * This method moves the turret to its starting position after zero calibration. In Auto, it turns the turret to
     * face the hive from the selected start position. In standalone TeleOp (TeleOp after Auto does not zero
     * calibrate, so it never gets here), it turns the turret to face directly forward.
     *
     * @param owner specifies the owner ID to claim subsystem ownership, can be null if ownership not required.
     */
    private void moveTurretToStartPosition(String owner)
    {
        if (shooter.panMotor != null && panZeroValid)
        {
            TrcRobot.RunMode runMode = TrcRobot.getRunMode();
            if (runMode != TrcRobot.RunMode.AUTO_MODE)
            {
                //  Don't set and hold turret position in Test mode so it doesn't fight the tuning.
                if (runMode != TrcRobot.RunMode.TEST_MODE)
                {
                    // Standalone TeleOp, face directly forward.
                    shooter.panMotor.setPosition(
                        owner, 0.0, PanMotorParams.FRONT_POS, true, PanMotorParams.POWER_LIMIT, null, 0.0);
                }
            }
            else if (FtcAuto.autoChoices.startPos == FtcAuto.AutoStartPos.Left)
            {
                // In autonomous mode starting at Left, initialize the Turret to turn to the hive.
                shooter.panMotor.setPosition(
                    owner, 0.0, PanMotorParams.START_POS_LEFT, true, PanMotorParams.POWER_LIMIT, null, 0.0);
            }
            else
            {
                // In autonomous mode starting at Right, initialize the Turret to turn to the hive.
                shooter.panMotor.setPosition(
                    owner, 0.0, PanMotorParams.START_POS_RIGHT, true, PanMotorParams.POWER_LIMIT, null, 0.0);
            }
        }
    }   //moveTurretToStartPosition

    /**
     * This method resets the subsystem state. Typically, this is used to retract the subsystem for turtle mode.
     */
    @Override
    public void resetState()
    {
        // Shooter does not support resetState.
        // If you need to tuck away pan and tilt for turtle mode, add code here.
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
        double power = inputs[0];
        if (shooter.tiltMotor != null && power != prevTiltPower)
        {
            if (altFunc)
            {
                // Manual override.
                shooter.tiltMotor.setPower(power);
            }
            else
            {
                shooter.tiltMotor.setPidPower(
                    power, TiltMotorParams.POWER_LIMIT, TiltMotorParams.MIN_POS, TiltMotorParams.MAX_POS, true);
            }
            prevTiltPower = power;
        }

        power = inputs[1];
        if (shooter.panMotor != null && power != prevPanPower)
        {
            if (altFunc)
            {
                // Manual override.
                shooter.panMotor.setPower(power);
            }
            else if (panZeroValid)
            {
                shooter.panMotor.setPidPower(
                    power, PanMotorParams.POWER_LIMIT, PanMotorParams.MIN_POS, PanMotorParams.MAX_POS, true);
            }
            prevPanPower = power;
        }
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
            case ToggleAutoShoot:
                if (robot.autoShootTask.isActive())
                {
                    robot.autoShootTask.cancel();
                    shooter.tracer.traceInfo(instanceName, ">>>>> Cancel Auto Shoot");
                }
                else
                {
                    robot.autoShootTask.autoShoot(instanceName, null, 4, 6.0, false);
                    shooter.tracer.traceInfo(instanceName, ">>>>> Auto Shoot");
                }
                break;

            case ToggleManualShoot:
                if (shooter.isActive())
                {
                    cancelManualShoot();
                    shooter.tracer.traceInfo(instanceName, ">>>>> Cancel Manual Shoot");
                }
                else
                {
                    startManualShoot((ManualShootParams) context);
                }
                break;

            case SetAutoShoot:
            case SetManualShoot:
                boolean enabled = context != null && (Boolean) context;

                if (enabled != triggerShoot)
                {
                    triggerShoot = enabled;
                    if (enabled)
                    {
                        triggerManual = action == Action.SetManualShoot;
                        if (triggerManual)
                        {
                            subsystemAction(Action.ToggleManualShoot, wallShotParams);
                        }
                        else
                        {
                            subsystemAction(Action.ToggleAutoShoot, null);
                        }
                    }
                    else if (triggerManual)
                    {
                        cancelManualShoot();
                    }
                    else
                    {
                        robot.autoShootTask.cancel();
                    }
                }
                break;

            case ToggleManualTransfer:
                if (transfer != null)
                {
                    // Toggle on the actual motor state, so it also turns off a transfer started by a shoot.
                    if (transfer.getPower() == 0.0)
                    {
                        transfer.setPower(TransferParams.TRANSFER_POWER);
                        shooter.tracer.traceInfo(instanceName, ">>>>> Manual Transfer On");
                    }
                    else
                    {
                        stopTransfer(null);
                        shooter.tracer.traceInfo(instanceName, ">>>>> Manual Transfer Off");
                    }
                }
                break;

            case SetManualTransfer:
                if (transfer != null)
                {
                    boolean transferOn = context != null && (Boolean) context;

                    if (transferOn)
                    {
                        transfer.setPower(TransferParams.TRANSFER_POWER);
                        shooter.tracer.traceInfo(instanceName, ">>>>> Manual Transfer On");
                    }
                    else
                    {
                        stopTransfer(null);
                        shooter.tracer.traceInfo(instanceName, ">>>>> Manual Transfer Off");
                    }
                }
                break;

            case SetManualReverseTransfer:
                if (transfer != null)
                {
                    boolean reverseOn = context != null && (Boolean) context;

                    if (reverseOn)
                    {
                        transfer.setPower(-TransferParams.TRANSFER_POWER);
                        shooter.tracer.traceInfo(instanceName, ">>>>> Manual Reverse Transfer On");
                    }
                    else
                    {
                        stopTransfer(null);
                        shooter.tracer.traceInfo(instanceName, ">>>>> Manual Reverse Transfer Off");
                    }
                }
                break;

            case ToggleManualReverseTransfer:
                if (transfer != null)
                {
                    // Toggle on the actual motor state, so it also turns off a transfer started by something else.
                    if (transfer.getPower() == 0.0)
                    {
                        transfer.setPower(-TransferParams.TRANSFER_POWER);
                        shooter.tracer.traceInfo(instanceName, ">>>>> Manual Reverse Transfer On");
                    }
                    else
                    {
                        stopTransfer(null);
                        shooter.tracer.traceInfo(instanceName, ">>>>> Manual Reverse Transfer Off");
                    }
                }
                break;

            case ToggleTargetTracking:
                if (isTargetTrackingEnabled())
                {
                    disableTargetTracking();
                }
                else
                {
                    enableTargetTracking(RobotParams.Preferences.defaultTrackFlywheelOn, true, true);
                }
                shooter.tracer.traceInfo(instanceName, ">>>>> TargetTracking=" + isTargetTrackingEnabled());
                break;

            case IncShootVelocity:
                shootMotorVelocity.upValue();
                Dashboard.TuneShootTable.shootMotor1Velocity = shootMotorVelocity.getValue();
                dashboard.updateFtcDashboardConfig();
                shooter.tracer.traceInfo(instanceName, ">>>>> Shooter velocity up");
                break;

            case DecShootVelocity:
                shootMotorVelocity.downValue();
                Dashboard.TuneShootTable.shootMotor1Velocity = shootMotorVelocity.getValue();
                dashboard.updateFtcDashboardConfig();
                shooter.tracer.traceInfo(instanceName, ">>>>> Shooter velocity down");
                break;

            case IncShootVelIncrement:
                shootMotorVelocity.upIncrement();
                shooter.tracer.traceInfo(instanceName, ">>>>> Shooter velocity increment up");
                break;

            case DecShootVelIncrement:
                shootMotorVelocity.downIncrement();
                shooter.tracer.traceInfo(instanceName, ">>>>> Shooter velocity increment down");
                break;

            default:
                break;
        }
    }   //subsystemAction

    /**
     * This method is called to perform subsystem tuning action.
     *
     * @param action specifies the subsystem tuning action to perform.
     * @param tuneSubsystemName specifies the subsystem object to tune.
     */
    @Override
    public void tuneSubsystem(TuneAction action, String tuneSubsystemName)
    {
        Double target = null;

        if (tuneSubsystemName.equalsIgnoreCase(ShootMotorParams.MOTOR1_NAME))
        {
            target = action == TuneAction.SetNextTuneTargetUp?
                shootMotorVelocity.upValue(): shootMotorVelocity.downValue();
            shooter.setShootMotorRPM(target, null);
        }
        else if (shooter.panMotor != null && panZeroValid &&
                 tuneSubsystemName.equalsIgnoreCase(PanMotorParams.MOTOR_NAME))
        {
            target = action == TuneAction.SetNextTuneTargetUp?
                shooter.panMotor.presetPositionUp(null, null): shooter.panMotor.presetPositionDown(null, null);
        }
        else if (shooter.tiltMotor != null && tuneSubsystemName.equalsIgnoreCase(TiltMotorParams.MOTOR_NAME))
        {
            target = action == TuneAction.SetNextTuneTargetUp?
                shooter.tiltMotor.presetPositionUp(null, null): shooter.tiltMotor.presetPositionDown(null, null);
        }

        if (target != null)
        {
            Dashboard.TuneSubsystem.target = target;
            dashboard.updateFtcDashboardConfig();
            shooter.tracer.traceInfo(
                instanceName, "Tune %s: action=%s, target=%.3f", tuneSubsystemName, action, target);
        }
    }   //tuneSubsystem

    /**
     * This method publishes the NetworkTable entries for the subsystem to the Dashboard.
     */
    @Override
    public void publishToDashboard()
    {
        // Not applicable for FTC.
    }   //publishToDashboard

    // Keep recording after the flywheel is turned off, long enough to capture the coast-down.
    private static final double FLYWHEEL_LOG_TAIL = 3.0;    // in seconds
    // 20 seconds at the 10 ms IO loop. Longer recordings keep the last 20 seconds.
    private static final int FLYWHEEL_LOG_SIZE = 2000;
    // Above this many samples, the log goes to a CSV file instead of the trace log, so logcat doesn't drop lines.
    private static final int FLYWHEEL_LOG_MAX_TRACE_LINES = 300;
    // Fields filled in by sampleFlywheel, in this order (trace log format, CSV header and CSV format).
    private static final String FLYWHEEL_LOG_FORMAT =
        "rev=%.4f, rpm=%.0f, targetRpm=%.0f, power=%.2f, bangBang=%.0f, transferPower=%.2f, balls=%.0f, " +
        "tilt=%.2f, tiltTarget=%.2f, tiltPower=%.2f, pan=%.2f, panTarget=%.2f, intake=%.2f";
    private static final String FLYWHEEL_CSV_HEADER =
        "time,rev,rpm,targetRpm,power,bangBang,transferPower,balls,tilt,tiltTarget,tiltPower,pan,panTarget,intake";
    private static final String FLYWHEEL_CSV_FORMAT =
        "%.4f,%.0f,%.0f,%.2f,%.0f,%.2f,%.0f,%.2f,%.2f,%.2f,%.2f,%.2f,%.2f";
    private static final int FLYWHEEL_LOG_NUM_FIELDS = 13;
    // Sampled on the IO thread, once per IO loop right after the inputs are refreshed.
    private final TrcBufferLogger flywheelLogger = new TrcBufferLogger(
        SUBSYSTEM_NAME + ".flywheelLogger", FLYWHEEL_LOG_SIZE, FLYWHEEL_LOG_NUM_FIELDS);
    private Double logOffTime = null;
    private Double logStartVoltage = null;
    // Picked once at init for the flywheel log battery voltage. All hubs read the same battery, so one is enough.
    private final VoltageSensor voltageSensor = getFirstVoltageSensor();

    /**
     * This method fills in a flywheel log sample. It is called on the IO thread once per IO loop, right after the
     * inputs are refreshed. Use flywheelRev differences for velocity: flywheelRpm is the motor controller's velocity,
     * which is quantized to 1 count per measurement window.
     *
     * @param fields specifies the array to fill in, in the order of FLYWHEEL_LOG_FORMAT.
     */
    private void sampleFlywheel(double[] fields)
    {
        TrcMotor motor = shooter.getShootMotor1();
        TrcPidController velPidCtrl = motor.getVelPidCtrl();
        ShootAction action = shootAction;

        fields[0] = motor.getPosition();
        fields[1] = shooter.getShootMotor1RPM();
        fields[2] = shooter.getShootMotor1TargetRPM();
        fields[3] = motor.getPower();
        fields[4] = velPidCtrl != null && velPidCtrl.isBangBangModeEnabled()? 1.0: 0.0;
        fields[5] = transfer != null? transfer.getPower(): 0.0;
        fields[6] = action != null? action.ballsToShoot: 0.0;
        // Hood: checks whether the ball contact pushes the hood off its angle and how fast the PID brings it back.
        TrcMotor tiltMotor = shooter.getTiltMotor();
        fields[7] = tiltMotor != null? tiltMotor.getPosition(): 0.0;
        fields[8] = tiltMotor != null? tiltMotor.getPidTarget(): 0.0;
        fields[9] = tiltMotor != null? tiltMotor.getPower(): 0.0;
        // Turret: checks whether a shot jolts the aim off target.
        TrcMotor panMotor = shooter.getPanMotor();
        fields[10] = panMotor != null? panMotor.getPosition(): 0.0;
        fields[11] = panMotor != null? panMotor.getPidTarget(): 0.0;
        // Intake: shows the transfer/intake alternation in the stagger feed.
        fields[12] = robot.intake != null? robot.intake.getPower(): 0.0;
    }   //sampleFlywheel

    /**
     * This method returns the first FTC SDK voltage sensor in the hardware map.
     *
     * @return first voltage sensor, null if there is none.
     */
    private static VoltageSensor getFirstVoltageSensor()
    {
        List<VoltageSensor> sensors = FtcOpMode.getInstance().hardwareMap.getAll(VoltageSensor.class);
        return sensors.isEmpty()? null: sensors.get(0);
    }   //getFirstVoltageSensor

    /**
     * This method returns the battery voltage for the flywheel log. It reads the hardware (not cached), so it must
     * not be called per sample.
     *
     * @return battery voltage, null if there is no voltage sensor.
     */
    private Double getLogBatteryVoltage()
    {
        return voltageSensor != null? voltageSensor.getVoltage(): null;
    }   //getLogBatteryVoltage

    /**
     * This method dumps the flywheel log: to the trace log if it is short, otherwise to a CSV file in the trace log
     * folder named by date and time.
     */
    private void dumpFlywheelLog()
    {
        int sampleCount = flywheelLogger.getSampleCount();
        String header = String.format(
            Locale.US, "Flywheel log: %d samples, battery=%s->%s V", sampleCount, logStartVoltage,
            getLogBatteryVoltage());

        if (sampleCount <= FLYWHEEL_LOG_MAX_TRACE_LINES)
        {
            shooter.tracer.traceInfo(instanceName, header + ", samples follow.");
            flywheelLogger.dump(shooter.tracer, FLYWHEEL_LOG_FORMAT);
        }
        else
        {
            String filePath =
                RobotParams.Robot.logFolderPath + "/" +
                new SimpleDateFormat("yyyyMMdd@HHmmss", Locale.US).format(new Date()) + "_Flywheel.csv";

            if (flywheelLogger.dumpCsv(filePath, FLYWHEEL_CSV_HEADER, FLYWHEEL_CSV_FORMAT))
            {
                shooter.tracer.traceInfo(instanceName, header + ", written to " + filePath);
            }
            else
            {
                shooter.tracer.traceWarn(instanceName, header + ", failed to write " + filePath);
            }
        }
    }   //dumpFlywheelLog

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
            TrcMotor motor;

            motor = shooter.getShootMotor1();
            dashboard.displayPrintf(
                lineNum++, "%sMotor1: power=%.3f, current=%.3f, vel=%.3f, target=%.3f",
                SUBSYSTEM_NAME, motor.getPower(), motor.getCurrent(),
                shooter.getShootMotor1RPM(), shooter.getShootMotor1TargetRPM());

            motor = shooter.getPanMotor();
            if (motor != null)
            {
                dashboard.displayPrintf(
                    lineNum++, "%sPanMotor: power=%.3f, pos=%.3f/%.3f (rawEnc=%f)",
                    SUBSYSTEM_NAME, motor.getPower(), motor.getPosition(), motor.getPidTarget(),
                    turretAbsEnc != null? turretAbsEnc.getRawPosition(): motor.getEncoderRawPosition());
            }

            motor = shooter.getTiltMotor();
            if (motor != null)
            {
                dashboard.displayPrintf(
                    lineNum++, "%sTiltMotor: power=%.3f, pos=%.3f/%.3f (rawEnc=%f)",
                    SUBSYSTEM_NAME, motor.getPower(), motor.getPosition(), motor.getPidTarget(),
                    motor.getEncoderRawPosition());
            }

            if (transfer != null)
            {
                dashboard.displayPrintf(
                    lineNum++, "%sTransfer: power=%.3f, current=%.3f",
                    SUBSYSTEM_NAME, transfer.getPower(), transfer.getCurrent());
            }
        }

        if (RobotParams.Preferences.debugFlywheel)
        {
            if (shootAction != null || isFlywheelOn())
            {
                // Flywheel on or shooting: record on the IO thread and cancel any pending tail. This captures the
                // spin-up and every volley. Turning the flywheel back on during the tail continues the same recording.
                if (!flywheelLogger.isActive())
                {
                    logStartVoltage = getLogBatteryVoltage();
                    flywheelLogger.start(this::sampleFlywheel);
                }
                logOffTime = null;
            }
            else if (flywheelLogger.isActive())
            {
                // Flywheel off: keep recording for a tail period to capture the coast-down, then dump the log.
                // Formatting takes a while, but it runs on the dashboard thread, not the robot loop.
                if (logOffTime == null)
                {
                    logOffTime = TrcTimer.getCurrentTime() + FLYWHEEL_LOG_TAIL;
                }
                else if (TrcTimer.getCurrentTime() >= logOffTime)
                {
                    logOffTime = null;
                    flywheelLogger.stop();
                    dumpFlywheelLog();
                }
            }

            dashboard.putNumber(Dashboard.INPUT_RANGE_LOW, 0.0);
            dashboard.putNumber(Dashboard.TUNE_TARGET, shooter.getShootMotor1TargetRPM());
            dashboard.putNumber(Dashboard.TUNE_INPUT, shooter.getShootMotor1RPM());
        }
        // The following entries need to be updated at fast rate for plotting graphs.
        if (tuneSubsystemName != null)
        {
            if (tuneSubsystemName.equalsIgnoreCase(ShootMotorParams.MOTOR1_NAME))
            {
                dashboard.putNumber(Dashboard.INPUT_RANGE_LOW, 0.0);
                dashboard.putNumber(Dashboard.TUNE_TARGET, Dashboard.TuneSubsystem.target);
                dashboard.putNumber(Dashboard.TUNE_INPUT, shooter.getShootMotor1RPM());
            }
            else if (shooter.panMotor != null && tuneSubsystemName.equalsIgnoreCase(PanMotorParams.MOTOR_NAME))
            {
                dashboard.putNumber(Dashboard.INPUT_RANGE_LOW, PanMotorParams.MIN_POS);
                dashboard.putNumber(Dashboard.TUNE_TARGET, Dashboard.TuneSubsystem.target);
                dashboard.putNumber(Dashboard.TUNE_INPUT, shooter.getPanAngle());
            }
            else if (shooter.tiltMotor != null && tuneSubsystemName.equalsIgnoreCase(TiltMotorParams.MOTOR_NAME))
            {
                dashboard.putNumber(Dashboard.INPUT_RANGE_LOW, TiltMotorParams.MIN_POS);
                dashboard.putNumber(Dashboard.TUNE_TARGET, Dashboard.TuneSubsystem.target);
                dashboard.putNumber(Dashboard.TUNE_INPUT, shooter.getTiltAngle());
            }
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
        boolean foundMatch = false;

        if (subsystemName.equalsIgnoreCase(ShootMotorParams.MOTOR1_NAME))
        {
            Dashboard.TuneSubsystem.pidCoeffs.setAs(ShootMotorParams.motorPidParams.pidCoeffs);
            Dashboard.TuneSubsystem.pidTolerance = ShootMotorParams.PID_TOLERANCE;
            Dashboard.TuneSubsystem.useSoftwarePid = ShootMotorParams.USE_SOFTWARE_PID;
            Dashboard.TuneSubsystem.target = shootMotorVelocity.getValue();
            foundMatch = true;
        }
        else if (shooter.panMotor != null && subsystemName.equalsIgnoreCase(PanMotorParams.MOTOR_NAME))
        {
            if (turretAbsEnc != null)
            {
                Dashboard.TuneSubsystem.pidCoeffs.setAs(PanMotorParams.melonboticsPidParams.pidCoeffs);
            }
            else
            {
                Dashboard.TuneSubsystem.pidCoeffs.setAs(PanMotorParams.absEncPidParams.pidCoeffs);
            }
            Dashboard.TuneSubsystem.pidTolerance = PanMotorParams.PID_TOLERANCE;
            // Position servo has internal position control only.
            Dashboard.TuneSubsystem.useSoftwarePid =
                !PanMotorParams.USE_POS_SERVO_MODE && PanMotorParams.USE_SOFTWARE_PID;
            Dashboard.TuneSubsystem.target = PanMotorParams.FRONT_POS;
            foundMatch = true;
        }
        else if (shooter.tiltMotor != null && subsystemName.equalsIgnoreCase(TiltMotorParams.MOTOR_NAME))
        {
            Dashboard.TuneSubsystem.pidCoeffs.setAs(TiltMotorParams.motorPidParams.pidCoeffs);
            Dashboard.TuneSubsystem.pidTolerance = TiltMotorParams.PID_TOLERANCE;
            Dashboard.TuneSubsystem.useSoftwarePid = TiltMotorParams.USE_SOFTWARE_PID;
            Dashboard.TuneSubsystem.target = TiltMotorParams.MIN_POS;
            foundMatch = true;
        }

        if (foundMatch)
        {
            dashboard.putNumber(Dashboard.INPUT_RANGE_LOW, 0.0);
            dashboard.putNumber(Dashboard.TUNE_TARGET, Dashboard.TuneSubsystem.target);
            dashboard.putNumber(Dashboard.TUNE_INPUT, 0.0);
            dashboard.updateFtcDashboardConfig();
            shooter.tracer.traceInfo(
                instanceName, "%s: pidCoeffs=%s, pidTolerance=%.1f, useSoftwarePid=%s, target=%.3f",
                subsystemName, Dashboard.TuneSubsystem.pidCoeffs, Dashboard.TuneSubsystem.pidTolerance,
                Dashboard.TuneSubsystem.useSoftwarePid, Dashboard.TuneSubsystem.target);
        }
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
        TrcMotor.PidParams pidParams = new TrcMotor.PidParams()
            .setPidCoefficients(Dashboard.TuneSubsystem.pidCoeffs)
            .setPidControlParams(
                Dashboard.TuneSubsystem.pidTolerance, Dashboard.TuneSubsystem.useSoftwarePid);
        Double target = null;

        tuneSubsystemName = null;
        if (subsystemName.equalsIgnoreCase(ShootMotorParams.MOTOR1_NAME))
        {
            target = Dashboard.TuneSubsystem.target;
            shooter.shootMotor1.setVelocityPidParameters(pidParams, null);
            shootMotorVelocity.setValue(target);
            if (shooter.getShootMotor1Power() == 0.0)
            {
                shooter.setShootMotorRPM(target, null);
            }
            else
            {
                shooter.stopShootMotors();
            }
            tuneSubsystemName = subsystemName;
        }
        else if (shooter.panMotor != null && subsystemName.equalsIgnoreCase(PanMotorParams.MOTOR_NAME))
        {
            target = Dashboard.TuneSubsystem.target;
            if (PanMotorParams.USE_POS_SERVO_MODE)
            {
                // Position servo has internal position control, only the tolerance applies.
                pidParams = new TrcMotor.PidParams().setPidControlParams(Dashboard.TuneSubsystem.pidTolerance, false);
            }
            else
            {
                // Dashboard does not tune these, keep the configured values.
                pidParams.setIntegralResetEnabled(PanMotorParams.ENABLE_INTEGRAL_RESET);
                if (PanMotorParams.HOLD_DEADBAND > Dashboard.TuneSubsystem.pidTolerance)
                {
                    pidParams.setHoldDeadband(PanMotorParams.HOLD_DEADBAND);
                }
                else
                {
                    shooter.tracer.traceWarn(
                        instanceName, "Hold deadband %.1f disabled: must be greater than pidTolerance %.1f.",
                        PanMotorParams.HOLD_DEADBAND, Dashboard.TuneSubsystem.pidTolerance);
                }
            }
            shooter.panMotor.setPositionPidParameters(pidParams, null);
            if (panZeroValid)
            {
                shooter.panMotor.setPosition(instanceName, 0.0, target, true, null, null, 0.0);
            }
            else
            {
                shooter.tracer.traceWarn(instanceName, "Pan zero is not valid, tune target not set.");
            }
            tuneSubsystemName = subsystemName;
        }
        else if (shooter.tiltMotor != null && subsystemName.equalsIgnoreCase(TiltMotorParams.MOTOR_NAME))
        {
            target = Dashboard.TuneSubsystem.target;
            shooter.tiltMotor.setPositionPidParameters(pidParams, null);
            shooter.tiltMotor.setPosition(instanceName, 0.0, target, true, null, null, 0.0);
            tuneSubsystemName = subsystemName;
        }

        if (target != null)
        {
            // Matched a subsystem name.
            shooter.tracer.traceInfo(
                instanceName, "Tune %s: pidParams=%s, target=%.3f", tuneSubsystemName, pidParams, target);
        }
    }   //updateParamsFromDashboard

    /**
     * This class implements a one-shot timer that is checked every robot loop by loopTimerTask. It is used instead of
     * TrcTimer for the shoot and feed timing so a timer can't be lost or delayed by TrcTimer's timer thread. The
     * callback runs on the robot thread, so it is accurate to about one loop. Canceling a LoopTimer does not call
     * the callback.
     */
    private final class LoopTimer
    {
        private final String name;
        private TrcEvent.Callback callback = null;
        private double expireTime = 0.0;
        private boolean armed = false;

        /**
         * Constructor: Creates an instance of the object.
         *
         * @param name specifies the name of the timer.
         */
        LoopTimer(String name)
        {
            this.name = name;
            loopTimers.add(this);
        }   //LoopTimer

        /**
         * This method arms the timer. If it was already armed, it is re-armed with the new time and callback.
         *
         * @param time specifies the time in seconds from now when the timer expires.
         * @param callback specifies the callback to call when the timer expires.
         */
        void set(double time, TrcEvent.Callback callback)
        {
            synchronized (loopTimerLock)
            {
                this.callback = callback;
                expireTime = TrcTimer.getCurrentTime() + time;
                armed = true;
            }
            // Registering is a no-op if the task is already registered.
            loopTimerTaskObj.registerTask(TrcTaskMgr.TaskType.PRE_PERIODIC_TASK);
        }   //set

        /**
         * This method cancels the timer if it is armed. The callback is not called.
         */
        void cancel()
        {
            synchronized (loopTimerLock)
            {
                armed = false;
                callback = null;
            }
        }   //cancel

        /**
         * This method returns the callback if the timer has expired, and disarms the timer.
         *
         * @param now specifies the current time.
         * @return the callback to call if the timer expired, null otherwise.
         */
        private TrcEvent.Callback takeIfExpired(double now)
        {
            TrcEvent.Callback expiredCallback = null;

            synchronized (loopTimerLock)
            {
                if (armed && now >= expireTime)
                {
                    expiredCallback = callback;
                    armed = false;
                    callback = null;
                }
            }

            return expiredCallback;
        }   //takeIfExpired

        /**
         * This method returns the name of the timer.
         *
         * @return timer name.
         */
        @NonNull
        @Override
        public String toString()
        {
            return name;
        }   //toString

    }   //class LoopTimer

    /**
     * This method is called every robot loop. It calls the callback of every LoopTimer that has expired.
     *
     * @param taskType specifies the task type (not used).
     * @param runMode specifies the robot run mode (not used).
     * @param slowPeriodicLoop specifies true if it is running the slow periodic loop (not used).
     */
    private void loopTimerTask(TrcTaskMgr.TaskType taskType, TrcRobot.RunMode runMode, boolean slowPeriodicLoop)
    {
        double now = TrcTimer.getCurrentTime();

        for (LoopTimer timer: loopTimers)
        {
            TrcEvent.Callback callback = timer.takeIfExpired(now);

            if (callback != null)
            {
                callback.notify(null, false);
            }
        }
    }   //loopTimerTask

}   //class Shooter
