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

import java.util.ArrayList;
import java.util.Arrays;

import ftclib.driverio.FtcDashboard;
import ftclib.motor.FtcMotorActuator;
import ftclib.motor.FtcMotorActuator.MotorType;
import ftclib.motor.FtcServoMotor;
import ftclib.sensor.FtcAnalogEncoder;
import ftclib.sensor.FtcMotorEncoder;
import ftclib.subsystem.FtcShooter;
import teamcode.Dashboard;
import teamcode.FtcAuto;
import teamcode.Robot;
import teamcode.RobotParams;
import teamcode.vision.Vision;
import trclib.command.CmdMechanismCharacterization;
import trclib.controller.TrcMotorModel;
import trclib.controller.TrcPidController;
import trclib.dataprocessor.TrcDiscreteValue;
import trclib.dataprocessor.TrcLookupTable;
import trclib.motor.TrcMotor;
import trclib.motor.TrcServoMotor;
import trclib.pathdrive.TrcPose2D;
import trclib.robotcore.TrcBufferLogger;
import trclib.robotcore.TrcDataLog;
import trclib.robotcore.TrcEvent;
import trclib.robotcore.TrcRobot;
import trclib.sensor.TrcEncoder;
import trclib.subsystem.TrcShooter;
import trclib.subsystem.TrcShootSequencer;
import trclib.subsystem.TrcShooterAimer;
import trclib.subsystem.TrcSubsystem;
import trclib.timer.TrcTimer;
import trclib.vision.TrcVision;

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
    // Tune items that characterize the flywheel and the turret (CmdMechanismCharacterization): the Start button runs
    // it, the Back button stops it. A usable result is loaded into the Dashboard as the manual item (the flywheel or
    // pan item) for fine-tuning: the Start button on it tries the fitted gains.
    public static final String TUNE_FLYWHEEL_CHAR_NAME = SUBSYSTEM_NAME + ".ShootMotor1.Characterize";
    public static final String TUNE_PAN_CHAR_NAME = SUBSYSTEM_NAME + ".PanCRServo.Characterize";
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
        // Metered feed: intake time after a ball is shot to move the next ball up to the gate. Tune it to about the
        // flywheel recovery time so neither waits long on the other.
        public static final double METERED_LOAD_TIME            = 0.2;      // in seconds
        // Intake pulse before the first ball. Keep it short: a long pulse packs the first two balls against the gate
        // and they leave together.
        public static final double METERED_FIRST_LOAD_TIME      = 0.0;      // in seconds, 0 to feed right away
        // Keep the intake running this long after the transfer starts feeding, so the intake roller hands the ball
        // to the transfer wheel instead of the ball stalling between them. Keep it shorter than the time the ball
        // needs to reach the flywheel, or two balls may leave together.
        public static final double METERED_FEED_INTAKE_OVERLAP  = 0.05;      // in seconds, 0 to disable
        // Transfer power for the first ball only. The first two balls tend to be packed together and leave as a pair,
        // so feed the first one gently. Set it to TransferParams.TRANSFER_POWER to disable.
        public static final double METERED_FIRST_FEED_POWER     = 0.7;
        // Transfer power for the later balls. At full power two touching balls pass the wheel about 0.1 s apart,
        // faster than the shot detector can stop the transfer, so the ball behind leaves with the one in front.
        // Set it to TransferParams.TRANSFER_POWER to disable.
        public static final double METERED_FEED_POWER           = 0.7;
        // If no ball is detected this long after a feed starts, the ball is not reaching the flywheel (a lone ball
        // sits below the gate, or it is jammed), so run the intake to push it up until the shot is detected.
        public static final double METERED_FEED_ASSIST_DELAY    = 0.4;      // in seconds
        // Last resort: stop shooting if no ball is detected this long after a feed starts (no balls left).
        public static final double METERED_FEED_TIMEOUT         = 3.0;      // in seconds
        public static final double METERED_FIRST_FEED_TIMEOUT   = 3.0;      // in seconds
        // If still no ball is detected this long after a feed starts, the ball is probably wedged: briefly reverse
        // the transfer and intake, then feed again at full power. Tried once per feed. 0 to disable.
        public static final double METERED_FEED_UNJAM_DELAY     = 1.0;      // in seconds
        public static final double METERED_UNJAM_TIME           = 0.15;     // in seconds
        // Only start a feed when the flywheel RPM is within this of the target, so every ball starts from the same
        // speed (bang-bang recovery overshoots, and a higher start means a deeper dip). If the RPM is not in range
        // after METERED_FEED_GATE_MAX_WAIT, feed anyway. A tolerance of 0 disables the gate.
        // RPM reads in 43 RPM steps, so keep the tolerance at least 50.
        public static final double METERED_FEED_RPM_TOLERANCE     = 50.0;       // in RPM
        public static final double METERED_FEED_GATE_MAX_WAIT     = 0.3;        // in seconds
        // Two balls can leave together (two dips ~0.15 s apart). If the RPM rises at least DOUBLE_DIP_RISE after a
        // dip and then falls DOUBLE_DIP_DROP from the peak before it recovers, count an extra ball. RPM reads in
        // 43 RPM steps, so keep both well above that. DOUBLE_DIP_DROP of 0 disables the detector.
        public static final double DOUBLE_DIP_RISE              = 80.0;     // in RPM
        public static final double DOUBLE_DIP_DROP              = 130.0;    // in RPM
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
        // Pan angles are counter-clockwise positive (as WPILib) while the encoders count clockwise: the motor is
        // inverted and the encoder scales are negative, so the raw zero offsets and counts are the same as before.
        public static final boolean MOTOR_INVERTED              = true;
        // Servo mode: logical position (0-1) to turret angle. Independent of the Melonbotics encoder map; the two
        // must agree within PID_TOLERANCE. Nominal values assume Axon range 500-2500 us (350 deg) with neutral at
        // travel center (-90 deg); measure and replace. The servo is inverted (MOTOR_INVERTED), so logical position
        // increases counter-clockwise.
        public static final double SERVO_DEG_PER_LOGICAL        = 350.0;
        public static final double SERVO_FRONT_LOGICAL          = 0.5 + 90.0/SERVO_DEG_PER_LOGICAL;  // ~0.757143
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
        // Not inverted: the negative ABS_ENC_DEG_PER_COUNT makes the angle counter-clockwise positive.
        public static final boolean ABS_ENCODER_INVERTED        = false;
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
        // Feedforward kS (in power: the CR servo runs without voltage gain), phased in over STATIC_FRICTION_RAMP
        // past the hold deadband to overcome static friction near the target.
        public static final double STATIC_FRICTION_POWER        = 0.04;
        public static final double STATIC_FRICTION_RAMP         = 3.0;  // in degrees
        public static final TrcMotor.PidParams absEncPidParams  =
            new TrcMotor.PidParams()
                .setPidCoefficients(PID_KP, PID_KI, PID_KD, PID_KF, PID_IZONE)
                .setFFCoefficients(STATIC_FRICTION_POWER, 0.0, 0.0)
                .setPidControlParams(PID_TOLERANCE, USE_SOFTWARE_PID)
                .setIntegralResetEnabled(ENABLE_INTEGRAL_RESET)
                .setHoldDeadband(HOLD_DEADBAND)
                .setStaticFrictionRamp(STATIC_FRICTION_RAMP);
        // The position servo runs its own position loop, so there are no PID coefficients.
        public static final TrcMotor.PidParams servoPidParams   =
            new TrcMotor.PidParams().setPidControlParams(PID_TOLERANCE, false);
        public static final String QUAD_ENCODER_NAME            = SUBSYSTEM_NAME + ".PanQuadEncoder";
        public static final boolean QUAD_ENCODER_INVERTED       = !Intake.Params.MOTOR2_INVERTED;
        public static final double MELONBOTICS_KP               = 0.010; //0.0115
        public static final double MELONBOTICS_KI               = 0.1; //0.05
        public static final double MELONBOTICS_KD               = 0.0006; //0.000250
        public static final double MELONBOTICS_KF               = 0.0;
        public static final double MELONBOTICS_IZONE            = 4.0; // 9.0
        public static final TrcMotor.PidParams melonboticsPidParams =
            new TrcMotor.PidParams()
                .setPidCoefficients(MELONBOTICS_KP, MELONBOTICS_KI, MELONBOTICS_KD, MELONBOTICS_KF, MELONBOTICS_IZONE)
                .setFFCoefficients(STATIC_FRICTION_POWER, 0.0, 0.0)
                .setPidControlParams(PID_TOLERANCE, USE_SOFTWARE_PID)
                .setIntegralResetEnabled(ENABLE_INTEGRAL_RESET)
                .setHoldDeadband(HOLD_DEADBAND)
                .setStaticFrictionRamp(STATIC_FRICTION_RAMP);

        // HARD_STOP_OFFSET is the angle taken up by each hard stop (turret range is 360 - 2*HARD_STOP_OFFSET).
        // It is measured by(360 - (posAtMaxHardStop - posAtMinHardStop))/2
        // Negative: the encoders count clockwise, pan angles are counter-clockwise positive.
        public static final double ABS_ENC_DEG_PER_COUNT        = -360.0;
        public static final double HARD_STOP_OFFSET             = 4.2625;
        // Angle of the zero calibration hard stop (the clockwise one, at the raw zero offset), which is the max hard
        // stop.
        public static final double POS_OFFSET                   = 90.0 - HARD_STOP_OFFSET;
        // Raw reading at the zero calibration (max) hard stop. Each servo has its own because its spline engages the
        // gear differently.
        public static final double CR_ABS_ENC_ZERO_OFFSET       = 0.705152;
        public static final double POS_ABS_ENC_ZERO_OFFSET      = 0.703346; // TODO: measure for the position servo
        public static final double ABS_ENC_ZERO_OFFSET          =
            USE_POS_SERVO_MODE? POS_ABS_ENC_ZERO_OFFSET: CR_ABS_ENC_ZERO_OFFSET;
        // Melonbotics encoder Scale
        public static final double MELONBOTICS_CPR              = 4096.0;
        public static final double MELONBOTICS_GEAR_RATIO       = 2.0;
        // Negative: the encoder counts clockwise, pan angles are counter-clockwise positive.
        public static final double MELONBOTICS_DEG_PER_COUNT    = -360.0/(MELONBOTICS_CPR*MELONBOTICS_GEAR_RATIO);
        public static final double SOFT_LIMIT_MARGIN            = 2.0;
        // POS_OFFSET is the max hard stop position. The min hard stop is 360.0 - 2.0*HARD_STOP_OFFSET degrees from it.
        // Each soft limit is SOFT_LIMIT_MARGIN inside its hard stop.
        public static final double MIN_POS                      =
            POS_OFFSET - 360.0 + 2.0*HARD_STOP_OFFSET + SOFT_LIMIT_MARGIN;
        public static final double MAX_POS                      = POS_OFFSET - SOFT_LIMIT_MARGIN;
        public static final double FRONT_POS                    = 0.0;
        // Turret angles facing the hive at the Auto start positions (same for both alliances).
        public static final double START_POS_LEFT               = 0.0;
        public static final double START_POS_RIGHT              = -90.0;
        // The turret can't be inside the hard stop, so put the encoder wrap point at its center. Every absolute
        // reading then maps to a unique angle in [ABS_SYNC_MIN, ABS_SYNC_MIN + 360).
        public static final double ABS_SYNC_MIN                 = POS_OFFSET + HARD_STOP_OFFSET - 360.0;   // = -270.0
        public static final double POS_PRESET_TOLERANCE         = 10.0;
        public static final double[] posPresets                 =
            {MIN_POS, -225.0, -180.0, -135.0, -90.0, -45.0, 0.0, 45.0, MAX_POS};

        public static final double POWER_LIMIT                  = 0.5;
        // Positive (counter-clockwise) into the max hard stop.
        public static final double ZERO_CAL_POWER               = 0.3;
        public static final double ZERO_CAL_ABS_TOLERANCE       = 6.0;  // in degrees
        public static final double ZERO_CAL_TIMEOUT             = 10.0; // in sec, tune to ~1.5x worst-case travel time
        public static final double STALL_MIN_POWER              = Math.abs(ZERO_CAL_POWER);
        public static final double STALL_TOLERANCE              = 0.5;          // in degrees
        public static final double STALL_TIMEOUT                = 0.25;         // in seconds
        public static final double STALL_RESET_TIMEOUT          = 0.0;          // not used
        // Offsets are distances from robot center in inches
        // (x forward, y left)
        public static double TURRET_X_OFFSET                    = -3.2;         // inches
        public static double TURRET_Y_OFFSET                    = 0.0;          // inches
        // Along the turret aim line, positive forward.
        public static double CAM_DISTANCE_FROM_TURRET           = -2.769732478; // inches from turret center
        public static TrcPose2D camPoseOnTurret                 =
            new TrcPose2D(CAM_DISTANCE_FROM_TURRET, 0.0, 0.0);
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
        public static final double ENC_ZERO_OFFSET              = 0.096061;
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
        ToggleTargetTracking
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
        public final TrcShootSequencer.ShootRequest shootRequest;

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
            this.shootRequest = createShootRequest(ballsToShoot, timeout);
        }   //ManualShootParams

        @NonNull
        @Override
        public String toString()
        {
            return "entry=" + shootTableEntryName +
                   ", panAngle=" + panAngle +
                   ", shootRequest=" + shootRequest;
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
    // Melonbotics raw count at the zero calibration hard stop from the last pan zero calibration, survives Auto ->
    // TeleOp.
    private static Double panZeroCalRawCount = null;

    private final Robot robot;
    private final FtcDashboard dashboard;
    private final TrcShooter shooter;
    private final TrcShooterAimer aimer;
    private final FtcAnalogEncoder turretAbsEnc;
    // True once the pan position has a valid zero (Axon sync, Auto restore or zero calibration). Pan commands are
    // blocked until then because an unsynced turret angle would aim at the wrong place.
    private volatile boolean panZeroValid = false;
    public final TrcDiscreteValue shootMotorVelocity;
    private final TrcMotor transfer;
    private final TrcShootSequencer shootSequencer;
    // Data log entries (see updateDataLog). updateStatus displays their last values instead of reading the hardware.
    private final TrcDataLog.DoubleEntry flywheelRpmEntry =
        new TrcDataLog.DoubleEntry(SUBSYSTEM_NAME + "/flywheelRpm", "rpm");
    private final TrcDataLog.DoubleEntry flywheelTargetRpmEntry =
        new TrcDataLog.DoubleEntry(SUBSYSTEM_NAME + "/flywheelTargetRpm", "rpm");
    private final TrcDataLog.DoubleEntry flywheelPowerEntry =
        new TrcDataLog.DoubleEntry(SUBSYSTEM_NAME + "/flywheelPower", null);
    private final TrcDataLog.DoubleEntry flywheelCurrentEntry =
        new TrcDataLog.DoubleEntry(SUBSYSTEM_NAME + "/flywheelCurrent", "A");
    private final TrcDataLog.DoubleEntry panAngleEntry =
        new TrcDataLog.DoubleEntry(SUBSYSTEM_NAME + "/panAngle", "deg");
    private final TrcDataLog.DoubleEntry panTargetEntry =
        new TrcDataLog.DoubleEntry(SUBSYSTEM_NAME + "/panTarget", "deg");
    private final TrcDataLog.DoubleEntry panPowerEntry =
        new TrcDataLog.DoubleEntry(SUBSYSTEM_NAME + "/panPower", null);
    private final TrcDataLog.DoubleEntry tiltAngleEntry =
        new TrcDataLog.DoubleEntry(SUBSYSTEM_NAME + "/tiltAngle", "deg");
    private final TrcDataLog.DoubleEntry tiltTargetEntry =
        new TrcDataLog.DoubleEntry(SUBSYSTEM_NAME + "/tiltTarget", "deg");
    private final TrcDataLog.DoubleEntry tiltPowerEntry =
        new TrcDataLog.DoubleEntry(SUBSYSTEM_NAME + "/tiltPower", null);
    private final TrcDataLog.DoubleEntry transferPowerEntry =
        new TrcDataLog.DoubleEntry(SUBSYSTEM_NAME + "/transferPower", null);
    private final TrcDataLog.DoubleEntry transferCurrentEntry =
        new TrcDataLog.DoubleEntry(SUBSYSTEM_NAME + "/transferCurrent", "A");
    private final TrcDataLog.DoubleEntry ballsEntry = new TrcDataLog.DoubleEntry(SUBSYSTEM_NAME + "/balls", null);

    private double prevTiltPower = 0.0;
    private double prevPanPower = 0.0;
    private boolean triggerShoot = false;
    private boolean triggerManual = false;
    private double nextTurretDiagTime = 0.0;
    // Characterization commands (null if the mechanism can't be characterized), the running one and its tune item.
    private final CmdMechanismCharacterization flywheelChar;
    private final CmdMechanismCharacterization panChar;
    private CmdMechanismCharacterization activeChar = null;
    private String activeCharName = null;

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
        // Target tracking and turret camera geometry: the season values and sources go to the generic aimer.
        TrcShooterAimer.Params aimerParams = new TrcShooterAimer.Params()
            .setShooterPoseOnRobot(PanMotorParams.shooterPoseOnRobot)
            .setCameraPoseOnTurret(PanMotorParams.camPoseOnTurret)
            .setVisionTarget(this::getHiveVisionSample, () -> Dashboard.SubsystemShooter.aimByVision)
            .setShootTable(shootParamsTable, () -> Dashboard.SubsystemShooter.interpolation)
            .setPanAngleValid(() -> panZeroValid);
        if (robot.robotBase != null)
        {
            // Odometry aiming and motion compensation need the drive base.
            aimerParams
                .setOdometryTarget(
                    () -> robot.robotBase.driveBase.getFieldPosition(),
                    () -> robot.fieldZoneTrigger != null? robot.fieldZoneTrigger.targetFieldPose: null)
                .setSotm(
                    () -> Dashboard.SubsystemShooter.useSOTM, robot.robotBase.driveBase, ShootMotorParams.EXIT_DELAY);
        }
        aimer = new TrcShooterAimer(SUBSYSTEM_NAME + ".aimer", shooter, aimerParams);
        // The camera is on the turret: vision localization needs the aimer to convert the camera field pose to the
        // robot field pose, and must only use vision poses while the turret (so the camera) is still.
        if (robot.visionLocalizer != null && aimer.isCameraOnTurret())
        {
            robot.visionLocalizer.setRobotPoseConverter(aimer::adjustRobotFieldPosition);
            robot.visionLocalizer.setCameraStillCheck(aimer::isTurretStill);
        }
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

        // Feed sequence: the transfer feeds the balls into the flywheel, the intake loads the next ball.
        shootSequencer = transfer == null? null: new TrcShootSequencer(
            SUBSYSTEM_NAME + ".shootSequencer", shooter,
            TrcShootSequencer.motorStage(transfer),
            robot.intake == null? null:
                TrcShootSequencer.powerStage(robot.intake::setPower, robot.intake::cancel, robot.intake::getPower),
            new TrcShootSequencer.Params()
                .setShotDetection(
                    ShootMotorParams.VEL_TRIGGER_THRESHOLD, ShootMotorParams.VEL_RECOVER_TOLERANCE,
                    ShootMotorParams.VEL_TRIGGER_SETTLING)
                .setFeedSpeeds(
                    TransferParams.TRANSFER_POWER, ShootMotorParams.METERED_FIRST_FEED_POWER,
                    ShootMotorParams.METERED_FEED_POWER)
                .setLoader(
                    Intake.Params.INTAKE_POWER, -Intake.Params.EJECT_POWER, ShootMotorParams.METERED_FIRST_LOAD_TIME,
                    ShootMotorParams.METERED_LOAD_TIME, ShootMotorParams.METERED_FEED_INTAKE_OVERLAP)
                .setFeedGate(ShootMotorParams.METERED_FEED_RPM_TOLERANCE, ShootMotorParams.METERED_FEED_GATE_MAX_WAIT)
                .setJamHandling(
                    ShootMotorParams.METERED_FEED_ASSIST_DELAY, ShootMotorParams.METERED_FEED_UNJAM_DELAY,
                    ShootMotorParams.METERED_UNJAM_TIME, ShootMotorParams.METERED_FIRST_FEED_TIMEOUT,
                    ShootMotorParams.METERED_FEED_TIMEOUT)
                .setDoubleShotDetection(ShootMotorParams.DOUBLE_DIP_RISE, ShootMotorParams.DOUBLE_DIP_DROP)
                .setBangBangRecovery(
                    () -> RobotParams.Preferences.useBangBangMode, ShootMotorParams.BANGBANG_LOW_POWER,
                    ShootMotorParams.BANGBANG_HIGH_POWER, ShootMotorParams.BANGBANG_EXIT_ERROR));

        if (RobotParams.Preferences.debugFlywheel)
        {
            // Record the shooter plus the feed while the flywheel is on or shooting. The recording is dumped to the
            // trace log, or to a CSV file next to it if it is long.
            ArrayList<TrcBufferLogger.Column> logColumns = new ArrayList<>(Arrays.asList(shooter.getDataLogColumns()));
            if (transfer != null)
            {
                logColumns.add(new TrcBufferLogger.Column("transferPower", "%.2f", transfer::getPower));
            }
            logColumns.add(
                new TrcBufferLogger.Column(
                    "balls", "%.0f", () -> shootSequencer != null? shootSequencer.getBallsRemaining(): 0.0));
            if (robot.intake != null)
            {
                // Shows the transfer/intake alternation in the metered feed.
                logColumns.add(new TrcBufferLogger.Column("intake", "%.2f", robot.intake::getPower));
            }
            shooter.enableDataLog(
                () -> shootSequencer != null && shootSequencer.isActive(),
                logColumns.toArray(new TrcBufferLogger.Column[0]));
        }

        flywheelChar = new CmdMechanismCharacterization(SUBSYSTEM_NAME + ".flywheelChar", shooter.getShootMotor1());
        // A position servo runs its own position loop: only the CR servo turret can be characterized.
        panChar = shooter.getPanMotor() != null && !PanMotorParams.USE_POS_SERVO_MODE?
            new CmdMechanismCharacterization(SUBSYSTEM_NAME + ".panChar", shooter.getPanMotor()): null;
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
     * This method returns the shooter aimer, which also provides the turret camera geometry.
     *
     * @return shooter aimer.
     */
    public TrcShooterAimer getAimer()
    {
        return aimer;
    }   //getAimer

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
     * This method traces the shooter state (flywheel, pan, tilt) and the balls remaining for debugging, e.g. for
     * plotting the flywheel velocity dip and recovery when shooting.
     *
     * @param label specifies the label to identify the caller.
     */
    public void traceShooterState(String label)
    {
        shooter.traceShooterState(
            label, "balls=" + (shootSequencer != null? shootSequencer.getBallsRemaining(): 0));
    }   //traceShooterState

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

        // Axon servo encoders read 0 V until the servo is powered and ramp up after power is applied.
        TrcMotor.SyncParams panSyncParams = new TrcMotor.SyncParams()
            .setSettling(
                ABS_ENC_SETTLE_TOLERANCE*Math.abs(PanMotorParams.ABS_ENC_DEG_PER_COUNT), ABS_ENC_SETTLE_TIME,
                ABS_ENC_WAIT_TIMEOUT)
            .setMinValidRawReading(ABS_ENC_MIN_VALID_READING);
        if (panMotor != null)
        {
            if (turretAbsEnc != null)
            {
                // Melonbotics: the quadrature encoder gives the pan angle, set its zero.
                if (panZeroCalRawCount != null)
                {
                    // TeleOp after Auto: hardware counts persist, restore the zero from the saved hard stop count.
                    // This doesn't need the Axon.
                    TrcEncoder panEncoder = panMotor.getEncoder();
                    panEncoder.reset(panEncoder.getRawPosition() - panZeroCalRawCount);
                    panZeroValid = true;
                    shooter.tracer.traceInfo(
                        instanceName, "Turret zero restored from zero calibration: rawCount=%.0f, quadAngle=%f",
                        panZeroCalRawCount, panMotor.getPosition());
                }
                else
                {
                    panZeroValid = panMotor.syncPosition(turretAbsEnc, panSyncParams);
                    if (!panZeroValid)
                    {
                        // An unpowered Axon reads ~0, syncing to it would put the turret angle in the wrong frame.
                        // In CR mode, zero calibration can still provide the zero. Position servo mode has no zero cal.
                        shooter.tracer.traceErr(
                            instanceName,
                            "Turret not synced to the Axon (injector off or unplugged?), pan is disabled%s.",
                            PanMotorParams.USE_POS_SERVO_MODE? "": " until zero calibration");
                    }
                }
            }
            else if (panMotor.getEncoder() instanceof FtcAnalogEncoder)
            {
                // The Axon is the position sensor, so it must be valid.
                panZeroValid = panMotor.waitForValidPosition(panSyncParams);
                if (!panZeroValid)
                {
                    shooter.tracer.traceErr(
                        instanceName, "Turret Axon not settled (injector off or unplugged?), pan is disabled.");
                }
            }
        }

        if (tiltMotor != null && tiltMotor.getEncoder() instanceof FtcAnalogEncoder)
        {
            tiltMotor.waitForValidPosition(
                new TrcMotor.SyncParams()
                    .setSettling(
                        ABS_ENC_SETTLE_TOLERANCE*TiltMotorParams.DEG_PER_COUNT, ABS_ENC_SETTLE_TIME,
                        ABS_ENC_WAIT_TIMEOUT)
                    .setMinValidRawReading(ABS_ENC_MIN_VALID_READING));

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
            new TrcShooter.TargetTrackingParams(trackFlywheel, trackTilt, trackPan), aimer);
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
     * This method computes the turret aiming error from the vision bearing of the target cluster. It is a diagnostic
     * for target tracking accuracy and does not change the turret or the robot pose.
     *
     * @return aim error in degrees (positive means the target is to the right of where the turret points), null if
     *         the target cluster is not visible.
     */
    public Double getVisionAimError()
    {
        Double aimError = null;

        if (robot.vision != null && robot.vision.isVisionJobEnabled(null, Vision.VisionJob.AprilTag) &&
            robot.fieldZoneTrigger != null && robot.fieldZoneTrigger.targetHiveCluster != null)
        {
            TrcVision.TargetInfo targetInfo =
                robot.vision.detectAprilTag(null, null, robot.fieldZoneTrigger.targetHiveCluster.name);
            if (targetInfo != null)
            {
                // Target position is relative to the camera. Shift it to the turret center so the bearing is
                // measured along the turret's aim line.
                TrcPose2D targetPose = targetInfo.getTargetPose();
                aimError = Math.toDegrees(
                    Math.atan2(targetPose.y, targetPose.x + PanMotorParams.CAM_DISTANCE_FROM_TURRET));
                shooter.tracer.traceInfo(
                    instanceName,
                    "AimCheck: aimError=%.2f, panAngle=%.2f, panTarget=%s, targetPose=%s, robotPose=%s, frameAge=%.3f",
                    aimError, shooter.getPanAngle(), shooter.getPanAngleTarget(), targetPose,
                    robot.robotBase.driveBase.getFieldPosition(), targetInfo.getFrameAge());
            }
        }

        return aimError;
    }   //getVisionAimError

    /**
     * This method is called by the aimer to get the vision detection of the target hive cluster.
     *
     * @return vision detection of the target hive cluster, null if not detected or vision is not available.
     */
    private TrcShooterAimer.VisionSample getHiveVisionSample()
    {
        TrcShooterAimer.VisionSample visionSample = null;

        if (robot.vision != null && robot.vision.isVisionJobEnabled(null, Vision.VisionJob.AprilTag) &&
            robot.fieldZoneTrigger != null && robot.fieldZoneTrigger.targetHiveCluster != null)
        {
            TrcVision.TargetInfo targetInfo =
                robot.vision.detectAprilTag(null, null, robot.fieldZoneTrigger.targetHiveCluster.name);
            if (targetInfo != null)
            {
                visionSample = new TrcShooterAimer.VisionSample(targetInfo.getTargetPose(), targetInfo.getFrameAge());
            }
        }

        return visionSample;
    }   //getHiveVisionSample

    /**
     * This method creates a shoot request with the feed mode chosen by Preferences.useMeteredFeed.
     *
     * @param ballsToShoot specifies the number of balls to shoot.
     * @param timeout specifies the timeout of the whole shoot in seconds, 0 for no timeout.
     * @return shoot request.
     */
    public static TrcShootSequencer.ShootRequest createShootRequest(int ballsToShoot, double timeout)
    {
        return new TrcShootSequencer.ShootRequest(
            ballsToShoot, timeout,
            RobotParams.Preferences.useMeteredFeed?
                TrcShootSequencer.FeedMode.Metered: TrcShootSequencer.FeedMode.Continuous);
    }   //createShootRequest

    /**
     * This method is called to transfer the game piece into the shooter, typically when TrcShooter has reached shooting
     * velocity and Pan/Tilt have aimed at the target and ready to shoot.
     *
     * @param owner specifies the owner that acquired the subsystem ownerships.
     * @param completionEvent specifies the event to signal when shooting is done, can be null.
     * @param context specifies the ShootRequest passed to the ShootOp method, null to use the default ShootRequest.
     */
    public void shoot(String owner, TrcEvent completionEvent, Object context)
    {
        TrcShootSequencer.ShootRequest request =
            context != null? (TrcShootSequencer.ShootRequest) context: createShootRequest(4, 3.0);

        if (shootSequencer != null)
        {
            shootSequencer.shoot(owner, completionEvent, request);
        }
        else if (completionEvent != null)
        {
            shooter.tracer.traceInfo(instanceName, "There is no transfer, signal completion anyway.");
            completionEvent.signal();
        }
    }   //shoot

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
        if (shootSequencer != null)
        {
            shootSequencer.cancel();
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
                    shooter.enableTargetTracking(savedTrackingParams, aimer);
                }
            },
            null);
        // Flywheel and tilt only (pan is null so it is not waited on). Turn the flywheel off OFF_DELAY after shooting,
        // unless the restored tracking mode tracks the flywheel.
        shooter.aimShooter(
            instanceName, shootParams.outputs[0], null, null, shootParams.outputs[1], shootDoneEvent, 0.0,
            this::shoot, manualShootParams.shootRequest, shootOffDelay);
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
     * This method cancels a manual shoot operation: it cancels the shooter and the feed sequence and stops the
     * transfer.
     */
    private void cancelManualShoot()
    {
        shooter.cancel(instanceName);
        cancelShootAction();
        stopTransfer(null);
    }   //cancelManualShoot

    //
    // Implements TrcSubsystem abstract methods.
    //

    /**
     * This method cancels any pending operations.
     */
    @Override
    public void cancel()
    {
        stopCharacterization();
        triggerShoot = false;
        shooter.cancel();
        cancelShootAction();
        stopTransfer(null);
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
                        double rawCount = shooter.panMotor.getEncoder().getRawPosition();
                        double absRaw = turretAbsEnc.getRawPosition();
                        double absAngle = turretAbsEnc.getScaledPosition();
                        shooter.tracer.traceInfo(
                            instanceName, "Pan zero cal: quadAngle=%.2f, rawCount=%.0f, absAngle=%.2f, absRaw=%f",
                            shooter.panMotor.getPosition(), rawCount, absAngle, absRaw);
                        // Sanity check: the Axon should also read the zero calibration hard stop. A mismatch means the
                        // zero cal stalled somewhere else (e.g. pigtail snag or obstruction) or the Axon zero offset is
                        // stale.
                        // Disable the pan rather than aim with a wrong zero; fix it and rerun zero calibration.
                        boolean axonValid = absRaw > ABS_ENC_MIN_VALID_READING;
                        boolean axonAgrees =
                            Math.abs(absAngle - PanMotorParams.POS_OFFSET) <= PanMotorParams.ZERO_CAL_ABS_TOLERANCE;

                        if (!axonValid)
                        {
                            shooter.tracer.traceWarn(
                                instanceName, "Pan zero cal not checked: the Axon is not powered (absRaw=%f).",
                                absRaw);
                        }

                        if (axonValid && !axonAgrees)
                        {
                            panZeroCalRawCount = null;
                            panZeroValid = false;
                            shooter.tracer.traceErr(
                                instanceName,
                                "Pan zero cal disagrees with the Axon (reads %.1f, expected %.1f at the hard stop): " +
                                "check for a snag or obstruction, or a stale ABS_ENC_ZERO_OFFSET. Pan is disabled, " +
                                "rerun zero calibration.",
                                absAngle, PanMotorParams.POS_OFFSET);
                        }
                        else
                        {
                            panZeroCalRawCount = rawCount;
                            panZeroValid = true;
                            moveTurretToStartPosition(owner);
                        }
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
        if (isCharacterizationActive())
        {
            // The characterization drives the motor by itself: ignore the gamepad.
            return;
        }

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

            default:
                break;
        }
    }   //subsystemAction

    /**
     * This method is called to move the tune item after its tune parameters were applied from the Dashboard (except
     * for Stop).
     *
     * @param action specifies the tune action to perform.
     * @param tuneItemName specifies the name of the tune item.
     */
    @Override
    public void tuneSubsystem(TuneAction action, String tuneItemName)
    {
        Double target = null;

        if (tuneItemName.equalsIgnoreCase(TUNE_FLYWHEEL_CHAR_NAME) || tuneItemName.equalsIgnoreCase(TUNE_PAN_CHAR_NAME))
        {
            // GoToTarget (Start) runs the characterization, Stop (Back) stops it, DpadUp/DpadDown do nothing.
            if (action == TuneAction.GoToTarget)
            {
                startCharacterization(tuneItemName);
            }
            else if (action == TuneAction.Stop)
            {
                stopCharacterization();
            }
        }
        else if (tuneItemName.equalsIgnoreCase(ShootMotorParams.MOTOR1_NAME))
        {
            switch (action)
            {
                case GoToTarget:
                    target = Dashboard.TuneSubsystem.target;
                    shootMotorVelocity.setValue(target);
                    shooter.setShootMotorRPM(target, null);
                    break;

                case NextTargetUp:
                case NextTargetDown:
                    target = action == TuneAction.NextTargetUp?
                        shootMotorVelocity.upValue(): shootMotorVelocity.downValue();
                    shooter.setShootMotorRPM(target, null);
                    break;

                case Stop:
                    shooter.stopShootMotors();
                    break;
            }
        }
        else if (shooter.panMotor != null && tuneItemName.equalsIgnoreCase(PanMotorParams.MOTOR_NAME))
        {
            if (action == TuneAction.Stop)
            {
                shooter.panMotor.cancel();
            }
            else if (!panZeroValid)
            {
                shooter.tracer.traceWarn(instanceName, "Pan zero is not valid, tune target not set.");
            }
            else if (action == TuneAction.GoToTarget)
            {
                target = Dashboard.TuneSubsystem.target;
                shooter.panMotor.setPosition(instanceName, 0.0, target, true, null, null, 0.0);
            }
            else
            {
                target = action == TuneAction.NextTargetUp?
                    shooter.panMotor.presetPositionUp(null, null): shooter.panMotor.presetPositionDown(null, null);
            }
        }
        else if (shooter.tiltMotor != null && tuneItemName.equalsIgnoreCase(TiltMotorParams.MOTOR_NAME))
        {
            switch (action)
            {
                case GoToTarget:
                    target = Dashboard.TuneSubsystem.target;
                    shooter.tiltMotor.setPosition(instanceName, 0.0, target, true, null, null, 0.0);
                    break;

                case NextTargetUp:
                case NextTargetDown:
                    target = action == TuneAction.NextTargetUp?
                        shooter.tiltMotor.presetPositionUp(null, null):
                        shooter.tiltMotor.presetPositionDown(null, null);
                    break;

                case Stop:
                    shooter.tiltMotor.cancel();
                    break;
            }
        }

        if (target != null)
        {
            if (action != TuneAction.GoToTarget)
            {
                // Preset target: show it on the Dashboard.
                Dashboard.TuneSubsystem.target = target;
                dashboard.updateFtcDashboardConfig();
            }
            shooter.tracer.traceInfo(instanceName, "Tune %s: action=%s, target=%.3f", tuneItemName, action, target);
        }
        else if (action == TuneAction.Stop)
        {
            shooter.tracer.traceInfo(instanceName, "Tune %s: action=%s", tuneItemName, action);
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

    /**
     * This method appends the shooter state to its data log entries: flywheel, pan, tilt, transfer and the balls
     * remaining. The currents cost a hardware read (not in the bulk cache), so they are logged only on the slow loop.
     *
     * @param slowLoop specifies true if this is a slow loop, false otherwise.
     */
    @Override
    public void updateDataLog(boolean slowLoop)
    {
        TrcMotor motor = shooter.getShootMotor1();

        flywheelRpmEntry.append(shooter.getShootMotor1RPM());
        flywheelTargetRpmEntry.append(shooter.getShootMotor1TargetRPM());
        flywheelPowerEntry.append(motor.getPower());
        if (slowLoop)
        {
            flywheelCurrentEntry.append(motor.getCurrent());
        }

        motor = shooter.getPanMotor();
        if (motor != null)
        {
            panAngleEntry.append(motor.getPosition());
            panTargetEntry.append(motor.getPidTarget());
            panPowerEntry.append(motor.getPower());
        }

        motor = shooter.getTiltMotor();
        if (motor != null)
        {
            tiltAngleEntry.append(motor.getPosition());
            tiltTargetEntry.append(motor.getPidTarget());
            tiltPowerEntry.append(motor.getPower());
        }

        if (transfer != null)
        {
            transferPowerEntry.append(transfer.getPower());
            if (slowLoop)
            {
                transferCurrentEntry.append(transfer.getCurrent());
            }
        }

        if (shootSequencer != null)
        {
            ballsEntry.append(shootSequencer.getBallsRemaining());
        }
    }   //updateDataLog

    /**
     * This method update the dashboard with the subsystem status. Logged values come from the data log entries
     * (updateDataLog); only the raw encoder readings, which are not logged, are read here.
     *
     * @param lineNum specifies the starting line number to print the subsystem status.
     * @param slowLoop specifies true if this is a slow loop, false otherwise.
     * @return updated line number for the next subsystem to print.
     */
    @Override
    public int updateStatus(int lineNum, boolean slowLoop)
    {
        if (activeChar != null && !activeChar.isActive())
        {
            finishCharacterization();
        }

        String tuneItemName = getTuneItemName();
        if (slowLoop && tuneItemName != null)
        {
            if (tuneItemName.equalsIgnoreCase(TUNE_FLYWHEEL_CHAR_NAME) && flywheelChar != null)
            {
                lineNum = flywheelChar.displayStatus(lineNum);
            }
            else if (tuneItemName.equalsIgnoreCase(TUNE_PAN_CHAR_NAME) && panChar != null)
            {
                lineNum = panChar.displayStatus(lineNum);
            }
        }

        if (slowLoop)
        {
            TrcMotor motor;

            dashboard.displayPrintf(
                lineNum++, "%sMotor1: power=%.3f, current=%.3f, vel=%.3f, target=%.3f",
                SUBSYSTEM_NAME, flywheelPowerEntry.getLastValue(), flywheelCurrentEntry.getLastValue(),
                flywheelRpmEntry.getLastValue(), flywheelTargetRpmEntry.getLastValue());

            motor = shooter.getPanMotor();
            if (motor != null)
            {
                dashboard.displayPrintf(
                    lineNum++, "%sPanMotor: power=%.3f, pos=%.3f/%.3f (rawEnc=%f)",
                    SUBSYSTEM_NAME, panPowerEntry.getLastValue(), panAngleEntry.getLastValue(),
                    panTargetEntry.getLastValue(),
                    turretAbsEnc != null? turretAbsEnc.getRawPosition(): motor.getEncoderRawPosition());
            }

            motor = shooter.getTiltMotor();
            if (motor != null)
            {
                dashboard.displayPrintf(
                    lineNum++, "%sTiltMotor: power=%.3f, pos=%.3f/%.3f (rawEnc=%f)",
                    SUBSYSTEM_NAME, tiltPowerEntry.getLastValue(), tiltAngleEntry.getLastValue(),
                    tiltTargetEntry.getLastValue(), motor.getEncoderRawPosition());
            }

            if (transfer != null)
            {
                dashboard.displayPrintf(
                    lineNum++, "%sTransfer: power=%.3f, current=%.3f",
                    SUBSYSTEM_NAME, transferPowerEntry.getLastValue(), transferCurrentEntry.getLastValue());
            }
        }

        if (RobotParams.Preferences.debugFlywheel)
        {
            dashboard.putNumber(Dashboard.INPUT_RANGE_LOW, 0.0);
            dashboard.putNumber(Dashboard.TUNE_TARGET, flywheelTargetRpmEntry.getLastValue());
            dashboard.putNumber(Dashboard.TUNE_INPUT, flywheelRpmEntry.getLastValue());
        }
        // The following entries need to be updated at fast rate for plotting graphs.
        if (tuneItemName != null)
        {
            if (tuneItemName.equalsIgnoreCase(ShootMotorParams.MOTOR1_NAME))
            {
                dashboard.putNumber(Dashboard.INPUT_RANGE_LOW, 0.0);
                dashboard.putNumber(Dashboard.TUNE_TARGET, Dashboard.TuneSubsystem.target);
                dashboard.putNumber(Dashboard.TUNE_INPUT, flywheelRpmEntry.getLastValue());
            }
            else if (shooter.panMotor != null && tuneItemName.equalsIgnoreCase(PanMotorParams.MOTOR_NAME))
            {
                dashboard.putNumber(Dashboard.INPUT_RANGE_LOW, PanMotorParams.MIN_POS);
                dashboard.putNumber(Dashboard.TUNE_TARGET, Dashboard.TuneSubsystem.target);
                dashboard.putNumber(Dashboard.TUNE_INPUT, panAngleEntry.getLastValue());
            }
            else if (shooter.tiltMotor != null && tuneItemName.equalsIgnoreCase(TiltMotorParams.MOTOR_NAME))
            {
                dashboard.putNumber(Dashboard.INPUT_RANGE_LOW, TiltMotorParams.MIN_POS);
                dashboard.putNumber(Dashboard.TUNE_TARGET, Dashboard.TuneSubsystem.target);
                dashboard.putNumber(Dashboard.TUNE_INPUT, tiltAngleEntry.getLastValue());
            }
        }

        return lineNum;
    }   //updateStatus

    /**
     * This method is called to copy the current tune parameters of the tune item to the Dashboard.
     *
     * @param tuneItemName specifies the name of the tune item.
     */
    @Override
    public void updateParamsToDashboard(String tuneItemName)
    {
        boolean foundMatch = false;

        if (tuneItemName.equalsIgnoreCase(TUNE_FLYWHEEL_CHAR_NAME) || tuneItemName.equalsIgnoreCase(TUNE_PAN_CHAR_NAME))
        {
            // No Dashboard parameters: the mechanism and its travel range are fixed.
            if (tuneItemName.equalsIgnoreCase(TUNE_PAN_CHAR_NAME))
            {
                shooter.tracer.traceInfo(
                    instanceName, "%s: turret between %.1f and %.1f deg, max power %.2f.",
                    tuneItemName, PanMotorParams.MIN_POS, PanMotorParams.MAX_POS, PanMotorParams.POWER_LIMIT);
            }
            else
            {
                shooter.tracer.traceInfo(instanceName, "%s: flywheel, both directions.", tuneItemName);
            }
        }
        else if (tuneItemName.equalsIgnoreCase(ShootMotorParams.MOTOR1_NAME))
        {
            setDashboardPidParams(ShootMotorParams.motorPidParams);
            Dashboard.TuneSubsystem.pidTolerance = ShootMotorParams.PID_TOLERANCE;
            Dashboard.TuneSubsystem.useSoftwarePid = ShootMotorParams.USE_SOFTWARE_PID;
            Dashboard.TuneSubsystem.target = shootMotorVelocity.getValue();
            foundMatch = true;
        }
        else if (shooter.panMotor != null && tuneItemName.equalsIgnoreCase(PanMotorParams.MOTOR_NAME))
        {
            setDashboardPidParams(
                turretAbsEnc != null? PanMotorParams.melonboticsPidParams: PanMotorParams.absEncPidParams);
            Dashboard.TuneSubsystem.pidTolerance = PanMotorParams.PID_TOLERANCE;
            // Position servo has internal position control only.
            Dashboard.TuneSubsystem.useSoftwarePid =
                !PanMotorParams.USE_POS_SERVO_MODE && PanMotorParams.USE_SOFTWARE_PID;
            Dashboard.TuneSubsystem.target = PanMotorParams.FRONT_POS;
            foundMatch = true;
        }
        else if (shooter.tiltMotor != null && tuneItemName.equalsIgnoreCase(TiltMotorParams.MOTOR_NAME))
        {
            setDashboardPidParams(TiltMotorParams.motorPidParams);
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
                instanceName,
                "%s: pidCoeffs=%s, ffCoeffs=%s, voltageGain=%s, pidTolerance=%.1f, useSoftwarePid=%s, target=%.3f",
                tuneItemName, Dashboard.TuneSubsystem.pidCoeffs, Dashboard.TuneSubsystem.ffCoeffs,
                Dashboard.TuneSubsystem.voltageGain, Dashboard.TuneSubsystem.pidTolerance,
                Dashboard.TuneSubsystem.useSoftwarePid, Dashboard.TuneSubsystem.target);
        }
    }   //updateParamsToDashboard

    /**
     * This method is called to apply the Dashboard tune parameters to the tune item. It doesn't move the item (see
     * tuneSubsystem).
     *
     * @param tuneItemName specifies the name of the tune item.
     */
    @Override
    public void updateParamsFromDashboard(String tuneItemName)
    {
        TrcPidController.FFCoefficients dashFF = Dashboard.TuneSubsystem.ffCoeffs;
        TrcMotor.PidParams pidParams = new TrcMotor.PidParams()
            .setPidCoefficients(Dashboard.TuneSubsystem.pidCoeffs)
            .setFFCoefficients(dashFF.kS, dashFF.kV, dashFF.kA)
            .setVoltageGainEnabled(Dashboard.TuneSubsystem.voltageGain)
            .setStaticFrictionRamp(Dashboard.TuneSubsystem.staticFrictionRamp)
            .setPidControlParams(
                Dashboard.TuneSubsystem.pidTolerance, Dashboard.TuneSubsystem.useSoftwarePid);
        boolean foundMatch = false;

        if (tuneItemName.equalsIgnoreCase(ShootMotorParams.MOTOR1_NAME))
        {
            shooter.shootMotor1.setVelocityPidParameters(pidParams, null);
            foundMatch = true;
        }
        else if (shooter.panMotor != null && tuneItemName.equalsIgnoreCase(PanMotorParams.MOTOR_NAME))
        {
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
            foundMatch = true;
        }
        else if (shooter.tiltMotor != null && tuneItemName.equalsIgnoreCase(TiltMotorParams.MOTOR_NAME))
        {
            shooter.tiltMotor.setPositionPidParameters(pidParams, null);
            foundMatch = true;
        }

        if (foundMatch)
        {
            shooter.tracer.traceInfo(instanceName, "Tune %s: pidParams=%s", tuneItemName, pidParams);
        }
    }   //updateParamsFromDashboard

    /**
     * This method copies the PID and feedforward parameters of a tune item to the Dashboard tune fields.
     *
     * @param pidParams specifies the configured PID parameters of the tune item.
     */
    private void setDashboardPidParams(TrcMotor.PidParams pidParams)
    {
        TrcPidController.FFCoefficients ffCoeffs = pidParams.ffCoeffs;

        Dashboard.TuneSubsystem.pidCoeffs.setAs(pidParams.pidCoeffs);
        if (ffCoeffs != null)
        {
            Dashboard.TuneSubsystem.ffCoeffs.kS = ffCoeffs.kS;
            Dashboard.TuneSubsystem.ffCoeffs.kV = ffCoeffs.kV;
            Dashboard.TuneSubsystem.ffCoeffs.kA = ffCoeffs.kA;
        }
        else
        {
            Dashboard.TuneSubsystem.ffCoeffs.kS = Dashboard.TuneSubsystem.ffCoeffs.kV
                                                = Dashboard.TuneSubsystem.ffCoeffs.kA = 0.0;
        }
        Dashboard.TuneSubsystem.voltageGain = pidParams.voltageGainEnabled;
        Dashboard.TuneSubsystem.staticFrictionRamp =
            pidParams.staticFrictionRamp != null? pidParams.staticFrictionRamp: pidParams.pidTolerance;
    }   //setDashboardPidParams

    /**
     * This method starts the characterization of a tune item (flywheel or turret).
     *
     * @param tuneItemName specifies the characterization tune item.
     */
    private void startCharacterization(String tuneItemName)
    {
        boolean isPan = tuneItemName.equalsIgnoreCase(TUNE_PAN_CHAR_NAME);
        CmdMechanismCharacterization charCmd = isPan? panChar: flywheelChar;

        if (charCmd == null)
        {
            shooter.tracer.traceWarn(instanceName, "Tune %s: not available on this robot.", tuneItemName);
        }
        else if (isCharacterizationActive())
        {
            shooter.tracer.traceInfo(instanceName, "Tune %s: %s is already running.", tuneItemName, activeCharName);
        }
        else if (isPan && !panZeroValid)
        {
            shooter.tracer.traceWarn(instanceName, "Pan zero is not valid, %s not started.", tuneItemName);
        }
        else
        {
            // The CR servo's power is a speed command to the servo, not a voltage: fit in power units.
            charCmd.setParams(
                isPan?
                    CmdMechanismCharacterization.Params.forPosition(PanMotorParams.MIN_POS, PanMotorParams.MAX_POS)
                        .setPowerModel(PanMotorParams.MOTOR_TYPE == MotorType.CRServo)
                        .setMaxPower(PanMotorParams.POWER_LIMIT):
                    CmdMechanismCharacterization.Params.forVelocity());
            // Once started, TrcCommand runs it: nothing here drives it.
            charCmd.start();
            activeChar = charCmd;
            activeCharName = tuneItemName;
            shooter.tracer.traceInfo(instanceName, "Tune %s: started.", tuneItemName);
        }
    }   //startCharacterization

    /**
     * This method stops the characterization if one is running. It discards the samples, nothing is loaded.
     */
    private void stopCharacterization()
    {
        if (isCharacterizationActive())
        {
            activeChar.cancel();
            shooter.tracer.traceInfo(instanceName, "Tune %s: stopped.", activeCharName);
        }
    }   //stopCharacterization

    /**
     * This method checks if a characterization is running.
     *
     * @return true if a characterization is running, false otherwise.
     */
    public boolean isCharacterizationActive()
    {
        return activeChar != null && activeChar.isActive();
    }   //isCharacterizationActive

    /**
     * This method is called once a characterization has ended. With a usable result, it loads the manual tune item
     * of the mechanism (the flywheel or pan item, as AltFunc+Start would) and replaces its Dashboard gains with the
     * fitted ones, so the Start button on it tries them. AltFunc+Start on the manual item reloads the configured
     * gains, discarding the fitted ones.
     */
    private void finishCharacterization()
    {
        CmdMechanismCharacterization charCmd = activeChar;
        String charName = activeCharName;

        activeChar = null;
        activeCharName = null;
        if (!charCmd.hasUsableResult())
        {
            shooter.tracer.traceWarn(
                instanceName,
                "Tune %s: no usable result (stopped, or poor fit: see the trace log), Dashboard unchanged.",
                charName);
        }
        else
        {
            boolean isPan = charName.equalsIgnoreCase(TUNE_PAN_CHAR_NAME);
            String manualName = isPan? PanMotorParams.MOTOR_NAME: ShootMotorParams.MOTOR1_NAME;
            TrcMotorModel.Fit fit = charCmd.getFit();

            TrcSubsystem.loadTuneParams(manualName);
            Dashboard.TuneSubsystem.subsystemName = manualName;
            if (isPan)
            {
                TrcMotorModel.PositionGains gains = charCmd.getPositionGains();
                Dashboard.TuneSubsystem.pidCoeffs.setAs(
                    new TrcPidController.PidCoefficients(gains.kP, 0.0, gains.kD, 0.0, 0.0));
            }
            else
            {
                Dashboard.TuneSubsystem.pidCoeffs.setAs(
                    new TrcPidController.PidCoefficients(charCmd.getVelocityKp(), 0.0, 0.0, 0.0, 0.0));
            }
            Dashboard.TuneSubsystem.ffCoeffs.kS = fit.kS;
            Dashboard.TuneSubsystem.ffCoeffs.kV = fit.kV;
            Dashboard.TuneSubsystem.ffCoeffs.kA = fit.kA;
            // Gains are in volts unless the fit used power (CR servo).
            Dashboard.TuneSubsystem.voltageGain = !(isPan && PanMotorParams.MOTOR_TYPE == MotorType.CRServo);
            dashboard.updateFtcDashboardConfig();
            shooter.tracer.traceInfo(
                instanceName, "Tune %s: loaded into %s: pidCoeffs=%s, ffCoeffs=%s, voltageGain=%s.",
                charName, manualName, Dashboard.TuneSubsystem.pidCoeffs, Dashboard.TuneSubsystem.ffCoeffs,
                Dashboard.TuneSubsystem.voltageGain);
        }
    }   //finishCharacterization

}   //class Shooter
