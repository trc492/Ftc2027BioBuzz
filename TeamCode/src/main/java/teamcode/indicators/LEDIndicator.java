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

package teamcode.indicators;

import ftclib.drivebase.FtcRobotBase;
import ftclib.drivebase.FtcRobotBase.IndicatorInfo;
import ftclib.driverio.FtcGobildaIndicatorLight;
import ftclib.driverio.FtcGobildaPrism;
import ftclib.driverio.FtcRevBlinkin;
import teamcode.RobotParams;
import trclib.drivebase.TrcDriveBase;
import trclib.driverio.TrcGobildaIndicatorLight;
import trclib.driverio.TrcPriorityIndicator;
import trclib.driverio.TrcRevBlinkin.RevLedPattern;
import trclib.robotcore.TrcDbgTrace;

/**
 * This class encapsulates the LED controller to provide a priority indicator showing the status of the robot.
 */
public class LEDIndicator
{
    private static final String moduleName = LEDIndicator.class.getSimpleName();
    // LED device names.
    public static final String STATUS_LED_NAME = "StatusLED";
    public static final String INTAKE_LED_NAME = "IntakeLED";
    public static final String SHOOTER_LED_NAME = "ShooterLED";
    // LED pattern names.
    public static final String YELLOW_POLLEN = "YellowPollen";
    public static final String RED_NECTAR = "RedNectar";
    public static final String BLUE_NECTAR = "BlueNectar";
    public static final String RED_SCORING_HIVE = RobotParams.Game.RED_SCORING_CLUSTER;
    public static final String RED_AUDIENCE_HIVE = RobotParams.Game.RED_AUDIENCE_CLUSTER;
    public static final String BLUE_AUDIENCE_HIVE = RobotParams.Game.BLUE_AUDIENCE_CLUSTER;
    public static final String BLUE_SCORING_HIVE = RobotParams.Game.BLUE_SCORING_CLUSTER;
    public static final String NOT_FOUND = "NotFound";
    public static final String SEARCHING_RED_HIVE = "SearchingRedHive";
    public static final String SEARCHING_BLUE_HIVE = "SearchingBlueHive";
    public static final String DRIVE_FIELD_MODE = "FieldMode";
    public static final String DRIVE_ROBOT_MODE = "RobotMode";
    public static final String DRIVE_INVERTED_MODE = "InvertedMode";
    public static final String OFF = "Off";

    private static final TrcPriorityIndicator.Pattern[] statusLEDBlinkinPatternPriorities =
    {
        // Highest priority.
        new TrcPriorityIndicator.Pattern(RED_SCORING_HIVE, RevLedPattern.SolidRed, 0.5, 0.0),
        new TrcPriorityIndicator.Pattern(RED_AUDIENCE_HIVE, RevLedPattern.SolidRed, 0.5, 0.0),
        new TrcPriorityIndicator.Pattern(BLUE_AUDIENCE_HIVE, RevLedPattern.SolidBlue, 0.5, 0.0),
        new TrcPriorityIndicator.Pattern(BLUE_SCORING_HIVE, RevLedPattern.SolidBlue, 0.5, 0.0),
        new TrcPriorityIndicator.Pattern(NOT_FOUND, RevLedPattern.SolidYellow, 0.5, 0.0),
        new TrcPriorityIndicator.Pattern(SEARCHING_RED_HIVE, RevLedPattern.SolidRed, 0.5, 0.0),
        new TrcPriorityIndicator.Pattern(SEARCHING_BLUE_HIVE, RevLedPattern.SolidBlue, 0.5, 0.0),
        new TrcPriorityIndicator.Pattern(DRIVE_FIELD_MODE, RevLedPattern.SolidAqua, 0.5, 0.0),
        new TrcPriorityIndicator.Pattern(DRIVE_ROBOT_MODE, RevLedPattern.SolidWhite, 0.5, 0.0),
        new TrcPriorityIndicator.Pattern(DRIVE_INVERTED_MODE, RevLedPattern.SolidOrange, 0.5, 0.0),
        new TrcPriorityIndicator.Pattern(OFF, RevLedPattern.SolidBlack)
        // Lowest priority.
    };

    private static final TrcPriorityIndicator.Pattern[] statusLEDPrismPatternPriorities =
        {
            // Highest priority.
            new TrcPriorityIndicator.Pattern(RED_SCORING_HIVE, FtcGobildaPrism.solidRed, 0.5, 0.0),
            new TrcPriorityIndicator.Pattern(BLUE_SCORING_HIVE, FtcGobildaPrism.solidBlue, 0.5, 0.0),
            new TrcPriorityIndicator.Pattern(RED_AUDIENCE_HIVE, FtcGobildaPrism.blinkRed, 0.5, 0.0),
            new TrcPriorityIndicator.Pattern(BLUE_AUDIENCE_HIVE, FtcGobildaPrism.blinkBlue, 0.5, 0.0),
            new TrcPriorityIndicator.Pattern(NOT_FOUND, FtcGobildaPrism.solidYellow, 0.5, 0.0),
            new TrcPriorityIndicator.Pattern(SEARCHING_RED_HIVE, FtcGobildaPrism.solidRed, 0.5, 0.0),
            new TrcPriorityIndicator.Pattern(SEARCHING_BLUE_HIVE, FtcGobildaPrism.solidBlue, 0.5, 0.0),
            new TrcPriorityIndicator.Pattern(DRIVE_FIELD_MODE, FtcGobildaPrism.solidTeal, 0.5, 0.0),
            new TrcPriorityIndicator.Pattern(DRIVE_ROBOT_MODE, FtcGobildaPrism.solidWhite, 0.5, 0.0),
            new TrcPriorityIndicator.Pattern(DRIVE_INVERTED_MODE, FtcGobildaPrism.solidOrange, 0.5, 0.0),
            new TrcPriorityIndicator.Pattern(OFF, FtcGobildaPrism.solidBlack)
            // Lowest priority.
        };
    private static final TrcPriorityIndicator.Pattern[] colorBlobLEDPatternPriorities =
    {
        // Highest priority.
        new TrcPriorityIndicator.Pattern(YELLOW_POLLEN, TrcGobildaIndicatorLight.GobildaLedPattern.Yellow, 0.25, 0.25),
        new TrcPriorityIndicator.Pattern(RED_NECTAR, TrcGobildaIndicatorLight.GobildaLedPattern.Red, 0.25, 0.25),
        new TrcPriorityIndicator.Pattern(BLUE_NECTAR, TrcGobildaIndicatorLight.GobildaLedPattern.Blue, 0.25, 0.25),
        new TrcPriorityIndicator.Pattern(OFF, TrcGobildaIndicatorLight.GobildaLedPattern.Black)
        // Lowest priority.
    };

    public final TrcDbgTrace tracer;
    private TrcPriorityIndicator statusIndicator = null;
    private TrcPriorityIndicator intakeIndicator = null;
    private TrcPriorityIndicator shooterIndicator = null;

    /**
     * Constructor: Create an instance of the object.
     *
     * @param indicatorsInfo specifies an array of indicator info, one for each LED device.
     */
    public LEDIndicator(IndicatorInfo[] indicatorsInfo)
    {
        tracer = new TrcDbgTrace();

        for (IndicatorInfo info: indicatorsInfo)
        {
            switch (info.name)
            {
                case STATUS_LED_NAME:
                    if (statusIndicator != null)
                    {
                        throw new IllegalArgumentException("statusIndicator already exists.");
                    }
                    else
                    {
                        tracer.traceInfo(moduleName, "Creating " + info.name);
                        statusIndicator = createIndicator(info);
                        statusIndicator.setPatternPriorities(
                            info.type == FtcRobotBase.IndicatorType.RevBlinkin?
                                statusLEDBlinkinPatternPriorities: statusLEDPrismPatternPriorities);
                        statusIndicator.reset();
                    }
                    break;

                case INTAKE_LED_NAME:
                    if (intakeIndicator != null)
                    {
                        throw new IllegalArgumentException("intakeIndicator already exists.");
                    }
                    else
                    {
                        tracer.traceInfo(moduleName, "Creating " + info.name);
                        intakeIndicator = createIndicator(info);
                        intakeIndicator.setPatternPriorities(colorBlobLEDPatternPriorities);
                        intakeIndicator.reset();
                    }
                    break;

                case SHOOTER_LED_NAME:
                    if (shooterIndicator != null)
                    {
                        throw new IllegalArgumentException("shooterIndicator already exists.");
                    }
                    else
                    {
                        tracer.traceInfo(moduleName, "Creating " + info.name);
                        shooterIndicator = createIndicator(info);
                        shooterIndicator.setPatternPriorities(colorBlobLEDPatternPriorities);
                        shooterIndicator.reset();
                    }
                    break;
            }
        }
    }   //LEDIndicator

    /**
     * This method creates the specified indicator type device.
     *
     * @param info specifies the indicator info.
     * @return created indicator type.
     */
    private TrcPriorityIndicator createIndicator(IndicatorInfo info)
    {
        TrcPriorityIndicator indicator = null;

        switch (info.type)
        {
            case RevBlinkin:
                indicator = new FtcRevBlinkin(info.name);
                break;

            case GoBildaPrism:
                indicator = new FtcGobildaPrism(info.name);
                break;

            case GoBildaIndicatorLight:
                indicator = new FtcGobildaIndicatorLight(info.name);
                break;
        }

        return indicator;
    }   //createIndicator

    /**
     * This method turns all LED indicator patterns off.
     */
    public void reset()
    {
        if (statusIndicator != null)
        {
            statusIndicator.reset();
        }

        if (intakeIndicator != null)
        {
            intakeIndicator.reset();
        }

        if (shooterIndicator != null)
        {
            shooterIndicator.reset();
        }
    }   //reset

    /**
     * This method sets the statusLED pattern ON or OFF.
     *
     * @param patternName specifies the name of the LED pattern to turn on.
     */
    public void setStatusPattern(String patternName, boolean on)
    {
        if (statusIndicator != null)
        {
            statusIndicator.setPatternState(patternName, on);
        }
    }   //setStatusPattern

    /**
     * This method clears all vision AprilTag detected states.
     */
    public void setAprilTagPatternsOff()
    {
        if (statusIndicator != null)
        {
            statusIndicator.setPatternState(RED_SCORING_HIVE, false);
            statusIndicator.setPatternState(RED_AUDIENCE_HIVE, false);
            statusIndicator.setPatternState(BLUE_AUDIENCE_HIVE, false);
            statusIndicator.setPatternState(BLUE_SCORING_HIVE, false);
            statusIndicator.setPatternState(NOT_FOUND, false);
        }
    }   //setAprilTagPatternsOff

    /**
     * This method sets the Intake LED pattern state.
     *
     * @param colorBlobName specifies the colorblob name.
     * @param on specifies true to turn it ON, false to turn if OFF.
     */
    public void setIntakePatternState(String colorBlobName, boolean on)
    {
        if (intakeIndicator != null)
        {
            intakeIndicator.setPatternState(colorBlobName, on);
        }
    }   //setIntakePatternState

    /**
     * This method sets the Shooter LED pattern state.
     *
     * @param colorBlobName specifies the colorblob name.
     * @param on specifies true to turn it ON, false to turn if OFF.
     */
    public void setShooterPatternState(String colorBlobName, boolean on)
    {
        if (intakeIndicator != null)
        {
            shooterIndicator.setPatternState(colorBlobName, on);
        }
    }   //setShooterPatternState

    /**
     * This method sets the statusLED to indicate the drive orientation mode of the robot.
     *
     * @param orientation specifies the drive orientation mode.
     */
    public void setDriveOrientation(TrcDriveBase.DriveOrientation orientation)
    {
        if (statusIndicator != null)
        {
            switch (orientation)
            {
                case Inverted:
                    statusIndicator.setPatternState(DRIVE_INVERTED_MODE, true);
                    statusIndicator.setPatternState(DRIVE_ROBOT_MODE, false);
                    statusIndicator.setPatternState(DRIVE_FIELD_MODE, false);
                    break;

                case Robot:
                    statusIndicator.setPatternState(DRIVE_INVERTED_MODE, false);
                    statusIndicator.setPatternState(DRIVE_ROBOT_MODE, true);
                    statusIndicator.setPatternState(DRIVE_FIELD_MODE, false);
                    break;

                case Field:
                    statusIndicator.setPatternState(DRIVE_INVERTED_MODE, false);
                    statusIndicator.setPatternState(DRIVE_ROBOT_MODE, false);
                    statusIndicator.setPatternState(DRIVE_FIELD_MODE, true);
                    break;
            }
        }
    }   //setDriveOrientation

}   //class LEDIndicator
