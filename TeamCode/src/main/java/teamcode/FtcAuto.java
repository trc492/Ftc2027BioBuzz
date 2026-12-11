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

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;

import java.io.File;
import java.util.Locale;

import ftclib.driverio.FtcChoiceMenu;
import ftclib.driverio.FtcDashboard;
import ftclib.driverio.FtcMatchInfo;
import ftclib.driverio.FtcMenu;
import ftclib.driverio.FtcValueMenu;
import ftclib.robotcore.FtcOpMode;
import teamcode.autocommands.CmdBioBuzzLeftAuto;
import teamcode.autocommands.CmdBioBuzzRightAuto;
import teamcode.autocommands.CmdPasteurLeftAuto;
import teamcode.autocommands.CmdPasteurRightAuto;
import teamcode.autocommands.CmdPasteurRightSoloAuto;
import teamcode.autocommands.CmdPasteurRightWithAllianceAuto;
import teamcode.autocommands.CmdTuringLeftAuto;
import teamcode.autocommands.CmdTuringRightAuto;
import teamcode.vision.Vision;
import trclib.command.CmdPidDrive;
import trclib.command.CmdPurePursuitDrive;
import trclib.command.CmdTimedDrive;
import trclib.pathdrive.TrcPose2D;
import trclib.robotcore.TrcDbgTrace;
import trclib.robotcore.TrcRobot;
import trclib.timer.TrcTimer;

/**
 * This class contains the Autonomous Mode program.
 */
@Autonomous(name="FtcAutonomous", group="Ftc3543", preselectTeleOp="FtcTeleOp")
public class FtcAuto extends FtcOpMode
{
    private final String moduleName = getClass().getSimpleName();
    //
    // Auto choices enums.
    //
    public enum AutoStartPos
    {
        Left,
        Right
    }   //enum AutoStartPos

    public enum AutoStrategy
    {
        BioBuzzAuto,
        TuringAuto,
        PasteurAuto,
        PurePursuitDrive,
        PidDrive,
        TimedDrive,
        DoNothing
    }   //enum AutoStrategy

    public enum PasteurAutoType
    {
        Main,
        RightSolo,
        RightWithAlliance
    }   //enum PasteurAutoType

    public enum PasteurLeftAutoType
    {
        PreloadPark,
        PreloadFlowerPark,
        ParkOnly
    }   //enum PasteurLeftAutoType

    public enum GardenPickupType
    {
        Vertical,
        Horizontal
    }   //enum GardenPickupType

    public enum PurePursuitDrivePath
    {
        Path1,
        Path2
    }   //enum PurePursuitDrivePath

    public enum DriveLane
    {
        Side,
        Hive
    }   //enum DriveLane

    public enum ScorePos
    {
        Close,
        // Middle,
        Far
    }   //enum ScorePos

    public enum ParkPos
    {
        Left,
        Right
    }   //enum ParkPos

    /**
     * This class stores the autonomous menu choices.
     */
    public static class AutoChoices
    {
        // Standard choice menus.
        private FtcChoiceMenu<Robot.Alliance> allianceMenu;
        private FtcChoiceMenu<AutoStartPos> startPosMenu;
        private FtcValueMenu startDelayMenu;
        private FtcChoiceMenu<AutoStrategy> strategyMenu;
        private FtcChoiceMenu<PurePursuitDrivePath> ppDrivePathMenu;
        private FtcValueMenu xTargetMenu;
        private FtcValueMenu yTargetMenu;
        private FtcValueMenu turnTargetMenu;
        private FtcValueMenu drivePowerMenu;
        private FtcValueMenu turnPowerMenu;
        private FtcValueMenu timedDrivePowerMenu;
        private FtcValueMenu timedDriveTimeMenu;
        // Game specific choice menus.
        private FtcChoiceMenu<PasteurAutoType> pasteurAutoMenu;
        private FtcChoiceMenu<PasteurLeftAutoType> pasteurLeftAutoMenu;
        private FtcChoiceMenu<GardenPickupType> gardenPickupMenu;
        private FtcChoiceMenu<Boolean> lookBackMenu;
        private FtcChoiceMenu<Boolean> useTipVisionMenu;
        private FtcChoiceMenu<Boolean> partnerCanScoreMenu;
        private FtcChoiceMenu<DriveLane> driveLaneMenu;
        private FtcChoiceMenu<ScorePos> scorePosMenu;
        private FtcChoiceMenu<ParkPos> parkPosMenu;
        // Standard auto choices.
        public AutoStartPos startPos = null;
        public AutoStrategy strategy = null;
        public double startDelay = 0.0;
        public double xDriveDistance = 0.0;
        public double yDriveDistance = 0.0;
        public double turnAngle = 0.0;
        public double drivePower = 0.0;
        public double turnPower = 0.0;
        public double timedDrivePower = 0.0;
        public double timedDriveTime = 0.0;
        public String purePursuitPathFile = null;
        // Game specific choices.
        public PasteurAutoType pasteurAutoType = PasteurAutoType.Main;
        public PasteurLeftAutoType pasteurLeftAutoType = PasteurLeftAutoType.PreloadFlowerPark;
        public GardenPickupType gardenPickupType = GardenPickupType.Vertical;
        public boolean lookBack = false;
        public boolean useTipVision = false;
        public boolean partnerCanScore = false;
        public DriveLane driveLane = DriveLane.Side;
        public ScorePos scorePos = ScorePos.Far;
        public ParkPos parkPos = ParkPos.Left;

        /**
         * This method creates all the AutoChoices menus. This method must be called after FtcDashboard is created.
         * This means this method cannot be called before FtcOpMode.runOpMode is called. In other words, don't call
         * this during static object instantiation time.
         */
        private void createMenus()
        {
            //
            // Construct menus.
            //
            // Standard choice menus.
            allianceMenu = new FtcChoiceMenu<>("Alliance:", null);
            startPosMenu = new FtcChoiceMenu<>("Start Position:", allianceMenu);
            startDelayMenu = new FtcValueMenu("Start delay:", startPosMenu, 0.0, 30.0, 1.0, 0.0, " %.0f sec");
            strategyMenu = new FtcChoiceMenu<AutoStrategy>("Auto Strategies:", startDelayMenu)
            {
                /**
                 * This method returns the next menu to go to according to the current strategy choice.
                 *
                 * @return Pasteur auto type menu for Pasteur Auto with the Right start position, Pasteur left auto
                 *         type menu for Pasteur Auto with the Left start position (it does not use the score
                 *         position), otherwise the child menu of the current choice.
                 */
                @Override
                public FtcMenu getChildMenu()
                {
                    if (getCurrentChoiceObject() == AutoStrategy.PasteurAuto)
                    {
                        return startPosMenu.getCurrentChoiceObject() == AutoStartPos.Right?
                            pasteurAutoMenu: pasteurLeftAutoMenu;
                    }
                    return super.getChildMenu();
                }   //getChildMenu
            };
            ppDrivePathMenu = new FtcChoiceMenu<>("PurePursuit Drive Path:", strategyMenu);
            xTargetMenu = new FtcValueMenu("xTarget:", strategyMenu, -12.0, 12.0, 0.5, 4.0, " %.1f ft");
            yTargetMenu = new FtcValueMenu("yTarget:", xTargetMenu, -12.0, 12.0, 0.5, 4.0, " %.1f ft");
            turnTargetMenu = new FtcValueMenu("turnTarget:", yTargetMenu, -180.0, 180.0, 5.0, 90.0, " %.0f deg");
            drivePowerMenu = new FtcValueMenu("Drive power:", turnTargetMenu, -1.0, 1.0, 0.1, 0.5, " %.1f");
            turnPowerMenu = new FtcValueMenu("Turn power:", drivePowerMenu, -1.0, 1.0, 0.1, 0.5, " %.1f");
            timedDrivePowerMenu = new FtcValueMenu("Drive power:", strategyMenu, -1.0, 1.0, 0.1, 0.5, " %.1f");
            timedDriveTimeMenu = new FtcValueMenu("Drive time:", timedDrivePowerMenu, 0.0, 30.0, 1.0, 5.0, " %.0f sec");
            // Game specific choice menus.
            pasteurAutoMenu = new FtcChoiceMenu<>("Pasteur Auto Type:", strategyMenu);
            pasteurLeftAutoMenu = new FtcChoiceMenu<>("Pasteur Left Auto Type:", strategyMenu);
            gardenPickupMenu = new FtcChoiceMenu<>("Garden Pickup:", pasteurAutoMenu);
            lookBackMenu = new FtcChoiceMenu<>("Look Back:", strategyMenu);
            useTipVisionMenu = new FtcChoiceMenu<>("Use Tip Vision:", strategyMenu);
            partnerCanScoreMenu = new FtcChoiceMenu<>("Partner Can Score:", useTipVisionMenu);
            driveLaneMenu = new FtcChoiceMenu<>("Drive Lane:", partnerCanScoreMenu);
            scorePosMenu = new FtcChoiceMenu<>("Score Position:", driveLaneMenu);
            parkPosMenu = new FtcChoiceMenu<>("Park Position:", scorePosMenu);
            //
            // Populate choice menus.
            //
            allianceMenu.addChoice("Red", Robot.Alliance.Red, true, startPosMenu);
            allianceMenu.addChoice("Blue", Robot.Alliance.Blue, false, startPosMenu);

            startPosMenu.addChoice("Start Position Left", AutoStartPos.Left, true, startDelayMenu);
            startPosMenu.addChoice("Start Position Right", AutoStartPos.Right, false, startDelayMenu);

            strategyMenu.addChoice("Pasteur Auto", AutoStrategy.PasteurAuto, true, scorePosMenu);
            strategyMenu.addChoice("BioBuzz Auto", AutoStrategy.BioBuzzAuto, false, useTipVisionMenu);
            strategyMenu.addChoice("Turing Auto", AutoStrategy.TuringAuto, false, lookBackMenu);
            strategyMenu.addChoice("PurePursuit Drive", AutoStrategy.PurePursuitDrive, false, ppDrivePathMenu);
            strategyMenu.addChoice("PID Drive", AutoStrategy.PidDrive, false, xTargetMenu);
            strategyMenu.addChoice("Timed Drive", AutoStrategy.TimedDrive, false, timedDrivePowerMenu);
            strategyMenu.addChoice("Do nothing", AutoStrategy.DoNothing, false);

            ppDrivePathMenu.addChoice("Path 1", PurePursuitDrivePath.Path1, true);
            ppDrivePathMenu.addChoice("Path 2", PurePursuitDrivePath.Path2, false);

            // Game specific choices.
            pasteurAutoMenu.addChoice("Main Auto", PasteurAutoType.Main, true, gardenPickupMenu);
            pasteurAutoMenu.addChoice("Right Solo Auto", PasteurAutoType.RightSolo, false, driveLaneMenu);
            pasteurAutoMenu.addChoice(
                "Right With Alliance Auto", PasteurAutoType.RightWithAlliance, false, driveLaneMenu);

            pasteurLeftAutoMenu.addChoice("Preload + Park", PasteurLeftAutoType.PreloadPark, false, parkPosMenu);
            pasteurLeftAutoMenu.addChoice(
                "Preload + Flower + Park", PasteurLeftAutoType.PreloadFlowerPark, true, parkPosMenu);
            pasteurLeftAutoMenu.addChoice("Park Only", PasteurLeftAutoType.ParkOnly, false, parkPosMenu);

            gardenPickupMenu.addChoice("Vertical Balls", GardenPickupType.Vertical, true, scorePosMenu);
            gardenPickupMenu.addChoice("Horizontal Balls", GardenPickupType.Horizontal, false, scorePosMenu);

            lookBackMenu.addChoice("Yes", Boolean.TRUE, false, parkPosMenu);
            lookBackMenu.addChoice("No", Boolean.FALSE, true, parkPosMenu);

            useTipVisionMenu.addChoice("Yes", Boolean.TRUE, true, partnerCanScoreMenu);
            useTipVisionMenu.addChoice("No", Boolean.FALSE, false, partnerCanScoreMenu);

            partnerCanScoreMenu.addChoice("Yes", Boolean.TRUE, true, driveLaneMenu);
            partnerCanScoreMenu.addChoice("No", Boolean.FALSE, false, driveLaneMenu);

            driveLaneMenu.addChoice("Side Lane", DriveLane.Side, true, scorePosMenu);
            driveLaneMenu.addChoice("Under Hive", DriveLane.Hive, false, scorePosMenu);

            scorePosMenu.addChoice("Close", ScorePos.Close, false, parkPosMenu);
            // scorePosMenu.addChoice("Middle", ScorePos.Middle, false, parkPosMenu);
            scorePosMenu.addChoice("Far", ScorePos.Far, true, parkPosMenu);

            parkPosMenu.addChoice("Left", ParkPos.Left, true);
            parkPosMenu.addChoice("Right", ParkPos.Right, false);
            //
            // Link Value Menus to their children.
            //
            startDelayMenu.setChildMenu(strategyMenu);
            xTargetMenu.setChildMenu(yTargetMenu);
            yTargetMenu.setChildMenu(turnTargetMenu);
            turnTargetMenu.setChildMenu(drivePowerMenu);
            drivePowerMenu.setChildMenu(turnPowerMenu);
            timedDrivePowerMenu.setChildMenu(timedDriveTimeMenu);
        }   //createMenus

        /**
         * This method displays the Auto Choice menus for selection and stores the choices.
         */
        private void fetchChoices(FtcDashboard dashboard)
        {
            if (allianceMenu == null)
            {
                createMenus();
            }
            //
            // Traverse menus.
            //
            FtcMenu.walkMenuTree(allianceMenu);
            //
            // Fetch choices.
            //
            Dashboard.DashboardParams.alliance = allianceMenu.getCurrentChoiceObject();
            startPos = startPosMenu.getCurrentChoiceObject();
            startDelay = startDelayMenu.getCurrentValue();
            strategy = strategyMenu.getCurrentChoiceObject();
            xDriveDistance = xTargetMenu.getCurrentValue();
            yDriveDistance = yTargetMenu.getCurrentValue();
            turnAngle = turnTargetMenu.getCurrentValue();
            drivePower = drivePowerMenu.getCurrentValue();
            turnPower = turnPowerMenu.getCurrentValue();
            timedDrivePower = timedDrivePowerMenu.getCurrentValue();
            timedDriveTime = timedDriveTimeMenu.getCurrentValue();
            switch (ppDrivePathMenu.getCurrentChoiceObject())
            {
                case Path1:
                    purePursuitPathFile = RobotParams.Robot.purePursuitPathFile1;
                    break;

                case Path2:
                    purePursuitPathFile = RobotParams.Robot.purePursuitPathFile2;
                    break;

                default:
                    purePursuitPathFile = null;
                    break;
            }
            // Game specific choices.
            pasteurAutoType = pasteurAutoMenu.getCurrentChoiceObject();
            pasteurLeftAutoType = pasteurLeftAutoMenu.getCurrentChoiceObject();
            gardenPickupType = gardenPickupMenu.getCurrentChoiceObject();
            lookBack = lookBackMenu.getCurrentChoiceObject();
            useTipVision = useTipVisionMenu.getCurrentChoiceObject();
            partnerCanScore = partnerCanScoreMenu.getCurrentChoiceObject();
            driveLane = driveLaneMenu.getCurrentChoiceObject();
            scorePos = scorePosMenu.getCurrentChoiceObject();
            parkPos = parkPosMenu.getCurrentChoiceObject();
            //
            // Show choices.
            //
            if (dashboard != null)
            {
                dashboard.displayPrintf(1, "Auto Choices[%s]: %s", Dashboard.DashboardParams.alliance, autoChoices);
            }
        }   //fetchChoices

        /**
         * This method returns the string representation of the auto choices.
         *
         * @return auto choices string.
         */
        @NonNull
        @Override
        public String toString()
        {
            return "alliance=\"" + Dashboard.DashboardParams.alliance + "\" " +
                   "startPos=\"" + startPos + "\" " +
                   "strategy=\"" + strategy + "\" " +
                   "startDelay=" + startDelay + " sec " +
                   "xDistance=" + xDriveDistance + " ft " +
                   "yDistance=" + yDriveDistance + " ft " +
                   "turnDegrees=" + turnAngle + " deg " +
                   "drivePower=" + drivePower + " " +
                   "turnPower=" + turnPower + " " +
                   "timedDrivePower=" + timedDrivePower + " " +
                   "timedDriveTime=" + timedDriveTime + " sec " +
                   "ppPathFile=\"" + purePursuitPathFile + "\" " +
                   // Game specific choices.
                   "pasteurAutoType=\"" + pasteurAutoType + "\" " +
                   "pasteurLeftAutoType=\"" + pasteurLeftAutoType + "\" " +
                   "gardenPickupType=\"" + gardenPickupType + "\" " +
                   "lookBack=" + lookBack + " " +
                   "useTipVision=" + useTipVision + " " +
                   "partnerCanScore=" + partnerCanScore + " " +
                   "driveLane=\"" + driveLane + "\" " +
                   "scorePosition=\"" + scorePos + "\" " +
                   "parkPosition=\"" + parkPos + "\" ";
        }   //toString
    }   //class AutoChoices

    //
    // Global objects.
    //
    public static final AutoChoices autoChoices = new AutoChoices();
    private Robot robot;
    private TrcRobot.RobotCommand autoCommand;
    private boolean autoInitPending = false;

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
        //
        // Open trace log first so Init is logged too. The match info isn't known until after its menu, so open it with
        // a generic name and rename it with the match info when it is closed in stopMode.
        //
        if (RobotParams.Preferences.useTraceLog)
        {
            TrcDbgTrace.openTraceLog(RobotParams.Robot.logFolderPath, "Auto");
            TrcDbgTrace.setTraceLogEnabled(true);
        }
        //
        // Create and initialize robot object.
        //
        robot = new Robot(TrcRobot.getRunMode());
        Robot.matchInfo = FtcMatchInfo.getMatchInfo();
        autoChoices.fetchChoices(robot.dashboard);
        //
        // Create autonomous command according to chosen strategy.
        //
        switch (autoChoices.strategy)
        {
            case BioBuzzAuto:
                if (robot.robotBase != null)
                {
                    autoCommand = autoChoices.startPos == AutoStartPos.Left?
                        new CmdBioBuzzLeftAuto(robot, autoChoices): new CmdBioBuzzRightAuto(robot, autoChoices);
                    autoInitPending = true;
                }
                break;

            case PasteurAuto:
                if (robot.robotBase != null)
                {
                    if (autoChoices.startPos == AutoStartPos.Left)
                    {
                        autoCommand = new CmdPasteurLeftAuto(robot, autoChoices);
                    }
                    else
                    {
                        switch (autoChoices.pasteurAutoType)
                        {
                            case RightSolo:
                                autoCommand = new CmdPasteurRightSoloAuto(robot, autoChoices);
                                break;

                            case RightWithAlliance:
                                autoCommand = new CmdPasteurRightWithAllianceAuto(robot, autoChoices);
                                break;

                            case Main:
                            default:
                                autoCommand = new CmdPasteurRightAuto(robot, autoChoices);
                                break;
                        }
                    }
                    autoInitPending = true;
                }
                break;

            case TuringAuto:
                if (robot.robotBase != null)
                {
                    autoCommand = autoChoices.startPos == AutoStartPos.Left?
                        new CmdTuringLeftAuto(robot, autoChoices): new CmdTuringRightAuto(robot, autoChoices);
                    autoInitPending = true;
                }
                break;

            case PurePursuitDrive:
                if (robot.robotBase != null && robot.robotBase.purePursuitDrive != null)
                {
                    autoCommand = new CmdPurePursuitDrive(
                        robot.robotBase.driveBase, robot.robotInfo.baseParams.xDrivePidCoeffs,
                        robot.robotInfo.baseParams.yDrivePidCoeffs, robot.robotInfo.baseParams.turnPidCoeffs,
                        robot.robotInfo.baseParams.velPidCoeffs);
                }
                break;

            case PidDrive:
                if (robot.robotBase != null && robot.robotBase.pidDrive != null)
                {
                    autoCommand = new CmdPidDrive(robot.robotBase.driveBase, robot.robotBase.pidDrive);
                }
                break;

            case TimedDrive:
                if (robot.robotBase != null)
                {
                    // TimedDrive only goes in the Y direction. Set up the robot to aim where you want to go.
                    autoCommand = new CmdTimedDrive(
                        robot.robotBase.driveBase, autoChoices.startDelay, autoChoices.timedDriveTime, 0.0,
                        autoChoices.timedDrivePower, 0.0);
                }
                break;

            case DoNothing:
            default:
                autoCommand = null;
                break;
        }

        if (robot.vision != null)
        {
            if (robot.vision.limelightVision != null)
            {
                if (!RobotParams.Preferences.useWebcamAprilTagVision)
                {
                    robot.globalTracer.traceInfo(moduleName, "Enabling LimelightVision for AprilTag.");
                    robot.vision.setLimelightVisionEnabled(Vision.LimelightPipelineType.AprilTag);
                }
                else
                {
                    robot.globalTracer.traceInfo(moduleName, "Enabling LimelightVision for ColorBlob.");
                    robot.vision.setLimelightVisionEnabled(Vision.LimelightPipelineType.ColorBlob);
                }
            }

            if (robot.vision.aprilTagWebcamVision != null)
            {
                robot.globalTracer.traceInfo(moduleName, "Enabling WebcamVision for AprilTag.");
                robot.vision.setAprilTagWebcamVisionEnabled(true);
            }
//            else if (robot.vision.colorBlobWebcamVision != null)
//            {
//                robot.globalTracer.traceInfo(moduleName, "Enabling WebcamVision for ColorBlob.");
//                robot.vision.setColorBlobWebcamVisionEnabled(null, true);
//            }
        }
    }   //robotInit

    /**
     * This method is called once by doPendingAutoInit, after we fetched auto choices but before the match starts.
     * This contains code to set things up for autonomous. This saves time because we are doing all these before the
     * match starts.
     */
    private void autoInit()
    {
        // Start pre-match vision localization (position and heading, Continuous until Start). initPeriodic localizes
        // on stable AprilTag cluster poses with the turret settled. Until then, the robot uses the start position set
        // from the auto choices below.
        robot.subsystemsInit(TrcRobot.RunMode.AUTO_MODE, true, false);
        // Set up robot start position according to auto choices (after odometry is enabled, which resets the pose).
        robot.setRobotStartPosition(autoChoices);
    }   //autoInit

    /**
     * This method calls autoInit once if robotInit selected an auto that needs it. It is called from initPeriodic,
     * and from startMode in case Start was pressed before initPeriodic ever ran.
     */
    private void doPendingAutoInit()
    {
        if (autoInitPending)
        {
            autoInitPending = false;
            autoInit();
        }
    }   //doPendingAutoInit

    //
    // Overrides TrcRobot.RobotMode methods.
    //

    /**
     * This method is called periodically after robotInit() is called but before competition starts. For example,
     * we can put vision code here to detect target before autonomous starts, or code to move the subsystems to a
     * particular configuration to be within the 18-inch starting restriction.
     */
    @Override
    public void initPeriodic()
    {
        // Do it here instead of robotInit, so it runs after robotInit has finished and periodic threads are running.
        doPendingAutoInit();
        // Localize before the match starts. Periodic tasks (including VisionLocalizer's) only run after Start.
        if (robot.visionLocalizer != null)
        {
            robot.visionLocalizer.initPeriodicLocalize();
        }
    }   //initPeriodic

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
        robot.globalTracer.traceInfo(
            moduleName, "***** Starting autonomous: " + TrcTimer.getCurrentTimeString() + " *****");
        if (Robot.matchInfo != null)
        {
            robot.globalTracer.logInfo(moduleName, "MatchInfo", Robot.matchInfo.toString());
        }
        robot.globalTracer.logInfo(moduleName, "AutoChoices", autoChoices.toString());
        robot.dashboard.clearDisplay();
        // In case Start was pressed during the auto choice menus and initPeriodic never ran.
        doPendingAutoInit();
        //
        // Tell robot object opmode is about to start so it can do the necessary start initialization for the mode.
        //
        robot.startMode(nextMode);

        if (robot.battery != null)
        {
            robot.battery.setEnabled(true);
        }

        if (autoCommand != null)
        {
            if (autoChoices.strategy == AutoStrategy.PurePursuitDrive)
            {
                ((CmdPurePursuitDrive) autoCommand).startPath(
                    0.0, false,
                    robot.robotInfo.baseParams.profiledMaxDriveVelocity,
                    robot.robotInfo.baseParams.profiledMaxDriveAcceleration,
                    robot.robotInfo.baseParams.profiledMaxDriveDeceleration,
                    autoChoices.drivePower, autoChoices.turnPower,
                    autoChoices.purePursuitPathFile, false);
            }
            else if (autoChoices.strategy == AutoStrategy.PidDrive)
            {
                ((CmdPidDrive) autoCommand).startPath(
                    autoChoices.startDelay, autoChoices.drivePower, autoChoices.turnPower, null,
                    new TrcPose2D(
                        autoChoices.xDriveDistance*12.0,
                        autoChoices.yDriveDistance*12.0,
                        autoChoices.turnAngle));
            }

            autoCommand.start();
        }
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
        // OpMode is about to stop, cancel autonomous command in progress if any.
        //
        if (autoCommand != null)
        {
            autoCommand.cancel();
        }
        //
        // Tell robot object opmode is about to stop so it can do the necessary cleanup for the mode.
        //
        robot.stopMode(prevMode);

        if (robot.battery != null)
        {
            robot.battery.setEnabled(false);
        }

        robot.globalTracer.traceInfo(
            moduleName, "***** Stopping autonomous: " + TrcTimer.getCurrentTimeString() + " *****");
        printPerformanceMetrics();

        if (TrcDbgTrace.isTraceLogOpened())
        {
            // Rename the log from <timestamp>!Auto to <timestamp>!<matchType><matchNumber>_Auto, keeping the
            // timestamp of when it was opened at Init.
            String newLogName = null;
            if (Robot.matchInfo != null)
            {
                String logName = new File(TrcDbgTrace.getTraceLogName()).getName();
                newLogName = logName.substring(0, logName.indexOf('!') + 1) + String.format(
                    Locale.US, "%s%02d_Auto", Robot.matchInfo.matchType, Robot.matchInfo.matchNumber);
            }
            TrcDbgTrace.closeTraceLog(newLogName);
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
        if (autoCommand != null)
        {
            //
            // Run the autonomous command.
            //
            autoCommand.cmdPeriodic(elapsedTime);
        }
    }   //periodic
}   //class FtcAuto
