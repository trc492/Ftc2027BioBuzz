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

import android.annotation.SuppressLint;

import androidx.annotation.NonNull;

import com.acmerobotics.dashboard.config.Config;

import java.util.Arrays;

import teamcode.subsystems.DriveBase;
import teamcode.subsystems.DriveBase.RobotType;
import trclib.pathdrive.TrcPose2D;
import trclib.pathdrive.TrcPose3D;

/**
 * This class contains robot constants and parameters.
 */
public class RobotParams
{
    /**
     * This class contains robot preferences. It enables/disables various robot features. This is especially useful
     * during robot development where some subsystems may not be available or ready yet. By disabling unavailable
     * subsystems, one can test the rest of the robot without the fear of code crashing when some subsystems are not
     * found.
     */
    @Config
    public static class Preferences
    {
        // Global config
        public static RobotType robotType                       = RobotType.BioBuzzRobot;
        public static boolean inCompetition                     = false;
        public static boolean useTraceLog                       = true;
        public static boolean useLoopPerformanceMonitor         = true;
        public static boolean useBatteryMonitor                 = false;
        // Driver feedback
        // Status Update: Dashboard Update may affect robot loop time, don't do it when in competition.
        public static boolean updateDashboard                   = !inCompetition;   // Start up default value.
        public static boolean useLED                            = true;
        public static boolean useRumble                         = false;
        // Vision
        public static boolean useVision                         = true;
        public static boolean debugVision                       = true;
        public static boolean showVisionStatus                  = !inCompetition && debugVision;
        public static boolean visionLocalizationEnabled         = true;
        public static boolean useLimelightVision                = false;
        public static boolean useCameraStreamProcessor          = !inCompetition && debugVision;
        public static boolean useWebCam                         = true;
        public static boolean useWebcamAprilTagVision           = true;
        public static boolean lockWebcamFocus                   = false;
        public static boolean useManualExposure                 = true;
        public static boolean useWebcamColorBlobVision          = false;
        public static boolean useSolvePnp                       = false;
        public static boolean showVisionView                    = !inCompetition && debugVision;    // For both HDMI
        // and Dashboard
        public static boolean showVisionStat                    = !inCompetition && debugVision;    // For HDMI
        public static boolean streamWebcamToDashboard           = !inCompetition && debugVision;
        // Subsystem Switches
        public static boolean useSubsystems                     = true;
        // Drive Base Subsystem
        public static boolean useDriveBase                      = true;
        public static boolean debugDriveBase                    = true;
        public static boolean showDriveBaseStatus               = !inCompetition && debugDriveBase;
        public static boolean showPidDrive                      = false;
        public static boolean showDriveBaseGraph                = false;
        public static boolean tuneDriveBase                     = false;
        // Check the Pinpoint heading against the Control Hub IMU, log drift, and optionally correct it.
        public static boolean usePinpointHeadingCheck           = true;
        public static boolean correctPinpointHeading            = false;
        // Arm a OneShot vision relocalization when the Pinpoint heading drifts or the Pinpoint resets.
        public static boolean relocalizeOnPinpointFault         = true;
        // Other Subsystems
        public static boolean useShooter                        = true;
        public static boolean useBangBangMode                   = true;
        public static boolean useShootRecovery                  = false;
        public static boolean useStaggerFeed                    = true;
        public static boolean defaultTrackFlywheelOn            = true;
        public static boolean debugTurret                       = false;
        public static boolean debugFlywheel                     = false;
        public static boolean useIntake                         = true;
        // Auto Tasks
        public static boolean useAutoShoot                      = true;
        public static boolean useAutoPickup                     = false;
        public static boolean useLeftIntakeJitter               = false;    // Auto: intake jitter (Left).
        public static boolean useRightIntakeJitter              = false;    // Auto: intake jitter (Right).
    }   //class Preferences

    /**
     * This class contains Robot parameters.
     */
    public static class Robot
    {
        @SuppressLint("SdCardPath")
        public static final String teamFolderPath               = "/sdcard/FIRST/ftc3543";
        public static final String logFolderPath                = teamFolderPath + "/tracelogs";
        public static final String purePursuitPathFile1         = teamFolderPath + "/PurePursuitPath1.csv";
        public static final String purePursuitPathFile2         = teamFolderPath + "/PurePursuitPath2.csv";
        public static final String steerZeroCalFile             = teamFolderPath + "/SteerZeroCalibration.txt";
        private static final double[] robotDimensions           = getRobotDimensions();
        public static final double robotLength                  = robotDimensions[0];
        public static final double robotWidth                   = robotDimensions[1];

        /**
         * This method is called to fetch the selected robot length and width.
         *
         * @return selected robot length and width.
         */
        private static double[] getRobotDimensions()
        {
            double[] dimensions = null;

            switch (RobotParams.Preferences.robotType)
            {
                case BioBuzzRobot:
                    dimensions = new double[]
                        {DriveBase.BioBuzzRobotInfo.ROBOT_LENGTH, DriveBase.BioBuzzRobotInfo.ROBOT_WIDTH};
                    break;

                case DecodeRobot:
                    dimensions = new double[]
                        {DriveBase.DecodeRobotInfo.ROBOT_LENGTH, DriveBase.DecodeRobotInfo.ROBOT_WIDTH};
                    break;

                case VisionOnly:
                    dimensions = new double[] {0.0, 0.0};
                    break;
            }

            return dimensions;
        }   //getRobotDimensions
    }   //class Robot

    /**
     * This class contains season specific game element information.
     */
    public static class Game
    {
        //
        // Game elapsed times.
        //
        public static final double AUTO_PERIOD                  = 30.0;     // 30 seconds auto period
        public static final double TELEOP_PERIOD                = 120.0;    // 2 minutes teleop period
        public static final double MIN_TIME_TO_PARK             = 0.0;      // min time left to cycle instead of park
        public static final double TIP_WAIT_TIMEOUT             = 0.0;      // max time to wait for tipping
        public static final int AUTO_BALLS_TO_SHOOT             = 4;        // balls to shoot per auto scoring
        public static final double AUTO_SHOOT_TIMEOUT           = 5.0;      // max time to wait for shooter/tipping
        //
        // AprilTag locations.
        //
        public static class HiveCluster
        {
            public String name;
            public TrcPose3D trcPose3d;
            public int[] aprilTagIds;

            HiveCluster(String name, TrcPose3D pose, int[] aprilTagIds)
            {
                this.name = name;
                this.trcPose3d = pose;
                this.aprilTagIds = aprilTagIds;
            }   //HiveCluster

            @NonNull
            public String toString()
            {
                return "name=" + name + ", pose=" + trcPose3d + ", aprilTagIds=" + Arrays.toString(aprilTagIds);
            }   //toString
        }   //class HiveCluster

        public static final String RED_ALLIANCE_CLUSTER_PREFIX  = "RED";
        public static final String BLUE_ALLIANCE_CLUSTER_PREFIX = "BLUE";
        public static final String AUDIENCE_CLUSTER_SUFFIX      = " AUDIENCE";
        public static final String SCORING_CLUSTER_SUFFIX       = " SCORING";
        public static final String RED_AUDIENCE_CLUSTER         =
            RED_ALLIANCE_CLUSTER_PREFIX + AUDIENCE_CLUSTER_SUFFIX;
        public static final String RED_SCORING_CLUSTER          =
            RED_ALLIANCE_CLUSTER_PREFIX + SCORING_CLUSTER_SUFFIX;
        public static final String BLUE_AUDIENCE_CLUSTER        =
            BLUE_ALLIANCE_CLUSTER_PREFIX + AUDIENCE_CLUSTER_SUFFIX;
        public static final String BLUE_SCORING_CLUSTER         =
            BLUE_ALLIANCE_CLUSTER_PREFIX + SCORING_CLUSTER_SUFFIX;
        private static final double APRILTAG_CLUSTER_X          = 16.050;
        private static final double APRILTAG_CLUSTER_Y          = 12.75;
        public static final double APRILTAG_CLUSTER_Z           = 59.064;
        public static final double APRILTAG_PITCH_UP            = 60.0;
        public static final double APRILTAG_YAW_AUDIENCE        = -90.0;
        public static final double APRILTAG_YAW_SCORING         = 90.0;
        public static final double HIVE_HEIGHT_LOW_THRESHOLD    = 36.0;
        public static final double HIVE_HEIGHT_UP_THRESHOLD     = 54.0;

        public static final HiveCluster redScoringCluster       =
            new HiveCluster(
                RED_SCORING_CLUSTER,
                new TrcPose3D(
                    -APRILTAG_CLUSTER_X, -APRILTAG_CLUSTER_Y, APRILTAG_CLUSTER_Z,
                    APRILTAG_PITCH_UP, 0.0, APRILTAG_YAW_SCORING),
                new int[] {30, 31, 32, 33});
        public static final HiveCluster redAudienceCluster      =
            new HiveCluster(
                RED_AUDIENCE_CLUSTER,
                new TrcPose3D(
                    APRILTAG_CLUSTER_X, -APRILTAG_CLUSTER_Y, APRILTAG_CLUSTER_Z,
                    APRILTAG_PITCH_UP, 0.0, APRILTAG_YAW_AUDIENCE),
                new int[] {34, 35, 36, 37});
        public static final HiveCluster blueAudienceCluster     =
            new HiveCluster(
                BLUE_AUDIENCE_CLUSTER,
                new TrcPose3D(
                    APRILTAG_CLUSTER_X, APRILTAG_CLUSTER_Y, APRILTAG_CLUSTER_Z,
                    APRILTAG_PITCH_UP, 0.0, APRILTAG_YAW_AUDIENCE),
                new int[] {38, 39, 40, 41});
        public static final HiveCluster blueScoringCluster      =
            new HiveCluster(
                BLUE_SCORING_CLUSTER,
                new TrcPose3D(
                    -APRILTAG_CLUSTER_X, APRILTAG_CLUSTER_Y, APRILTAG_CLUSTER_Z,
                    APRILTAG_PITCH_UP, 0.0, APRILTAG_YAW_SCORING),
                new int[] {42, 43, 44, 45});

        /**
         * This method returns the cluster 3D field pose matching the given cluster name.
         *
         * @param clusterName specifies the cluster name to match.
         * @return 3D cluster field pose.
         */
        public static TrcPose3D getClusterPose(String clusterName)
        {
            HiveCluster hiveCluster = null;

            if (clusterName.equals(redScoringCluster.name))
            {
                hiveCluster = redScoringCluster;
            }
            else if (clusterName.equals(redAudienceCluster.name))
            {
                hiveCluster = redAudienceCluster;
            }
            else if (clusterName.equals(blueAudienceCluster.name))
            {
                hiveCluster = blueAudienceCluster;
            }
            else if (clusterName.equals(blueScoringCluster.name))
            {
                hiveCluster = blueScoringCluster;
            }

            return hiveCluster != null? hiveCluster.trcPose3d: null;
        }   //getClusterPose

        /**
         * This method checks if the given AprilTag ID is part of the given Hive cluster.
         *
         * @param hiveCluster specifies the hive cluster.
         * @param aprilTagId specifies the AprilTags to match.
         * @return hive cluster name if it has a match, null if no match.
         */
        private static String matchHiveCluster(HiveCluster hiveCluster, int aprilTagId)
        {
            String clusterName = null;

            for (int i = 0; i < hiveCluster.aprilTagIds.length; i++)
            {
                if (aprilTagId == hiveCluster.aprilTagIds[i])
                {
                    clusterName = hiveCluster.name;
                    break;
                }
            }

            return clusterName;
        }   //matchHiveCluster

        /**
         * This method matches the give AprilTag ID to the AprilTag clusters and return the corresponding cluster name.
         *
         * @param aprilTagId specifies the AprilTag ID to match.
         * @return name of the matching AprilTag cluster.
         */
        public static String getClusterName(int aprilTagId)
        {
            String clusterName = matchHiveCluster(redScoringCluster, aprilTagId);

            if (clusterName == null)
            {
                clusterName = matchHiveCluster(redAudienceCluster, aprilTagId);
            }

            if (clusterName == null)
            {
                clusterName = matchHiveCluster(blueAudienceCluster, aprilTagId);
            }

            if (clusterName == null)
            {
                clusterName = matchHiveCluster(blueScoringCluster, aprilTagId);
            }

            return clusterName;
        }   //getClusterName
        //
        // Field grid zones.
        //
        public static final double[] fieldXThresholdPoints      = new double[]
        {
            -2*Field.fullTileInches, -1*Field.fullTileInches, 1*Field.fullTileInches, 2*Field.fullTileInches
        };
        public static final double[] fieldYThresholdPoints      = new double[]
        {
            -2*Field.fullTileInches, -1*Field.fullTileInches, 1*Field.fullTileInches, 2*Field.fullTileInches
        };
        //          RED ALLIANCE
        //  +===+===+===+===+===+===+
        //  |R  |   |   |   |   |R  |
        //  +---+---+---+---+---+---+
        //  |RB |R  |   |   |R  |RB |
        //  +---+---+---+---+---+---+
        //  |RB |RB | r | r |RB |RB |
        //  +---+---+---+---+---+---+
        //  |RB |RB | b | b |RB |RB |
        //  +---+---+---+---+---+---+
        //  |RB | B |   |   | B |RB |
        //  +---+---+---+---+---+---+
        //  | B |   |   |   |   | B |
        //  +===+===+===+===+===+===+
        //          BLUE ALLIANCE
        public static final boolean[][] redZoneMap              = new boolean[][]
        {
            // Red Alliance
            {true,  false,  false,  false,  true},
            {true,  true,   false,  true,   true},
            {true,  true,   false,  true,   true},
            {true,  false,  false,  false,  true},
            {false, false,  false,  false,  false}
            // Blue Alliance
        };
        public static final boolean[][] blueZoneMap             = new boolean[][]
        {
            // Red Alliance
            {false, false,  false,  false,  false},
            {true,  false,  false,  false,  true},
            {true,  true,   false,  true,   true},
            {true,  true,   false,  true,   true},
            {true,  false,  false,  false,  true}
            // Blue Alliance
        };
        //
        // Robot starting locations.
        //
        public static final double STARTPOS_BLUE_LEFT_X         = Field.halfFieldInches - Robot.robotLength/2.0;//61.62
        public static final double STARTPOS_BLUE_RIGHT_X        = -Field.halfFieldInches + Robot.robotWidth/2.0;//-61.87
        public static final double STARTPOS_BLUE_Y              = 0.5*Field.fullTileInches;     //11.77
        public static final TrcPose2D STARTPOSE_BLUE_LEFT       =
            new TrcPose2D(STARTPOS_BLUE_LEFT_X, STARTPOS_BLUE_Y, -90.0);    //(61.62, 11.77, -90.0)
        public static final TrcPose2D STARTPOSE_BLUE_RIGHT      =
            new TrcPose2D(STARTPOS_BLUE_RIGHT_X, STARTPOS_BLUE_Y, 0.0);     //(-61.87, 11.77, 0.0)
        //
        // Corner relocalization poses: robot pushed square into an alliance-wall corner, back against the
        // alliance wall, facing the field (heading 180). Left/right are from the Blue driver's perspective.
        //
        public static final double CORNER_RELOCALIZE_HEADING    = 180.0;
        public static final TrcPose2D CORNER_POSE_BLUE_LEFT     =                         // (61.87, 61.62, 180.0)
            new TrcPose2D(Field.halfFieldInches - Robot.robotWidth/2.0,
                          Field.halfFieldInches - Robot.robotLength/2.0, CORNER_RELOCALIZE_HEADING);
        public static final TrcPose2D CORNER_POSE_BLUE_RIGHT    =                         // (-61.87, 61.62, 180.0)
            new TrcPose2D(-Field.halfFieldInches + Robot.robotWidth/2.0,
                          Field.halfFieldInches - Robot.robotLength/2.0, CORNER_RELOCALIZE_HEADING);
        //
        // Game element locations.
        //
        public static final TrcPose2D BLUE_LEFT_FLOWER_APPROACH =
            new TrcPose2D(46.5, Field.fullTileInches, 90.0);                // (46.5, 23.54, 90.0)
        public static final TrcPose2D BLUE_LEFT_FLOWER_PICKUP   =   // (58.85, 23.54, 90.0)
            new TrcPose2D(Field.halfFieldInches - 0.5*Field.fullTileInches, Field.fullTileInches, 90.0);
        public static final TrcPose2D BLUE_MIDDLE_FLOWER_APPROACH=
            new TrcPose2D(30.0, 42.0, 90.0);                                  // (30.0, 42.0, 90.0)
        public static final TrcPose2D BLUE_MIDDLE_FLOWER_PICKUP =   // (-23.54, 58.85, 0.0)
            new TrcPose2D(-Field.fullTileInches, Field.halfFieldInches - 0.5*Field.fullTileInches, 0.0);

        public static final TrcPose2D BLUE_GARDEN_PICKUP        =
            new TrcPose2D(-Field.halfFieldInches + 0.5*Robot.robotLength,
                          Field.halfFieldInches - 0.5*Robot.robotLength, 0.0); // (-61.62, 61.62, 0.0)
        // Garden balls laid out horizontally along the wall: robot turned to face -X (the far wall) straight on.
        // Same corner position as BLUE_GARDEN_PICKUP, only the heading is different. NEEDS TUNING ON THE FIELD.
        public static final TrcPose2D BLUE_GARDEN_HORIZONTAL_PICKUP =
            new TrcPose2D(BLUE_GARDEN_PICKUP.x, BLUE_GARDEN_PICKUP.y, -90.0);   // (-61.62, 61.62, -90.0)
        // Setup waypoint for the horizontal garden pickup: 20 inches out from the wall so the robot can turn and line
        // up with the balls before driving in. NEEDS TUNING ON THE FIELD.
        public static final TrcPose2D BLUE_GARDEN_HORIZONTAL_SETUP =
            new TrcPose2D(BLUE_GARDEN_PICKUP.x + 20.0, BLUE_GARDEN_PICKUP.y, -90.0);    // (-41.62, 61.62, -90.0)
        // Vertical garden pickup: waypoint about halfway along the wall where the robot slows down for the pickup.
        // NEEDS TUNING ON THE FIELD.
        public static final TrcPose2D BLUE_GARDEN_VERTICAL_SLOWDOWN =
            new TrcPose2D(BLUE_GARDEN_PICKUP.x, 36.0, 0.0);                     // (-61.62, 36.0, 0.0)
        public static final TrcPose2D BLUE_LOOK_BACK            =
            new TrcPose2D(
                -Field.halfFieldInches + 0.5*Robot.robotWidth + 24,
                Field.halfFieldInches - 0.5*Robot.robotLength - 48, 0.0);       // (-37.62, 13.62, 0.0)

        public static final TrcPose2D BLUE_LEFT_CLOSE_SCORE_POS =
            new TrcPose2D(34.5, 0.5*Field.fullTileInches, 90.0);                // (34.5, 11.77, 90.0)
        public static final TrcPose2D BLUE_LEFT_MIDDLE_SCORE_POS=
            new TrcPose2D(46.5, 0.5*Field.fullTileInches, 90.0);                // (46.5, 11.77, 90.0)
        public static final TrcPose2D BLUE_LEFT_FAR_SCORE_POS   =
            new TrcPose2D(58.5, 0.5*Field.fullTileInches, 90.0);                // (58.5, 11.77, 90.0)

        public static final TrcPose2D BLUE_RIGHT_CLOSE_SCORE_POS=
            new TrcPose2D(-34.5, 0.5*Field.fullTileInches, 0.0);                // (-34.5, 11.77, 0.0)
        public static final TrcPose2D BLUE_RIGHT_MIDDLE_SCORE_POS=
            new TrcPose2D(-46.5, 0.5*Field.fullTileInches, 0.0);                // (-46.5, 11.77, 0.0)
        public static final TrcPose2D BLUE_RIGHT_FAR_SCORE_POS  =
            new TrcPose2D(-58.5, 0.5*Field.fullTileInches, 0.0);                // (-58.5, 11.77, 0.0)

        public static final TrcPose2D BLUE_LEFT_PARK_POS        =
            new TrcPose2D(Field.halfFieldInches - 24.0, Field.halfFieldInches - 17.0, 90.0);    // (46.62, 53.62, 90.0)
        public static final TrcPose2D BLUE_RIGHT_PARK_POS       =
            new TrcPose2D(Field.halfFieldInches - 41.5, Field.halfFieldInches - 17.0, 90.0); // (29.12, 53.62, 90.0)

        public static final TrcPose2D[] BLUE_SIDE_DRIVE_TO_LEFT_SIDE_PATH =
        {
            new TrcPose2D(-35.0, 42.0, 90.0),                                 // (-35.0, 42.0, 90.0)
            new TrcPose2D(-5.0, 42.0, 90.0),                                  // (-5.0, 42.0, 90.0)
            new TrcPose2D(30.0, 42.0, 90.0)                                   // (30.0, 42.0, 90.0)
        };
        public static final TrcPose2D[] BLUE_HIVE_DRIVE_TO_LEFT_SIDE_PATH =
        {
            new TrcPose2D(-42.0, 2.0, 90.0),                                 // (-42.0, 2.0, 90.0)
            new TrcPose2D(0.0, 2.0, 90.0),                                   // (0.0, 2.0, 90.0)
            new TrcPose2D(37.0, 2.0, 90.0)                                   // (37.0, 2.0, 90.0)
        };

    }   //class Game

    /**
     * This class contains field dimension constants. Generally, these should not be changed.
     */
    public static class Field
    {
        public static final double fullFieldInches              = 141.24;
        public static final double halfFieldInches              = fullFieldInches/2.0;
        public static final double fullTileInches               = fullFieldInches/6.0;
        public static final boolean mirroredField               = false;
    }   //class Field

    /**
     * This class contains Gobilda motor parameters.
     */
    public static class MotorSpec
    {
        //https://www.gobilda.com/5203-series-yellow-jacket-planetary-gear-motor-71-2-1-ratio-24mm-length-8mm-rex-shaft-84-rpm-3-3-5v-encoder/
        public static final double GOBILDA_84_ENC_PPR           =
            (((1.0+46.0/17.0)*(1.0+46.0/17.0)*(1.0+46.0/11.0))*28.0);
        public static final double GOBILDA_84_MAX_RPM           = 84.0;
        public static final double GOBILDA_84_MAX_VEL_PPS       = GOBILDA_84_ENC_PPR*GOBILDA_84_MAX_RPM/60.0;
        //https://www.gobilda.com/5203-series-yellow-jacket-planetary-gear-motor-26-9-1-ratio-24mm-length-8mm-rex-shaft-223-rpm-3-3-5v-encoder/
        public static final double GOBILDA_223_ENC_PPR          = (((1.0+46.0/11.0)*(1.0+46.0/11.0))*28.0);
        public static final double GOBILDA_223_MAX_RPM          = 223.0;
        public static final double GOBILA_223_MAX_VEL_PPS       = GOBILDA_223_ENC_PPR*GOBILDA_223_MAX_RPM/60.0;
        //https://www.gobilda.com/5203-series-yellow-jacket-planetary-gear-motor-19-2-1-ratio-24mm-length-8mm-rex-shaft-312-rpm-3-3-5v-encoder/
        public static final double GOBILDA_312_ENC_PPR          = (((1.0+46.0/17.0)*(1.0+46.0/11.0))*28.0);
        public static final double GOBILDA_312_MAX_RPM          = 312.0;
        public static final double GOBILA_312_MAX_VEL_PPS       = GOBILDA_312_ENC_PPR*GOBILDA_312_MAX_RPM/60.0;
        //https://www.gobilda.com/5203-series-yellow-jacket-planetary-gear-motor-13-7-1-ratio-24mm-length-8mm-rex-shaft-435-rpm-3-3-5v-encoder/
        public static final double GOBILDA_435_ENC_PPR          = (((1.0+46.0/17.0)*(1.0+46.0/17.0))*28.0);
        public static final double GOBILDA_435_MAX_RPM          = 435.0;
        public static final double GOBILDA_435_MAX_VEL_PPS      = GOBILDA_435_ENC_PPR*GOBILDA_435_MAX_RPM/60.0;
        //https://www.gobilda.com/5203-series-yellow-jacket-planetary-gear-motor-5-2-1-ratio-24mm-length-8mm-rex-shaft-1150-rpm-3-3-5v-encoder/
        public static final double GOBILDA_1150_ENC_PPR         = ((1.0+(46.0/11.0))*28.0);
        public static final double GOBILDA_1150_MAX_RPM         = 1150.0;
        //https://www.gobilda.com/5000-series-12vdc-motor/
        public static final double GOBILDA_5000_ENC_PPR         = 28.0;
        public static final double GOBILDA_5000_MAX_RPM         = 5800.0;
        public static final double GOBILDA_1150_MAX_VEL_PPS     = GOBILDA_1150_ENC_PPR*GOBILDA_1150_MAX_RPM/60.0;
        //https://www.revrobotics.com/rev-41-1300/
        public static final double REV_COREHEX_ENC_PPR          = 288.0;
        public static final double REV_COREHEX_MAX_RPM          = 125.0;
        public static final double REV_COREHEX_MAX_VEL_PPS      = REV_COREHEX_ENC_PPR*REV_COREHEX_MAX_RPM/60.0;
    }   //class MotorSpec

}   //class RobotParams
