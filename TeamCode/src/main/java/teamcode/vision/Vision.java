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

package teamcode.vision;

import ftclib.vision.FtcLimelightVision;
import ftclib.vision.FtcVisionManager;
import teamcode.Dashboard;
import teamcode.Robot;
import teamcode.RobotParams;
import teamcode.indicators.LEDIndicator;
import trclib.pathdrive.TrcPose3D;
import trclib.robotcore.TrcEvent;
import trclib.sensor.TrcTrigger;
import trclib.sensor.TrcTriggerDigitalSource;
import trclib.vision.TrcHomographyMapper;
import trclib.vision.TrcOpenCvColorBlobPipeline;
import trclib.vision.TrcVision;

/**
 * This class implements the season's vision. The camera management, vision jobs and detection are in
 * FtcVisionManager; this class supplies the season's data (camera info, game elements, AprilTag cluster field poses
 * and target sizes) and the season's vision features: the hive state from the alliance hive AprilTag clusters and the
 * hive tipped trigger.
 */
public class Vision extends FtcVisionManager
{
    private static final String moduleName = Vision.class.getSimpleName();

    /**
     * This enum specifies the game elements and how each game element method recognizes them: the color blob label
     * (webcam EOCV color blob), the Python script input ID (Limelight Python) and the NeuralNet class name (Limelight
     * NeuralNet).
     */
    public enum GameElementType implements FtcVisionManager.GameElement
    {
        YellowPollen(LEDIndicator.YELLOW_POLLEN, 1, LEDIndicator.YELLOW_POLLEN, POLLEN_DIAMETER),
        RedNectar(LEDIndicator.RED_NECTAR, 2, LEDIndicator.RED_NECTAR, NECTAR_DIAMETER),
        BlueNectar(LEDIndicator.BLUE_NECTAR, 3, LEDIndicator.BLUE_NECTAR, NECTAR_DIAMETER);

        private final String colorBlobLabel;
        private final double pythonInputId;
        private final String neuralNetClassName;
        private final double diameter;

        GameElementType(String colorBlobLabel, double pythonInputId, String neuralNetClassName, double diameter)
        {
            this.colorBlobLabel = colorBlobLabel;
            this.pythonInputId = pythonInputId;
            this.neuralNetClassName = neuralNetClassName;
            this.diameter = diameter;
        }   //GameElementType

        /**
         * This method returns the label of the color threshold set of the game element (webcam EOCV color blob).
         *
         * @return color blob label.
         */
        @Override
        public String getColorBlobLabel()
        {
            return colorBlobLabel;
        }   //getColorBlobLabel

        /**
         * This method returns the input ID of the game element for the Limelight Python script.
         *
         * @return Python input ID.
         */
        @Override
        public double getPythonInputId()
        {
            return pythonInputId;
        }   //getPythonInputId

        /**
         * This method returns the class name of the game element for the Limelight NeuralNet.
         *
         * @return NeuralNet class name.
         */
        @Override
        public String getNeuralNetClassName()
        {
            return neuralNetClassName;
        }   //getNeuralNetClassName

        /**
         * This method returns the game element of a detected target type: the Limelight Python ID (Double), or the
         * webcam color blob label or NeuralNet class name (String).
         *
         * @param targetType specifies the detected target type.
         * @return game element of the target type, null if unknown.
         */
        public static GameElementType fromTargetType(Object targetType)
        {
            GameElementType gameElementType = null;

            for (GameElementType type: values())
            {
                if (targetType instanceof Double && (Double) targetType == type.pythonInputId ||
                    targetType instanceof String &&
                    (targetType.equals(type.colorBlobLabel) || targetType.equals(type.neuralNetClassName)))
                {
                    gameElementType = type;
                    break;
                }
            }

            return gameElementType;
        }   //fromTargetType

        /**
         * This method returns the game element of a detected target, by the target ID (Limelight Python input ID) or
         * by the target label (webcam color blob label or Limelight NeuralNet class name).
         *
         * @param target specifies the detected target.
         * @return game element of the target, null if unknown.
         */
        public static GameElementType fromTarget(TrcVision.TargetInfo target)
        {
            boolean isPython =
                target instanceof FtcLimelightVision.TargetInfo &&
                ((FtcLimelightVision.TargetInfo) target).resultType == FtcLimelightVision.ResultType.Python;

            return fromTargetType(isPython? ((FtcLimelightVision.TargetInfo) target).objId: target.label);
        }   //fromTarget
    }   //enum GameElementType

    public enum HiveState
    {
        Unknown,
        AudienceUp,
        ScoringUp
    }   //enum HiveState

    // Each camera's properties (camera info, mounting pose) are followed by its vision jobs: AprilTag (single
    // AprilTags and AprilTag clusters) and GameElement. A camera's jobs depend on how it is mounted, so change them
    // together with its camera pose. Any combination is allowed: a camera can have both jobs and several cameras can
    // share a job (e.g. front and back AprilTag webcams). A camera without jobs is not used. Webcams detect game
    // elements by color blob; the Limelight uses limelightGameElementMethod. A Limelight with both jobs switches
    // pipelines between them, which costs a few frames. To turn a camera off without changing its jobs, use
    // Preferences.useLimelightVision/useWebCam.
    // Limelight camera properties
    public static final TrcVision.CameraInfo limelightInfo = new TrcVision.CameraInfo()
        .setCameraInfo("Limelight3a", 640, 480)
        .setCameraFOV(54.505, 42.239)
        // TODO: Need to measure
        // (x forward, y left, z up, roll, pitch (positive down), yaw (CCW)), converted from pitch 18, roll 10.
        .setCameraPose(0.0, 0.0, 16.361, 10.503440664, -17.717398423, -3.229302209);
    public static final VisionJob[] limelightJobs = {VisionJob.GameElement};
    public static final GameElementMethod limelightGameElementMethod = GameElementMethod.Python;
    // Limelight pipeline indices set up on the BioBuzz Limelight (AprilTag uses the default index 0).
    private static final int LIMELIGHT_PYTHON_PIPELINE = 1;
    private static final int LIMELIGHT_NEURALNET_PIPELINE = 2;

    // AprilTag webcam properties
    public static final TrcVision.CameraInfo aprilTagWebcamInfo = new TrcVision.CameraInfo()
        .setCameraInfo("Webcam 1", 640, 480)
        .setCameraPose(0.0, 0.0, 13.793, 0.0, -40.0, 0.0);
    public static final VisionJob[] aprilTagWebcamJobs = {VisionJob.AprilTag};
    // Fixed focus length for the webcams (camera specific units, see the lock trace for the range), used if
    // Preferences.lockWebcamFocus is true. The lens calibration assumes a fixed focus; autofocus changes the effective
    // focal length and scales AprilTag distances.
    public static final double WEBCAM_FOCUS_LENGTH = 0.0;
    // Manual exposure for the webcams, used if Preferences.useManualExposure is true. Auto exposure darkens the frame
    // when a bright light is in view, so the tags are too dark to detect. A short exposure also reduces motion blur.
    // Starting values, tune them with the ranges in the exposure trace.
    public static final long WEBCAM_EXPOSURE = 6000;    // in usec
    public static final int WEBCAM_GAIN = 250;

    // ColorBlob webcam properties
    public static final TrcVision.CameraInfo colorBlobWebcamInfo = new TrcVision.CameraInfo()
        .setCameraInfo("Webcam 2", 640, 480)
        .setCameraPose(2.0, 0.0, 9.75, 15.0, 0.0, 0.0)
        .setHomographyParams(
            new TrcHomographyMapper.Rectangle(
                0.0, 120.0,                     // Camera Top Left
                639.0, 120.0,                   // Camera Top Right
                0.0, 479.0,                     // Camera Bottom Left
                639.0, 479.0),                  // Camera Bottom Right
            // World points are (x forward, y left) from robot center.
            new TrcHomographyMapper.Rectangle(
                48.0 - RobotParams.Robot.baseParams.robotLength/2.0 - 2.0, 12.5626,     // World Top Left
                44.75 - RobotParams.Robot.baseParams.robotLength/2.0 - 2.0, -11.4375,   // World Top Right
                21.0 - RobotParams.Robot.baseParams.robotLength/2.0 - 2.0, 2.5625,      // World Bottom Left
                21.0 - RobotParams.Robot.baseParams.robotLength/2.0 - 2.0, -2.5626));   // World Bottom Right
    public static final VisionJob[] colorBlobWebcamJobs = {};

    public static final double POLLEN_DIAMETER = 2.8;   // in inches
    public static final double NECTAR_DIAMETER = 3.6;   // in inches

    // Warning: EOCV converts camera stream to RGBA whereas Desktop OpenCV converts it to BGRA. Therefore, the correct
    // color conversion must be RGBA (or RGB) to whatever color space you want to convert.
    // HSV Color Space.
    private static final TrcOpenCvColorBlobPipeline.ColorConversion colorConversion =
        TrcOpenCvColorBlobPipeline.ColorConversion.RGBToHSV;
    private static final double[] yellowThresholdsLow = {20.0, 100.0, 60.0};
    private static final double[] yellowThresholdsHigh = {50.0, 255.0, 255.0};
    // Red wraps around the ends of the HSV hue range (0 to 180 in OpenCV), so it needs two threshold ranges: one at
    // each end. Both are added under the same name: the pipeline combines (OR) them into one mask, so a red blob is
    // detected as one even if its hue spans both ends, and they are enabled/disabled together.
    private static final double[] red1ThresholdsLow = {0.0, 80.0, 60.0};
    private static final double[] red1ThresholdsHigh = {20.0, 255.0, 255.0};
    private static final double[] red2ThresholdsLow = {160.0, 50.0, 100.0};
    private static final double[] red2ThresholdsHigh = {180.0, 255.0, 255.0};
    private static final double[] blueThresholdsLow = {100.0, 100.0, 100.0};
    private static final double[] blueThresholdsHigh = {140.0, 255.0, 255.0};

    public static final TrcOpenCvColorBlobPipeline.FilterContourParams colorBlobFilterParams =
        new TrcOpenCvColorBlobPipeline.FilterContourParams()
            .setMinArea(500.0)
            .setMinPerimeter(100.0)
            .setWidthRange(10.0, 1000.0)
            .setHeightRange(10.0, 1000.0)
            .setSolidityRange(0.0, 100.0)
            .setVerticesRange(0.0, 1000.0)
            .setAspectRatioRange(0.5, 2.5);
    // Create the pipeline parameters for the color blobs here so that Dashboard can access them. The color names are
    // the game element color blob labels (GameElementType).
    public static final TrcOpenCvColorBlobPipeline.PipelineParams colorBlobPipelineParams =
        new TrcOpenCvColorBlobPipeline.PipelineParams()
            .setAnnotation(false, false)
            .setColorConversion(colorConversion)
            .addColorThresholds(LEDIndicator.YELLOW_POLLEN, true, yellowThresholdsLow, yellowThresholdsHigh)
            .addColorThresholds(LEDIndicator.RED_NECTAR, true, red1ThresholdsLow, red1ThresholdsHigh)
            .addColorThresholds(LEDIndicator.RED_NECTAR, true, red2ThresholdsLow, red2ThresholdsHigh)
            .addColorThresholds(LEDIndicator.BLUE_NECTAR, true, blueThresholdsLow, blueThresholdsHigh)
            .buildColorThresholdSets()
            .setFilterContourParams(true, colorBlobFilterParams);

    private final Robot robot;
    private final TrcTriggerDigitalSource hiveTippedTrigger;
    private HiveState redHiveState = HiveState.Unknown;
    private HiveState blueHiveState = HiveState.Unknown;
    private TrcEvent hiveTippedEvent = null;

    /**
     * Constructor: Creates an instance of the object.
     *
     * @param robot specifies the robot object.
     */
    public Vision(Robot robot)
    {
        super(moduleName, createParams(robot));
        this.robot = robot;

        hiveTippedTrigger = hasVisionJob(null, VisionJob.AprilTag)?
            new TrcTriggerDigitalSource(moduleName + ".hiveTippedTrigger", this::getHiveTippedState): null;

        if (RobotParams.Preferences.showVisionStatus)
        {
            enableStatusUpdate(8);
        }
    }   //Vision

    /**
     * This method creates the vision parameters from the robot's cameras and the RobotParams preferences.
     *
     * @param robot specifies the robot object.
     * @return vision parameters.
     */
    private static Params createParams(Robot robot)
    {
        Params params = new Params()
            .setAprilTagFieldPose(Vision::getClusterFieldPose)
            .setColorBlobParams(colorBlobPipelineParams)
            .setLimelightPipelineIndex(LimelightPipeline.Python, LIMELIGHT_PYTHON_PIPELINE)
            .setLimelightPipelineIndex(LimelightPipeline.NeuralNet, LIMELIGHT_NEURALNET_PIPELINE)
            .setTargetCallbacks(Vision::getTargetKnownWidth, Vision::getTargetGroundOffset)
            .setViewOptions(RobotParams.Preferences.showVisionView, RobotParams.Preferences.showVisionStat)
            .setStreamOptions(
                RobotParams.Preferences.useCameraStreamProcessor, RobotParams.Preferences.streamWebcamToDashboard)
            .setWebcamFocus(RobotParams.Preferences.lockWebcamFocus? WEBCAM_FOCUS_LENGTH: null)
            .setWebcamExposure(
                RobotParams.Preferences.useManualExposure? WEBCAM_EXPOSURE: null,
                RobotParams.Preferences.useManualExposure? WEBCAM_GAIN: null);

        if (RobotParams.Preferences.useSolvePnp)
        {
            // SolvePnp takes one object size: the nectar size. Pollen is smaller, so its distance reads long.
            params.setSolvePnp(NECTAR_DIAMETER, NECTAR_DIAMETER);
        }

        for (TrcVision.CameraInfo camInfo: robot.robotInfo.camInfos)
        {
            if (camInfo == limelightInfo && RobotParams.Preferences.useLimelightVision)
            {
                params.setLimelight(
                    camInfo, limelightGameElementMethod,
                    limelightJobs);
            }
            else if (camInfo == aprilTagWebcamInfo && RobotParams.Preferences.useWebCam)
            {
                params.addWebcam(camInfo, aprilTagWebcamJobs);
            }
            else if (camInfo == colorBlobWebcamInfo && RobotParams.Preferences.useWebCam)
            {
                params.addWebcam(camInfo, colorBlobWebcamJobs);
            }
        }

        return params;
    }   //createParams

    /**
     * This method is called when a detect call finds a target. It shows a detected game element on the intake LED.
     *
     * @param job specifies the vision job of the detection.
     * @param target specifies the detected target.
     */
    @Override
    protected void onTargetDetected(VisionJob job, TrcVision.TargetInfo target)
    {
        if (robot.ledIndicator != null && job == VisionJob.GameElement)
        {
            GameElementType gameElementType = GameElementType.fromTarget(target);

            if (gameElementType != null)
            {
                robot.ledIndicator.setIntakePatternState(gameElementType.colorBlobLabel, true);
            }
        }
    }   //onTargetDetected

    /**
     * This method returns the 3D field pose of the AprilTag cluster detected.
     *
     * @param targetInfo specifies target info that contains the detected AprilTag cluster name.
     * @return 3D field pose of the AprilTag cluster, null if unknown.
     */
    private static TrcPose3D getClusterFieldPose(TrcVision.TargetInfo targetInfo)
    {
        return targetInfo.label != null? RobotParams.Game.getClusterPose(targetInfo.label): null;
    }   //getClusterFieldPose

    /**
     * This method is called to get the target's real world width so that vision can accurately calculate the
     * target position from the camera.
     *
     * @param targetType specifies the detected target type: AprilTag ID (Integer), Limelight Python game element ID
     *        (Double), or color blob label / NeuralNet class name (String).
     * @return target real world width in inches, null if not supported or unknown.
     */
    private static Double getTargetKnownWidth(Object targetType)
    {
        GameElementType gameElementType = GameElementType.fromTargetType(targetType);

        return gameElementType != null? gameElementType.diameter: null;
    }   //getTargetKnownWidth

    /**
     * This method is called to get the target offset from ground so that vision can accurately calculate the
     * target position from the camera.
     *
     * @param targetType specifies the detected target type: AprilTag ID (Integer), Limelight Python game element ID
     *        (Double), or color blob label / NeuralNet class name (String).
     * @return target ground offset in inches.
     */
    private static double getTargetGroundOffset(Object targetType)
    {
        // AprilTags are at the hive cluster height, game elements are on the ground.
        return targetType instanceof Integer? RobotParams.Game.APRILTAG_CLUSTER_Z: 0.0;
    }   //getTargetGroundOffset

    /**
     * This method is called by hiveTippedTrigger periodically to determines whether the hive has tipped.
     * Note that this method returns true only if the detected hive has changed tipped state whether it tipped to
     * audience or scoring side. Once the caller gets the notification that the hive has tipped, it must determine
     * which side it has tipped by calling getHiveState().
     *
     * @return true if the hive has changed tipped state, false if no change or vision didn't detect cluster.
     */
    private boolean getHiveTippedState()
    {
        boolean tippedStateChanged = false;
        boolean isRedAlliance = Dashboard.DashboardParams.alliance == Robot.Alliance.Red;
        TrcVision.TargetInfo targetInfo = detectAprilTag(
            null, this::compareTargetHeight,
            isRedAlliance? RobotParams.Game.RED_ALLIANCE_CLUSTER_PREFIX: RobotParams.Game.BLUE_ALLIANCE_CLUSTER_PREFIX);

        if (targetInfo != null)
        {
            HiveState hiveState = getHiveState(targetInfo);
            if (isRedAlliance)
            {
                tippedStateChanged = hiveState != redHiveState;
                if (tippedStateChanged)
                {
                    tracer.traceDebug(
                        moduleName, "RedHiveState changed: %s->%s (target=%s)",
                        redHiveState, hiveState, targetInfo);
                }
                redHiveState = hiveState;
            }
            else
            {
                tippedStateChanged = hiveState != blueHiveState;
                if (tippedStateChanged)
                {
                    tracer.traceDebug(
                        moduleName, "BlueHiveState changed: %s->%s (target=%s)",
                        blueHiveState, hiveState, targetInfo);
                }
                blueHiveState = hiveState;
            }

            if (robot.ledIndicator != null)
            {
                boolean inShootingZone = robot.fieldZoneTrigger != null && robot.fieldZoneTrigger.isInShootingZone();
                robot.ledIndicator.setStatusPattern(
                    LEDIndicator.RED_HIVE_UP,
                    inShootingZone && (redHiveState == HiveState.AudienceUp || redHiveState == HiveState.ScoringUp));
                robot.ledIndicator.setStatusPattern(
                    LEDIndicator.BLUE_HIVE_UP,
                    inShootingZone && (blueHiveState == HiveState.AudienceUp || blueHiveState == HiveState.ScoringUp));
            }
        }
        else
        {
            redHiveState = HiveState.Unknown;
            blueHiveState = HiveState.Unknown;
        }

        return tippedStateChanged;
    }   //getHiveTippedState

    /**
     * This method determines the hive state from the detection result.
     * Note: this method assumes hiveTippedTrigger is enabled.
     *
     * @param targetInfo specifies vision detection result.
     * @return computed hive state.
     */
    private HiveState getHiveState(TrcVision.TargetInfo targetInfo)
    {
        TrcPose3D targetPose = targetInfo.getTargetPose3d();
        boolean isAudienceCluster = targetInfo.label.contains(RobotParams.Game.AUDIENCE_CLUSTER_SUFFIX);
        boolean isUp = targetPose.z >= RobotParams.Game.HIVE_HEIGHT_UP_THRESHOLD;
        boolean isDown = targetPose.z <= RobotParams.Game.HIVE_HEIGHT_LOW_THRESHOLD;
        HiveState hiveState =
            isAudienceCluster && isUp || !isAudienceCluster && isDown? HiveState.AudienceUp:
            !isAudienceCluster && isUp || isAudienceCluster && isDown? HiveState.ScoringUp:
                HiveState.Unknown;

        tracer.traceDebug(moduleName,
            "%s: targetPose=%s, hiveState=%s, redHiveState=%s, blueHiveState=%s",
            targetInfo.label, targetPose, hiveState, redHiveState, blueHiveState);
        return hiveState;
    }   //getHiveState

    /**
     * This method returns the state of the alliance hive.
     *
     * @param alliance specifies the alliance color.
     * @return alliance hive state.
     */
    public HiveState getHiveState(Robot.Alliance alliance)
    {
        return !isHiveTippedTriggerEnabled()? HiveState.Unknown:
               alliance == Robot.Alliance.Red? redHiveState: blueHiveState;
    }   //getHiveState

    /**
     * This method enables the Hive Trigger monitor.
     *
     * @param event specifies the event to signal when the hive tipped state has changed.
     */
    public void enableHiveTippedTrigger(TrcEvent event)
    {
        if (hiveTippedTrigger != null && isVisionJobEnabled(null, VisionJob.AprilTag))
        {
            // OnActive is not HiveUp but HiveStateChanged, so event is signaled when hive changes state to either
            // up or unknown.
            hiveTippedEvent = event;
            hiveTippedTrigger.enableTrigger(TrcTrigger.TriggerMode.OnActive, event);
        }
    }   //enableHiveTippedTrigger

    /**
     * This method disables the Hive Trigger monitor.
     */
    public void disableHiveTippedTrigger()
    {
        if (hiveTippedTrigger != null)
        {
            hiveTippedTrigger.disableTrigger();
            hiveTippedEvent = null;
        }
    }   //disableHiveTippedTrigger

    /**
     * This method checks if the HiveTippedTrigger is enabled.
     *
     * @return true if trigger is enabled, false if disabled.
     */
    public boolean isHiveTippedTriggerEnabled()
    {
        return hiveTippedTrigger != null && hiveTippedTrigger.isEnabled();
    }   //isHiveTippedTriggerEnabled

    /**
     * This method returns the event that will be signaled when Hive Tipped is triggered.
     *
     * @return monitoring event.
     */
    public TrcEvent getHiveTippedEvent()
    {
        return hiveTippedEvent;
    }   //getHiveTippedEvent

    /**
     * This method checks if a given hiveCluster is in the up position.
     *
     * @param hiveCluster specifies the Hive Cluster.
     * @return true if hive cluster is up, false otherwise.
     */
    private boolean isHiveUp(RobotParams.Game.HiveCluster hiveCluster)
    {
        boolean hiveUp = false;

        if (hiveCluster == RobotParams.Game.redAudienceCluster)
        {
            hiveUp = getHiveState(Robot.Alliance.Red) == Vision.HiveState.AudienceUp;
        }
        else if (hiveCluster == RobotParams.Game.redScoringCluster)
        {
            hiveUp = getHiveState(Robot.Alliance.Red) == Vision.HiveState.ScoringUp;
        }
        else if (hiveCluster == RobotParams.Game.blueAudienceCluster)
        {
            hiveUp = getHiveState(Robot.Alliance.Blue) == Vision.HiveState.AudienceUp;
        }
        else if (hiveCluster == RobotParams.Game.blueScoringCluster)
        {
            hiveUp = getHiveState(Robot.Alliance.Blue) == Vision.HiveState.ScoringUp;
        }

        return hiveUp;
    }   //isHiveUp

    /**
     * This method checks if the robot is in shooting zone and if the hive cluster for that zone is in up position.
     *
     * @return true if hive is ready to be shot at, false otherwise.
     */
    public boolean isTargetHiveUp()
    {
        return robot.fieldZoneTrigger != null && robot.fieldZoneTrigger.targetHiveCluster != null &&
               isHiveUp(robot.fieldZoneTrigger.targetHiveCluster);
    }   //isTargetHiveUp

    /**
     * This method does the same check as isTargetHiveUp but also traces all the values that went into the decision
     * so that tip detection can be debugged from the trace log. Use this for one-shot checks (such as an auto command
     * checking if the hive tipped), not for periodic polling.
     *
     * @param caller specifies the caller's name for the log message.
     * @return true if hive is ready to be shot at, false otherwise.
     */
    public boolean isTargetHiveUp(String caller)
    {
        boolean hiveUp = isTargetHiveUp();
        RobotParams.Game.HiveCluster targetCluster = robot.fieldZoneTrigger != null?
            robot.fieldZoneTrigger.targetHiveCluster: null;

        boolean triggerEnabled = hiveTippedTrigger != null && hiveTippedTrigger.isEnabled();

        tracer.traceInfo(
            moduleName,
            "[%s] TipCheck: fieldZoneTrigger=%s, targetCluster=%s, hiveTippedTriggerEnabled=%s, redHive=%s, " +
            "blueHive=%s, hiveUp=%s",
            caller, robot.fieldZoneTrigger != null, targetCluster != null? targetCluster.name: null,
            triggerEnabled, triggerEnabled? getHiveState(Robot.Alliance.Red): null,
            triggerEnabled? getHiveState(Robot.Alliance.Blue): null, hiveUp);
        return hiveUp;
    }   //isTargetHiveUp

    /**
     * This method checks if Vision has a reading (up or not) of the hive that the robot is targeting. The state is
     * Unknown if the hive tipped trigger is disabled or the hive AprilTags have not been detected yet, in which case
     * isTargetHiveUp returns false even though the hive may not be tipped.
     *
     * @return true if there is a hive state reading for the target hive, false otherwise.
     */
    public boolean isTargetHiveStateKnown()
    {
        RobotParams.Game.HiveCluster targetCluster = robot.fieldZoneTrigger != null?
            robot.fieldZoneTrigger.targetHiveCluster: null;

        if (targetCluster == null)
        {
            return false;
        }

        Robot.Alliance hiveAlliance =
            targetCluster == RobotParams.Game.redAudienceCluster || targetCluster == RobotParams.Game.redScoringCluster?
                Robot.Alliance.Red: Robot.Alliance.Blue;

        return getHiveState(hiveAlliance) != HiveState.Unknown;
    }   //isTargetHiveStateKnown

    /**
     * This method is called by the Arrays sort to sort the target objects by decreasing target height.
     *
     * @param a specifies the first target.
     * @param b specifies the second target.
     * @return negative value if a has closer distance than b, 0 if a and b have equal distances, positive value
     *         if a has higher distance than b.
     */
    public int compareTargetHeight(TrcVision.TargetInfo a, TrcVision.TargetInfo b)
    {

        return (int)((b.getTargetPose3d().z - a.getTargetPose3d().z)*1000);
    }   //compareTargetHeight

}   //class Vision
