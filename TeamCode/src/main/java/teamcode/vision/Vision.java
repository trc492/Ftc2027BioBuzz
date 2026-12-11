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

import org.firstinspires.ftc.robotcore.external.hardware.camera.WebcamName;
import org.firstinspires.ftc.robotcore.external.hardware.camera.controls.ExposureControl;
import org.firstinspires.ftc.robotcore.external.hardware.camera.controls.FocusControl;
import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
import org.firstinspires.ftc.vision.VisionProcessor;
import org.firstinspires.ftc.vision.apriltag.AprilTagProcessor;

import java.util.ArrayList;
import java.util.Comparator;

import ftclib.robotcore.FtcOpMode;
import ftclib.vision.FtcCameraStreamProcessor;
import ftclib.vision.FtcEocvColorBlobProcessor;
import ftclib.vision.FtcLimelightVision;
import ftclib.vision.FtcVision;
import ftclib.vision.FtcVisionAprilTag;
import teamcode.Dashboard;
import teamcode.Robot;
import teamcode.RobotParams;
import teamcode.indicators.LEDIndicator;
import trclib.pathdrive.TrcPose2D;
import trclib.pathdrive.TrcPose3D;
import trclib.robotcore.TrcDbgTrace;
import trclib.robotcore.TrcEvent;
import trclib.sensor.TrcTrigger;
import trclib.sensor.TrcTriggerDigitalSource;
import trclib.vision.TrcHomographyMapper;
import trclib.vision.TrcOpenCvColorBlobPipeline;
import trclib.vision.TrcVision;

/**
 * This class implements AprilTag/Eocv/Limelight Vision for the game season. It creates and initializes all the vision
 * target info as well as providing info for the robot, camera and the field. It also provides methods to get the
 * location of the robot and detected targets.
 */
public class Vision
{
    private final String moduleName = getClass().getSimpleName();

    // Limelight camera properties
    public static final int NUM_LIMELIGHT_PIPELINES = 3;
    public static final TrcVision.CameraInfo limelightInfo = new TrcVision.CameraInfo()
        .setCameraInfo("Limelight3a", 640, 480)
        .setCameraFOV(54.505, 42.239)
        // TODO: Need to measure
        .setCameraPose(0.0, 0.0, 16.361, 18.0, 10.0, 0.0);
    // AprilTag webcam properties
    public static final TrcVision.CameraInfo aprilTagWebcamInfo = new TrcVision.CameraInfo()
        .setCameraInfo("Webcam 1", 640, 480)
        .setCameraPose(0.0, 0.0, 13.793, 40.0, 0.0, 0.0);
    // Fixed focus length for the AprilTag webcam (camera specific units, see the lock trace for the range). The lens
    // calibration assumes a fixed focus; autofocus changes the effective focal length and scales AprilTag distances.
    public static final double APRILTAG_WEBCAM_FOCUS_LENGTH = 0.0;
    // Manual exposure for the AprilTag webcam. Auto exposure darkens the frame when a bright light is in view, so the
    // tags are too dark to detect. A short exposure also reduces motion blur. Starting values, tune them with the
    // ranges in the exposure trace.
    public static final long APRILTAG_WEBCAM_EXPOSURE = 6000;    // in usec
    public static final int APRILTAG_WEBCAM_GAIN = 250;
    // ColorBlob webcam properties
    public static final TrcVision.CameraInfo colorBlobWebcamInfo = new TrcVision.CameraInfo()
        .setCameraInfo("Webcam 2", 640, 480)
        .setCameraPose(0.0, 2.0, 9.75, 0.0, 15.0, 0.0)
        .setHomographyParams(
            new TrcHomographyMapper.Rectangle(
                0.0, 120.0,                     // Camera Top Left
                639.0, 120.0,                   // Camera Top Right
                0.0, 479.0,                     // Camera Bottom Left
                639.0, 479.0),                  // Camera Bottom Right
            new TrcHomographyMapper.Rectangle(
                -12.5626, 48.0 - RobotParams.Robot.robotLength/2.0 - 2.0,   // World Top Left
                11.4375, 44.75 - RobotParams.Robot.robotLength/2.0 - 2.0,   // World Top Right
                -2.5625, 21.0 - RobotParams.Robot.robotLength/2.0 - 2.0,    // World Bottom Left
                2.5626, 21.0 - RobotParams.Robot.robotLength/2.0 - 2.0));   // World Bottom Right

    public enum ColorBlobType
    {
        None(0),
        Yellow(1),
        Red(2),
        Blue(3);

        public final int id;
        ColorBlobType(int id)
        {
            this.id = id;
        }   //ColorBlobType

        public static ColorBlobType fromId(int id)
        {
            for (ColorBlobType type: values())
            {
                if (type.id == id) return type;
            }

            return None;
        }   //fromId
    }   //enum ColorBlobType

    public enum LimelightPipelineType
    {
        AprilTag(0),
        ColorBlob(1),
        NeuralNet(2);

        public final int id;
        LimelightPipelineType(int id)
        {
            this.id = id;
        }   //LimelightPipelineType

        public static LimelightPipelineType fromId(int id)
        {
            for (LimelightPipelineType type: values())
            {
                if (type.id == id) return type;
            }

            return null;
        }   //fromId
    }   //enum LimelightPipelineType

    public enum HiveState
    {
        Unknown,
        AudienceUp,
        ScoringUp
    }   //enum HiveState

    public static final double POLLEN_DIAMETER = 2.8;
    public static final double NECTAR_DIAMETER = 3.6;
//    // Warning: EOCV converts camera stream to RGBA whereas Desktop OpenCV converts it to BGRA. Therefore, the correct
//    // color conversion must be RGBA (or RGB) to whatever color space you want to convert.
//    // HSV Color Space.
//    private static final TrcOpenCvColorBlobPipeline.ColorConversion colorConversion =
//        TrcOpenCvColorBlobPipeline.ColorConversion.RGBToHSV;
//    private static final double[] yellowThresholdsLow = {20.0, 100.0, 60.0};
//    private static final double[] yellowThresholdsHigh = {50.0, 255.0, 255.0};
//    private static final double[] red1ThresholdsLow = {0.0, 80.0, 60.0};
//    private static final double[] red1ThresholdsHigh = {20.0, 255.0, 255.0};
//    private static final double[] red2ThresholdsLow = {160.0, 50.0, 100.0};
//    private static final double[] red2ThresholdsHigh = {180.0, 255.0, 255.0};
//    private static final double[] blueThresholdsLow = {100.0, 100.0, 100.0};
//    private static final double[] blueThresholdsHigh = {140.0, 255.0, 255.0};
//
//    public static final TrcOpenCvColorBlobPipeline.FilterContourParams colorBlobFilterParams =
//        new TrcOpenCvColorBlobPipeline.FilterContourParams()
//            .setMinArea(500.0)
//            .setMinPerimeter(100.0)
//            .setWidthRange(10.0, 1000.0)
//            .setHeightRange(10.0, 1000.0)
//            .setSolidityRange(0.0, 100.0)
//            .setVerticesRange(0.0, 1000.0)
//            .setAspectRatioRange(0.5, 2.5);
//    private static final double colorBlobWidth = 3.6;
//    private static final double colorBlobHeight = 3.6;
//    // Create the pipeline parameters for both yellow, red and blue colorblob here so that Dashboard can access them.
//    public static final TrcOpenCvColorBlobPipeline.PipelineParams colorBlobPipelineParams =
//        new TrcOpenCvColorBlobPipeline.PipelineParams()
//            .setAnnotation(false, false)
//            .setColorConversion(colorConversion)
//            .addColorThresholds(LEDIndicator.YELLOW_BLOB, true, yellowThresholdsLow, yellowThresholdsHigh)
//            .addColorThresholds(LEDIndicator.BLUE_BLOB, true, blueThresholdsLow, blueThresholdsHigh)
//            .buildColorThresholdSets()
//            .setFilterContourParams(true, colorBlobFilterParams);

    private final TrcDbgTrace tracer;
    private final Robot robot;
    private final FtcCameraStreamProcessor cameraStreamProcessor;
    public FtcLimelightVision limelightVision;
    public FtcVisionAprilTag aprilTagWebcamVision;
    private AprilTagProcessor aprilTagWebcamProcessor;
//    public FtcVisionEocvColorBlob colorBlobWebcamVision = null;
//    private FtcEocvColorBlobProcessor colorBlobWebcamProcessor;
    public FtcVision ftcVision;
    private int statusUpdateLine = -1;
    private final TrcTriggerDigitalSource hiveTippedTrigger;
    private HiveState redHiveState = HiveState.Unknown;
    private HiveState blueHiveState = HiveState.Unknown;
    private TrcEvent hiveTippedEvent = null;

    /**
     * Constructor: Create an instance of the object.
     *
     * @param robot specifies the robot object.
     */
    public Vision(Robot robot)
    {
        FtcOpMode opMode = FtcOpMode.getInstance();
        ArrayList<VisionProcessor> visionProcessorsList = new ArrayList<>();
        WebcamName aprilTagWebcam = null;

        this.tracer = new TrcDbgTrace();
        this.robot = robot;

        if (RobotParams.Preferences.useWebCam && RobotParams.Preferences.useCameraStreamProcessor)
        {
            cameraStreamProcessor = new FtcCameraStreamProcessor();
            visionProcessorsList.add(cameraStreamProcessor);
            com.acmerobotics.dashboard.FtcDashboard.getInstance().startCameraStream(cameraStreamProcessor, 0);
        }
        else
        {
            cameraStreamProcessor = null;
        }

        for (TrcVision.CameraInfo camInfo: robot.robotInfo.camInfos)
        {
            if (camInfo == limelightInfo && RobotParams.Preferences.useLimelightVision)
            {
                tracer.traceInfo(moduleName, "Creating LimelightVision for ColorBlob...");
                limelightVision = new FtcLimelightVision(
                    camInfo, null, this::getLimelightTargetKnownWidth, this::getLimelightTargetGroundOffset);
//                limelightVision.tracer.setTraceLevel(TrcDbgTrace.MsgLevel.DEBUG);
            }
            else if (camInfo == aprilTagWebcamInfo && RobotParams.Preferences.useWebCam &&
                     RobotParams.Preferences.useWebcamAprilTagVision)
            {
                tracer.traceInfo(moduleName, "Creating WebcamVision for AprilTag...");
                aprilTagWebcam = opMode.hardwareMap.get(WebcamName.class, camInfo.camName);
                FtcVisionAprilTag.Parameters aprilTagParams = new FtcVisionAprilTag.Parameters()
                    .setDrawTagIdEnabled(true)
                    .setDrawTagOutlineEnabled(true)
                    .setDrawAxesEnabled(false)
                    .setDrawCubeProjectionEnabled(false)
                    .setOutputUnits(DistanceUnit.INCH, AngleUnit.DEGREES);
                aprilTagWebcamVision = new FtcVisionAprilTag(
                    aprilTagParams, AprilTagProcessor.TagFamily.TAG_36h11, camInfo, this::getClusterFieldPose);
//                aprilTagWebcamVision.tracer.setTraceLevel(TrcDbgTrace.MsgLevel.DEBUG);
                aprilTagWebcamProcessor = aprilTagWebcamVision.getVisionProcessor();
                visionProcessorsList.add(aprilTagWebcamProcessor);
            }
//            else if (camInfo == colorBlobWebcamInfo && RobotParams.Preferences.useWebCam &&
//                     RobotParams.Preferences.useWebcamColorBlobVision)
//            {
//                TrcOpenCvColorBlobPipeline.SolvePnpParams solvePnpParams = null;
//
//                tracer.traceInfo(moduleName, "Creating WebcamVision for ColorBlob...");
//                colorBlobWebcam = opMode.hardwareMap.get(WebcamName.class, camInfo.camName);
//                if (RobotParams.Preferences.useSolvePnp)
//                {
//                    solvePnpParams =
//                        new TrcOpenCvColorBlobPipeline.SolvePnpParams().setObjectSize(colorBlobWidth, colorBlobHeight);
//                    if (camInfo.lensInfo != null)
//                    {
//                        solvePnpParams.setSolvePnpParams(camInfo.lensInfo, camInfo.camPose);
//                    }
//                }
//
//                colorBlobWebcamVision = new FtcVisionEocvColorBlob(
//                    "ColorBlobVision", colorBlobPipelineParams, solvePnpParams, camInfo.cameraRect, camInfo.worldRect);
//                colorBlobWebcamProcessor = colorBlobWebcamVision.getVisionProcessor();
//                visionProcessorsList.add(colorBlobWebcamProcessor);
//            }
        }

        if (!visionProcessorsList.isEmpty())
        {
            VisionProcessor[] visionProcessors = new VisionProcessor[visionProcessorsList.size()];
            visionProcessorsList.toArray(visionProcessors);
            if (RobotParams.Preferences.useWebCam)
            {
                // Use USB webcams.
                ftcVision = new FtcVision(
                    aprilTagWebcam, null, aprilTagWebcamInfo.camImageWidth,
                    aprilTagWebcamInfo.camImageHeight, RobotParams.Preferences.showVisionView,
                    RobotParams.Preferences.showVisionStat, visionProcessors);
                setWebcamFocus(RobotParams.Preferences.lockWebcamFocus, APRILTAG_WEBCAM_FOCUS_LENGTH);
                setWebcamExposure(
                    RobotParams.Preferences.useManualExposure, APRILTAG_WEBCAM_EXPOSURE, APRILTAG_WEBCAM_GAIN);
            }

            // Disable all vision until they are needed.
            for (VisionProcessor processor : visionProcessors)
            {
                ftcVision.setProcessorEnabled(processor, false);
            }
        }

        hiveTippedTrigger = aprilTagWebcamVision != null?
            new TrcTriggerDigitalSource(moduleName + ".hiveTippedTrigger", this::getHiveTippedState): null;

        if (RobotParams.Preferences.showVisionStatus)
        {
            enableStatusUpdate(8);
        }
    }   //Vision

    /**
     * This method closes the vision portal and is normally called at the end of an OpMode.
     */
    public void close()
    {
        if (ftcVision != null)
        {
            ftcVision.close();
        }
    }   //close

    /**
     * This method enables/disables FPS meter on the viewport.
     *
     * @param enabled specifies true to enable FPS meter, false to disable.
     */
    public void setFpsMeterEnabled(boolean enabled)
    {
        if (ftcVision != null)
        {
            ftcVision.setFpsMeterEnabled(enabled);
        }
    }   //setFpsMeterEnabled

//    /**
//     * This method returns the AprilTag webcam.
//     *
//     * @return AprilTag webcam.
//     */
//    public WebcamName getAprilTagWebcam()
//    {
//        return aprilTagWebcam;
//    }   //getAprilTagWebcam
//
//    /**
//     * This method returns the ColorBlob webcam.
//     *
//     * @return ColorBlob webcam.
//     */
//    public WebcamName getColorBlobWebcam()
//    {
//        return colorBlobWebcam;
//    }   //getColorBlobWebcam
//
//    /**
//     * This method returns the active camera if we have two webcams.
//     *
//     * @return active camera.
//     */
//    public WebcamName getActiveWebcam()
//    {
//        return ftcVision.getActiveWebcam();
//    }   //getActiveWebcam
//
//    /**
//     * This method sets the active webcam.
//     *
//     * @param webcam specifies the webcam to be set as active.
//     */
//    public void setActiveWebcam(WebcamName webcam)
//    {
//        ftcVision.setActiveWebcam(webcam);
//    }   //setActiveWebcam

    /**
     * This method sets the webcam focus to match the lockWebcamFocus preference: fixed focus at the given focus length
     * if lockFocus is true, autofocus otherwise. FtcVision changes the camera only if it differs, because the camera
     * may keep its focus mode from a previous OpMode until it is power cycled.
     *
     * @param lockFocus specifies true to lock the focus, false to use autofocus.
     * @param focusLength specifies the focus length to lock at, in camera specific units, ignored if lockFocus is
     *        false.
     */
    private void setWebcamFocus(boolean lockFocus, double focusLength)
    {
        FocusControl.Mode prevMode = ftcVision.getFocusMode();
        boolean success = lockFocus? ftcVision.setFixedFocus(focusLength): ftcVision.setAutoFocus();
        double[] focusRange = ftcVision.getFocusSetting();

        tracer.traceInfo(
            moduleName, "Webcam focus: lock=%s, mode=%s->%s, success=%s, focusLength=%s (range %s)",
            lockFocus, prevMode, ftcVision.getFocusMode(), success, ftcVision.getCurrentFocusLength(),
            focusRange != null? focusRange[0] + " to " + focusRange[1]: "unknown");
    }   //setWebcamFocus

    /**
     * This method sets the webcam exposure to match the useManualExposure preference: manual exposure with the given
     * exposure and gain if manualExposure is true, auto exposure otherwise. FtcVision changes the camera only if it
     * differs, because the camera may keep manual exposure from a previous OpMode until it is power cycled.
     *
     * @param manualExposure specifies true for manual exposure, false for auto exposure.
     * @param exposureUsec specifies the exposure time in usec, ignored if manualExposure is false.
     * @param gain specifies the camera gain, ignored if manualExposure is false.
     */
    private void setWebcamExposure(boolean manualExposure, long exposureUsec, int gain)
    {
        ExposureControl.Mode prevMode = ftcVision.getExposureMode();
        boolean success = manualExposure? ftcVision.setManualExposure(exposureUsec, gain): ftcVision.setAutoExposure();
        long[] exposureRange = ftcVision.getExposureSetting();
        int[] gainRange = ftcVision.getGainSetting();

        tracer.traceInfo(
            moduleName,
            "Webcam exposure: manual=%s, mode=%s->%s, success=%s, exposure=%d usec (range %s), gain=%d (range %s)",
            manualExposure, prevMode, ftcVision.getExposureMode(), success, ftcVision.getCurrentExposure(),
            exposureRange != null? exposureRange[0] + " to " + exposureRange[1]: "unknown",
            ftcVision.getCurrentGain(), gainRange != null? gainRange[0] + " to " + gainRange[1]: "unknown");
    }   //setWebcamExposure

    /**
     * This method displays the exposure settings on the dashboard. This will help tuning camera exposure.
     *
     * @param lineNum specifies the dashboard line number to display the info.
     */
    public void displayExposureSettings(int lineNum)
    {
        long[] exposureSetting = ftcVision.getExposureSetting();
        long currExposure = ftcVision.getCurrentExposure();
        int[] gainSetting = ftcVision.getGainSetting();
        int currGain = ftcVision.getCurrentGain();

        if (exposureSetting != null && gainSetting != null)
        {
            robot.dashboard.displayPrintf(
                lineNum, "Exp: %d (%d:%d), Gain: %d (%d:%d)",
                currExposure, exposureSetting[0], exposureSetting[1], currGain, gainSetting[0], gainSetting[1]);
        }
    }   //displayExposureSettings

    /**
     * This method enables vision status update to the specified line on the dashboard.
     *
     * @param lineNum specifies the line on the dashboard to print vision status.
     */
    public void enableStatusUpdate(int lineNum)
    {
        statusUpdateLine = lineNum;
    }   //enableStatusUpdate

    /**
     * This method disables vision status update on the dashboard.
     */
    public void disableStatusUpdate()
    {
        statusUpdateLine = -1;
    }   //disableStatusUpdate

    /**
     * This method enables/disables Limelight vision for the specified pipeline.
     *
     * @param pipelineType specifies the limelight pipeline type to be enabled, null to disable.
     */
    public void setLimelightVisionEnabled(LimelightPipelineType pipelineType)
    {
        if (limelightVision != null)
        {
            if (pipelineType == null)
            {
                limelightVision.setVisionEnabled(-1);
                limelightVision.setStatusResultType(null);
                tracer.traceInfo(moduleName, "Disable Limelight Vision.");
            }
            else
            {
                limelightVision.setVisionEnabled(pipelineType.id);
                limelightVision.setStatusResultType(
                    pipelineType == LimelightPipelineType.AprilTag? FtcLimelightVision.ResultType.Fiducial:
                    pipelineType == LimelightPipelineType.ColorBlob? FtcLimelightVision.ResultType.Python: null);
                tracer.traceInfo(moduleName, "Enable Limelight Vision for " + pipelineType);
                tracer.traceMsg(moduleName, "Limelight pipeline=" + limelightVision.getPipeline());
            }
        }
    }   //setLimelightVisionEnabled

    /**
     * This method checks if Limelight vision is enabled.
     *
     * @return true if enabled, false if disabled.
     */
    public boolean isLimelightVisionEnabled()
    {
        return limelightVision != null && limelightVision.isVisionEnabled();
    }   //isLimelightVisionEnabled

    /**
     * This method calls Limelight vision to detect the object.
     *
     * @param resultType specifies the result type to look for.
     * @param matchIds specifies the object ID(s) to match for, null if no matching required.
     * @param comparator specifies the comparator to sort the array if provided, can be null if not provided.
     * @return detected Limelight object info.
     */
    public FtcLimelightVision.TargetInfo getLimelightDetectedTarget(
        FtcLimelightVision.ResultType resultType, Object matchIds,
        Comparator<? super FtcLimelightVision.TargetInfo> comparator)
    {
        FtcLimelightVision.TargetInfo targetInfo = null;
        LimelightPipelineType pipelineType;

        if (limelightVision != null &&
            (pipelineType = LimelightPipelineType.fromId(limelightVision.getPipeline())) != null)
        {
            String targetName = null;

            targetInfo = limelightVision.getBestDetectedTarget(resultType, comparator, matchIds);
            if (targetInfo != null)
            {
                switch (pipelineType)
                {
                    case AprilTag:
                        // We are not using Limelight for AprilTag, so we should never come here.
                        targetName = RobotParams.Game.getClusterName((int) targetInfo.objId);
                        if (robot.ledIndicator != null)
                        {
                            robot.ledIndicator.setStatusPattern(targetName, true);
                        }
                        break;

                    case ColorBlob:
                    case NeuralNet:
                        targetName = (String) targetInfo.objId;
                        if (robot.ledIndicator != null)
                        {
                            robot.ledIndicator.setIntakePatternState(targetName, true);
                        }
                        break;

                    default:
                        break;
                }
            }

            if (statusUpdateLine != -1)
            {
                robot.dashboard.displayPrintf(
                    statusUpdateLine, "%s(pipeline=%s): %s",
                    targetName, pipelineType, targetInfo != null? targetInfo: "Not found.");
            }
        }

        return targetInfo;
    }   //getLimelightDetectedTarget

    /**
     * This method enables/disables the Vision Processor.
     *
     * @param processor specifies the vision processor to enable/disable.
     * @param enabled specifies true to enable, false to disable.
     */
    public void setVisionProcessorEnabled(VisionProcessor processor, boolean enabled)
    {
        if (processor != null)
        {
            ftcVision.setProcessorEnabled(processor, enabled);
        }
    }   //setVisionProcessorEnabled

    /**
     * This method checks if the Vision Processor is enabled.
     *
     * @param processor specifies the vision processor to enable/disable.
     * @return true if enabled, false if disabled.
     */
    public boolean isVisionProcessorEnabled(VisionProcessor processor)
    {
        return processor != null && ftcVision.isVisionProcessorEnabled(processor);
    }   //isVisionProcessorEnabled

    /**
     * This method enables/disables the CameraStream processor.
     *
     * @param enabled specifies true to enable, false to disable.
     */
    public void setCameraStreamEnabled(boolean enabled)
    {
        if (ftcVision != null && cameraStreamProcessor != null)
        {
            tracer.traceInfo(moduleName, "%s CameraStream Processor.", enabled? "Enabling": "Disabling");
            cameraStreamProcessor.setCameraStreamEnabled(ftcVision, enabled);
        }
    }   //setCameraStreamEnabled

    /**
     * This method checks if the CameraStream processor is enabled.
     *
     * @return true if enabled, false if disabled.
     */
    public boolean isCameraStreamEnabled()
    {
        return cameraStreamProcessor != null && cameraStreamProcessor.isCameraStreamEnabled();
    }   //isAprilTagVisionEnabled

    /**
     * This method enables/disables AprilTag Webcam Vision.
     *
     * @param enabled specifies true to enable, false to disable.
     */
    public void setAprilTagWebcamVisionEnabled(boolean enabled)
    {
        tracer.traceInfo(moduleName, "%s AprilTagWebcamVision", enabled? "Enabling": "Disabling");
        if (!enabled && hiveTippedTrigger != null)
        {
            hiveTippedTrigger.disableTrigger();
        }
        setVisionProcessorEnabled(aprilTagWebcamProcessor, enabled);
    }   //setAprilTagWebcamVisionEnabled

    /**
     * This method checks if AprilTag Webcam Vision is enabled.
     *
     * @return true if enabled, false if disabled.
     */
    public boolean isAprilTagWebcamVisionEnabled()
    {
        return isVisionProcessorEnabled(aprilTagWebcamProcessor);
    }   //isAprilTagWebcamVisionEnabled

    /**
     * This method calls AprilTag Webcam Vision to detect the AprilTag.
     *
     * @param aprilTagIds specifies an array of AprilTag ID to look for, null if match to any ID.
     * @return detected AprilTag object info.
     */
    public FtcVisionAprilTag.TargetInfo getWebcamDetectedAprilTag(int[] aprilTagIds)
    {
        // In this season, there is no single AprilTag. They are all clusters, so we should never come here.
        FtcVisionAprilTag.TargetInfo aprilTagInfo =
            aprilTagWebcamVision.getBestDetectedSingle(null, null, aprilTagIds);

        if (aprilTagInfo != null && robot.ledIndicator != null)
        {
            int id = aprilTagInfo.singleAprilTagId;
            robot.ledIndicator.setStatusPattern(RobotParams.Game.getClusterName(id), true);
        }

        if (statusUpdateLine != -1)
        {
            robot.dashboard.displayPrintf(
                statusUpdateLine, "AprilTag: %s", aprilTagInfo != null ? aprilTagInfo : "Not found.");
        }

        return aprilTagInfo;
    }   //getWebcamDetectedAprilTag

    /**
     * This method calls AprilTag Webcam Vision to detect the AprilTag cluster.
     *
     * @param lastTimestamp specifies the timestamp of the detected target in a previous call, null if not provided.
     *                      In the case when there is no fresh data, the last cached target data will be returned if
     *                      it is newer than lastTimestamp.
     * @param clusterName specifies the name of the cluster to look for, null if matching for any.
     * @param comparator specifies the comparator to sort the array if provided, can be null if not provided.
     * @return detected AprilTag obj info.
     */
    public FtcVisionAprilTag.TargetInfo getWebcamDetectedCluster(
        Double lastTimestamp, String clusterName, Comparator<? super FtcVisionAprilTag.TargetInfo> comparator)
    {
        FtcVisionAprilTag.TargetInfo clusterInfo =
            clusterName != null?
                aprilTagWebcamVision.getBestDetectedCluster(lastTimestamp, comparator, clusterName):
                aprilTagWebcamVision.getBestDetectedCluster(lastTimestamp, comparator);

//        if (clusterInfo != null && robot.ledIndicator != null)
//        {
//            robot.ledIndicator.setStatusPattern(clusterInfo.label, true);
//        }

        if (statusUpdateLine != -1)
        {
            robot.dashboard.displayPrintf(
                statusUpdateLine, "Cluster: %s", clusterInfo != null? clusterInfo: "not found.");
        }

        return clusterInfo;
    }   //getWebcamDetectedCluster

    /**
     * This method returns the 3D field pose of the AprilTag cluster detected.
     *
     * @param targetInfo specifies target info that contains the detected AprilTag cluster name.
     * @return 3D field pose of the AprilTag cluster.
     */
    private TrcPose3D getClusterFieldPose(TrcVision.TargetInfo targetInfo)
    {
        TrcPose3D fieldPose = null;

        switch (targetInfo.label)
        {
            case RobotParams.Game.RED_AUDIENCE_CLUSTER:
                fieldPose = RobotParams.Game.redAudienceCluster.trcPose3d;
                break;

            case RobotParams.Game.RED_SCORING_CLUSTER:
                fieldPose = RobotParams.Game.redScoringCluster.trcPose3d;
                break;

            case RobotParams.Game.BLUE_AUDIENCE_CLUSTER:
                fieldPose = RobotParams.Game.blueAudienceCluster.trcPose3d;
                break;

            case RobotParams.Game.BLUE_SCORING_CLUSTER:
                fieldPose = RobotParams.Game.blueScoringCluster.trcPose3d;
                break;
        }

        return fieldPose;
    }   //getClusterFieldPose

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
        // Look for the highest cluster.
        FtcVisionAprilTag.TargetInfo targetInfo = getWebcamDetectedCluster(
            null,
            isRedAlliance? RobotParams.Game.RED_ALLIANCE_CLUSTER_PREFIX: RobotParams.Game.BLUE_ALLIANCE_CLUSTER_PREFIX,
            this::compareTargetHeight);

        if (targetInfo != null)
        {
            HiveState hiveState = getHiveState(targetInfo);
            if (isRedAlliance)
            {
                // tippedStateChanged set to true if the hiveState has changed from before.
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
                // tippedStateChanged set to true if the hiveState has changed from before.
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
        return !hiveTippedTrigger.isEnabled()? HiveState.Unknown:
               alliance == Robot.Alliance.Red? redHiveState: blueHiveState;
    }   //getHiveState

    /**
     * This method enables the Hive Trigger monitor.
     *
     * @param event specifies the event to signal when the hive tipped state has changed.
     */
    public void enableHiveTippedTrigger(TrcEvent event)
    {
        if (isAprilTagWebcamVisionEnabled())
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
        if (isAprilTagWebcamVisionEnabled())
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

//    /**
//     * This method enables/disables ColorBlob Webcam Vision for the specified ColorBlob type.
//     *
//     * @param colorBlobType specifies the ColorBlob type to be detected, can be null for any type.
//     * @param enabled specifies true to enable, false to disable.
//     */
//    public void setColorBlobWebcamVisionEnabled(ColorBlobType colorBlobType, boolean enabled)
//    {
//        TrcOpenCvColorBlobPipeline colorBlobPipeline =
//            colorBlobWebcamProcessor != null? colorBlobWebcamProcessor.getPipeline(): null;
//
//        if (colorBlobPipeline != null)
//        {
//            if (colorBlobType == null)
//            {
//                colorBlobPipeline.setColorThresholdsEnabled(LEDIndicator.YELLOW_BLOB, enabled);
//                colorBlobPipeline.setColorThresholdsEnabled(LEDIndicator.BLUE_BLOB, enabled);
//            }
//            else
//            {
//                switch (colorBlobType)
//                {
//                    case Yellow:
//                        colorBlobPipeline.setColorThresholdsEnabled(LEDIndicator.YELLOW_BLOB, enabled);
//                        if (enabled)
//                        {
//                            colorBlobPipeline.setColorThresholdsEnabled(LEDIndicator.BLUE_BLOB, false);
//                        }
//                        break;
//
//                    case Blue:
//                        colorBlobPipeline.setColorThresholdsEnabled(LEDIndicator.BLUE_BLOB, enabled);
//                        if (enabled)
//                        {
//                            colorBlobPipeline.setColorThresholdsEnabled(LEDIndicator.YELLOW_BLOB, false);
//                        }
//                        break;
//                }
//            }
//
//            if (enabled)
//            {
//                // Start Dashboard Stream before turning on ColorBlob Processor.
//                setDashboardStreamEnabled(colorBlobWebcamProcessor, true);
//                setVisionProcessorEnabled(colorBlobWebcamProcessor, true);
//            }
//            else
//            {
//                // We are disabling a color threshold set in the ColorBlob pipeline. If all color threshold sets
//                // are disabled, disable the ColorBlob vision processor as well.
//                if (!colorBlobPipeline.isColorThresholdsEnabled(LEDIndicator.YELLOW_BLOB) &&
//                    !colorBlobPipeline.isColorThresholdsEnabled(LEDIndicator.BLUE_BLOB))
//                {
//                    setVisionProcessorEnabled(colorBlobWebcamProcessor, false);
//                    setDashboardStreamEnabled(colorBlobWebcamProcessor, false);
//                }
//            }
//        }
//    }   //setColorBlobWebcamVisionEnabled
//
//    /**
//     * This method checks if ColorBlob Webcam Vision is enabled for the specified ColorBlob type.
//     *
//     * @param colorBlobType specifies the ColorBlob type to be detected, can be null for any type.
//     * @return true if enabled, false if disabled.
//     */
//    public boolean isColorBlobWebcamVisionEnabled(ColorBlobType colorBlobType)
//    {
//        boolean enabled = false;
//        TrcOpenCvColorBlobPipeline colorBlobPipeline =
//            colorBlobWebcamProcessor != null && isVisionProcessorEnabled(colorBlobWebcamProcessor)?
//                colorBlobWebcamProcessor.getPipeline(): null;
//
//        if (colorBlobPipeline != null)
//        {
//            if (colorBlobType == null)
//            {
//                enabled = colorBlobPipeline.isColorThresholdsEnabled(LEDIndicator.YELLOW_BLOB) ||
//                    colorBlobPipeline.isColorThresholdsEnabled(LEDIndicator.BLUE_BLOB);
//            }
//            else
//            {
//                switch (colorBlobType)
//                {
//                    case Yellow:
//                        enabled = colorBlobPipeline.isColorThresholdsEnabled(LEDIndicator.YELLOW_BLOB);
//                        break;
//
//                    case Blue:
//                        enabled = colorBlobPipeline.isColorThresholdsEnabled(LEDIndicator.BLUE_BLOB);
//                        break;
//                }
//            }
//        }
//
//        return enabled;
//    }   //isColorBlobWebcamVisionEnabled
//
//    /**
//     * This method calls ColorBlob Webcam Vision to detect the specified ColorBlob.
//     *
//     * @param colorBlobType specifies the ColorBlob type to be detected, can be null for any type.
//     * @param groundOffset specifies the ground offset of the detected sample.
//     * @return detected color blob object info.
//     */
//    public TrcVision.TargetInfo getWebcamDetectedColorBlob(ColorBlobType colorBlobType, double groundOffset)
//    {
//        TrcVision.TargetInfo colorBlobInfo = null;
//
//        if (isColorBlobWebcamVisionEnabled(colorBlobType))
//        {
//            colorBlobInfo = colorBlobWebcamVision != null?
//                colorBlobWebcamVision.getBestDetectedTarget(this::colorBlobFilter, colorBlobType, this::compareDistanceY): null;
//        }
//
//        if (colorBlobInfo != null && robot.ledIndicator != null)
//        {
//            robot.ledIndicator.setColorBlobPatternState(colorBlobInfo.label, true);
//        }
//
//        if (statusUpdateLine != -1)
//        {
//            if (colorBlobInfo != null)
//            {
//                robot.dashboard.displayPrintf(statusUpdateLine, "%s: %s", colorBlobInfo.label, colorBlobInfo);
//            }
//            else
//            {
//                robot.dashboard.displayPrintf(statusUpdateLine, "No ColorBlob found.");
//            }
//        }
//
//        return colorBlobInfo;
//    }   //getWebcamDetectedColorBlob

    /**
     * This method uses vision to find an AprilTag and uses the AprilTag's absolute field location and its relative
     * position from the camera to calculate the robot's absolute field location.
     *
     * @return robot field location.
     */
    public TrcPose2D getRobotFieldPose()
    {
        TrcPose2D robotPose = null;

        if (isAprilTagWebcamVisionEnabled())
        {
            // Find any AprilTag Cluster in view.
            FtcVisionAprilTag.TargetInfo clusterInfo = getWebcamDetectedCluster(null, null, null);

            if (clusterInfo != null)
            {
                robotPose = clusterInfo.getRobotPose();
            }
        }
        else if (isLimelightVisionEnabled() &&
            LimelightPipelineType.fromId(limelightVision.getPipeline()) == LimelightPipelineType.AprilTag)
        {
            FtcLimelightVision.TargetInfo aprilTagInfo =
                getLimelightDetectedTarget(FtcLimelightVision.ResultType.Fiducial, null, null);

            if (aprilTagInfo != null)
            {
                robotPose = aprilTagInfo.getRobotPose();
            }
        }

        return robotPose;
    }   //getRobotFieldPose

    /**
     * This method enables/disables the Dashboard Streaming of the specified ColorBlob processor.
     *
     * @param processor specifies the ColorBlob processor to have the Dashboard stream enabled/disabled.
     * @param enabled specifies true to enable stream, false to disable.
     */
    public void setDashboardStreamEnabled(FtcEocvColorBlobProcessor processor, boolean enabled)
    {
        if (RobotParams.Preferences.streamWebcamToDashboard)
        {
            if (enabled)
            {
                processor.enableDashboardStream();
            }
            else
            {
                processor.disableDashboardStream();
            }
        }
    }   //setDashboardStreamEnabled

    /**
     * This method is called to get the target's real world width so that vision can accurately calculate the
     * target position from the camera.
     *
     * @param targetType specifies the detected target type.
     * @return target real world width in inches, null if not supported or unknown.
     */
    private Double getLimelightTargetKnownWidth(Object targetType)
    {
        double targetId = (Double) targetType;
        ColorBlobType colorBlobType = ColorBlobType.fromId((int) targetId);
        Double width;

        switch (colorBlobType)
        {
            case Yellow:
                width = POLLEN_DIAMETER;
                break;

            case Red:
            case Blue:
                width = NECTAR_DIAMETER;
                break;

            default:
                width = null;
                break;
        }

        return width;
    }   //getLimelightTargetKnownWidth

    /**
     * This method is called to get the target offset from ground so that vision can accurately calculate the
     * target position from the camera.
     *
     * @param targetId specifies the detected target ID.
     * @return target ground offset in inches.
     */
    private double getLimelightTargetGroundOffset(Object targetId)
    {
        // If targetId is an integer, it's the AprilTag ID, otherwise, it's either pollen or nectar ID string.
        return targetId instanceof Integer? RobotParams.Game.APRILTAG_CLUSTER_Z: 0.0;
    }   //getLimelightTargetGroundOffset

    /**
     * This method is called by ColorBlob Webcam Vision to validate if the detected ColorBlob matches expectation
     * for filtering.
     *
     * @param colorBlobInfo specifies the detected ColorBlob info, can be null for any type.
     * @param context specifies the expected color blob type.
     * @return true if it matches expectation, false otherwise.
     */
    public boolean colorBlobFilter(TrcOpenCvColorBlobPipeline.TargetInfo colorBlobInfo, Object context)
    {
        ColorBlobType colorBlobType = (ColorBlobType) context;
        boolean match = false;

        if (colorBlobType == null)
        {
            match = colorBlobInfo.label.equals(LEDIndicator.YELLOW_POLLEN) ||
                    colorBlobInfo.label.equals(LEDIndicator.RED_NECTAR) ||
                    colorBlobInfo.label.equals(LEDIndicator.BLUE_NECTAR);
        }
        else
        {
            switch (colorBlobType)
            {
                case Yellow:
                    match = colorBlobInfo.label.equals(LEDIndicator.YELLOW_POLLEN);
                    break;

                case Red:
                    match = colorBlobInfo.label.equals(LEDIndicator.RED_NECTAR);
                    break;

                case Blue:
                    match = colorBlobInfo.label.equals(LEDIndicator.BLUE_NECTAR);
                    break;
            }
        }

        return match;
    }   //colorBlobFilter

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

    /**
     * This method is called by the Arrays sort to sort the target objects by decreasing distance Y.
     *
     * @param a specifies the first target.
     * @param b specifies the second target.
     * @return negative value if a has closer distance than b, 0 if a and b have equal distances, positive value
     *         if a has higher distance than b.
     */
    public int compareDistanceY(
        TrcOpenCvColorBlobPipeline.TargetInfo a, TrcOpenCvColorBlobPipeline.TargetInfo b)
    {
        return (int)((b.getTargetDistance() - a.getTargetDistance())*100);
    }   //compareDistanceY

}   //class Vision
