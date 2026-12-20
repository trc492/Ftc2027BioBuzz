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

import teamcode.Dashboard;
import teamcode.Robot;
import teamcode.RobotParams;
import teamcode.indicators.LEDIndicator;
import trclib.pathdrive.TrcPose2D;
import trclib.robotcore.TrcDbgTrace;
import trclib.sensor.TrcTrigger;
import trclib.sensor.TrcTriggerGridZones;

/**
 * This class implements a Field Zone Trigger that monitors the robot's movement. It will determine if the robot is
 * in the shooting zones that it can shoot at the appropriate Hive.
 */
public class FieldZoneTrigger
{
    private final String moduleName = getClass().getSimpleName();

    public final TrcDbgTrace tracer;
    public final Robot robot;
    private final TrcTriggerGridZones fieldZoneTrigger;
    public RobotParams.Game.HiveCluster targetHiveCluster = null;
    public TrcPose2D targetFieldPose = null;

    /**
     * Constructor: Creates an instance of the object.
     *
     * @param robot specifies the robot object to access other robot subsystems.
     */
    public FieldZoneTrigger(Robot robot)
    {
        this.tracer = new TrcDbgTrace();
        this.robot = robot;

        tracer.traceInfo(moduleName, "Creating FieldZoneTrigger.");
        fieldZoneTrigger = new TrcTriggerGridZones(
            moduleName, robot.robotBase.driveBase::getXPosition, robot.robotBase.driveBase::getYPosition,
            RobotParams.Game.fieldXThresholdPoints, RobotParams.Game.fieldYThresholdPoints);
    }   //FieldZoneTrigger

    /**
     * This method enables/disables field zone trigger.
     *
     * @param enabled specifies true to enable field zone trigger, false to disable.
     */
    public void setFieldZoneTriggerEnabled(boolean enabled)
    {
        tracer.traceInfo(moduleName, "%s FieldZoneTrigger", enabled? "Enabling": "Disabling");
        if (enabled)
        {
            fieldZoneTrigger.enableTrigger(TrcTrigger.TriggerMode.OnBoth, this::fieldZoneTriggerCallback);
            setTargetHive(fieldZoneTrigger.getGridTriggerInfo());
        }
        else
        {
            fieldZoneTrigger.disableTrigger();
        }
    }   //setFieldGridTriggerEnabled

    /**
     * This method checks if Field Zone Trigger is enabled.
     *
     * @return true if enabled, false if disabled.
     */
    public boolean isFieldZoneTriggerEnabled()
    {
        return fieldZoneTrigger.isEnabled();
    }   //isFieldZoneTriggerEnabled

    /**
     * This method updates the Target Hive according to the robot's location (gridTriggerInfo).
     *
     * @param gridTriggerInfo specifies the gridTriggerInfo.
     */
    private void setTargetHive(TrcTriggerGridZones.GridTriggerInfo gridTriggerInfo)
    {
        boolean inShootingZone =
            isInShootingZone(gridTriggerInfo.xTriggerInfo.currZone, gridTriggerInfo.yTriggerInfo.currZone);

        if (inShootingZone)
        {
            if (Dashboard.DashboardParams.alliance == Robot.Alliance.Red)
            {
                if (gridTriggerInfo.yTriggerInfo.sensorValue > 0.0)
                {
                    targetHiveCluster = RobotParams.Game.redScoringCluster;
                    tracer.traceInfo(moduleName, "Set Target Hive to RED_SCORING.");
                }
                else
                {
                    targetHiveCluster = RobotParams.Game.redAudienceCluster;
                    tracer.traceInfo(moduleName, "Set Target Hive to RED_AUDIENCE.");
                }

                if (robot.ledIndicator != null)
                {
                    robot.ledIndicator.setShootingZone(LEDIndicator.IN_RED_ZONE);
                }
            }
            else
            {
                if (gridTriggerInfo.yTriggerInfo.sensorValue > 0.0)
                {
                    targetHiveCluster = RobotParams.Game.blueScoringCluster;
                    tracer.traceInfo(moduleName, "Set Target Hive to BLUE_SCORING.");
                }
                else
                {
                    targetHiveCluster = RobotParams.Game.blueAudienceCluster;
                    tracer.traceInfo(moduleName, "Set Target Hive to BLUE_AUDIENCE.");
                }

                if (robot.ledIndicator != null)
                {
                    robot.ledIndicator.setShootingZone(LEDIndicator.IN_BLUE_ZONE);
                }
            }
            targetFieldPose = targetHiveCluster.trcPose3d.toTrcPose2D();
        }
        else
        {
            tracer.traceInfo(moduleName, "Not in shooting zone: Don't know Target Hive.");
            targetHiveCluster = null;
            targetFieldPose = null;

            if (robot.ledIndicator != null)
            {
                robot.ledIndicator.setShootingZone(null);
            }
        }

        tracer.traceInfo(
            moduleName, "xTriggerInfo=%s, yTriggerInfo=%s, inShootingZone=%s",
            gridTriggerInfo.xTriggerInfo, gridTriggerInfo.yTriggerInfo, inShootingZone);
    }   //setTargetHive

    /**
     * This method is called when a field zone trigger event occurs.
     *
     * @param context specifies the GridTriggerInfo object.
     * @param canceled specifies true if the trigger was canceled.
     */
    private void fieldZoneTriggerCallback(Object context, boolean canceled)
    {
        if (!canceled)
        {
            setTargetHive((TrcTriggerGridZones.GridTriggerInfo) context);
        }
    }   //fieldZoneTriggerCallback

    /**
     * This method checks the zone map if the given xZone, yZone is a Shooting Zone.
     *
     * @param xZone specifies the x zone index.
     * @param yZone specifies the y zone index.
     * @return true if the zone is a Shooting zone, false otherwise.
    //     */
    private boolean isInShootingZone(int xZone, int yZone)
    {
        boolean isRedAlliance = Dashboard.DashboardParams.alliance == Robot.Alliance.Red;
        boolean[][] zoneMap = isRedAlliance? RobotParams.Game.redZoneMap: RobotParams.Game.blueZoneMap;

        // Rows go along X, columns along Y with index 0 at +Y (see RobotParams.Game).
        return zoneMap[xZone][zoneMap[xZone].length - 1 - yZone];
    }   //isInShootingZone

    /**
     * This method checks the zone map if the robot is currently in a Shooting Zone.
     * @return true if robot is in a Shooting zone, false otherwise.
     */
    public boolean isInShootingZone()
    {
        boolean inShootingZone = false;

        if (isFieldZoneTriggerEnabled())
        {
            TrcTriggerGridZones.GridTriggerInfo gridTriggerInfo = fieldZoneTrigger.getGridTriggerInfo();
            inShootingZone =
                isInShootingZone(gridTriggerInfo.xTriggerInfo.currZone, gridTriggerInfo.yTriggerInfo.currZone);
        }

        return inShootingZone;
    }   //isInShootingZone

}   //class FieldZoneTrigger
