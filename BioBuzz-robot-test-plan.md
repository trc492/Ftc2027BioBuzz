# BioBuzz robot test plan: post-season library changes

Dec 20, 2026 · @Michael

Run the tests in the order below on BioBuzz, one session per day if needed, and record every result in the results sheet at the end. The order goes from basics to the drive characterization run, which needs the most room and a fresh battery.

This version also tests the new coordinate system (see below). The code now uses the same field and robot coordinates as WPILib on SystemCore, so many numbers you see on the Driver Station and FTC Dashboard have different signs or swapped X and Y compared with before. That is expected; the steps below tell you what to expect.

## The new coordinates

- **Field:** the origin (0, 0) is the field center. **+X points toward the blue alliance wall.** **+Y points to the left of a red driver looking at the blue wall.** A heading of 0 means the robot faces the blue wall; **turning left (counter-clockwise) makes the heading larger.**
- **Robot:** **x is forward, y is left, and turning left is positive.**
- **Turret:** **0 is straight forward, positive turns the turret left**, negative turns it right.

## How to use this plan

- **Do the tests in order.** Later tests rely on earlier ones (for example, vision localization relies on the turret, because the camera is on the turret, and shooting relies on odometry and vision localization).
- **One student drives, one records.** The recorder fills in the results sheet as you go: Pass, Fail or Not run, plus notes.
- **On a failure:** write down what you saw, keep the robot as it is if you can, and save the trace log. Then move on to the next test unless the failure makes it unsafe or impossible.
- **Save the trace logs.** After each OpMode, note the trace log file name next to the test in the results sheet. Copy all logs of the session from the Control Hub's trace log folder and give them to the mentor. Each OpMode also writes a data log with the same name and the extension `.wpilog` (see T12): copy those too.
- **Look for \_ERR and \_FATAL lines.** Unless a step says to expect one, any \_ERR or \_FATAL line in a trace log is a failure to report.
- **Safety:** keep hands clear of the robot whenever an OpMode is running. The turret test (T3), the drive PID tuning (T7), the Auto runs (T9) and the drive characterization (T10) move the robot by themselves: stay out of its path and keep the Driver Station ready to stop it. **If anything moves the wrong way, press Stop first, then write it down.**

## Setup

1. **Get the code.** In GitHub Desktop, pull the latest BioBuzz code (the mentor tells you which branch), including the trclib and ftclib submodules. If you aren't sure the submodules updated, ask the mentor to check them.
2. **Build and deploy** from Android Studio to the Control Hub. The build must finish with no errors.
3. **Check RobotParams.Preferences** (in `RobotParams.java`) is as committed: `debugTurret` and `debugFlywheel` are false unless a step below tells you to turn one on. Turn it back off afterwards and don't commit the change.
4. **Battery:** bring at least two fully charged batteries (12.8 V or more at rest). Swap when the resting voltage drops below 12.0 V.
5. **Driver Station clock:** check that the Driver Hub's date and time are correct. Trace log names use the Control Hub's clock, which comes from the Driver Hub.
6. **FTC Dashboard:** connect a laptop to the robot's Wi-Fi and open FTC Dashboard. Several tests read values or graphs there.
7. **AdvantageScope** (for T12): install it on the laptop (free, from its GitHub releases page). In its preferences, set **Coordinate System** to **Center/Red (Systemcore)**, the robot's field coordinates.
8. **Field:** use the practice field with the AprilTags in place, plus tape to mark a start position and a measured 48 in line (T2 and T10 Part A). Mark the field center with a small piece of tape. For T10 Part B, also find a clear rectangle of floor at least 54 in long and 30 in wide (about 12 ft by 4 ft is better) and measure it.

## Tests

### T1. Startup and TeleOp

1. Run **FtcTeleOp**: Init, wait for it to finish, press Start.
2. Check the driving directions, slowly at first:
   - Left stick up: the robot drives forward.
   - Strafe stick to the left: the robot strafes left.
   - Turn control to the left (stick left or left trigger, depending on the drive mode): the robot turns left.
3. Switch to field-oriented driving, turn the robot 90 deg to the left, and push the left stick up. The robot should still drive the same field direction as before you turned it (away from the driver).
4. Operator gamepad: push the turret stick (right stick) to the right. The turret turns right.
5. Drive around for a minute with every drive and subsystem control you normally use. The driver Dpad no longer changes the flywheel speed (that is now the Shooter flywheel tune item in FtcTest), so Dpad doing nothing is expected.
6. Press Stop. Find the new trace log.

Pass: steps 2 to 4 move the way described; no crash; driving and subsystems work as before; the log's name starts with a date and time matching when you pressed Start (within a minute), and it has no \_ERR or \_FATAL lines.

### T2. Pinpoint odometry

The robot now uses the goBILDA Pinpoint driver built into the FTC SDK, and checks the Pinpoint for heading drift and resets.

1. Run **FtcTest > Subsystems test**. Place the robot on a taped start mark, facing along a measured tape line. Press Start. Write down the robot pose (x, y, heading) shown on the Driver Station.
2. Drive slowly forward 48 in along the tape and stop. The pose should change by 48 in (within 1 in) in the direction the robot faces. If the robot faces the blue wall, **x grows by 48** and y stays the same.
3. Strafe left about 12 in and stop. If the robot faces the blue wall, **y grows**.
4. Turn in place a quarter turn to the left. The **heading grows by about 90**. Turn back.
5. Turn in place two full turns one way, then two full turns back, and stop facing the start direction. The heading should be back within 2 deg of where it started.
6. Spin fast five times each way.
7. Drive at least 2 ft away from the field center and stop. Unplug the Pinpoint's I2C cable for about 2 seconds, then plug it back in.
8. Press Stop and check the trace log.

Pass: steps 2 to 5 within the limits and with the signs described; no "Pinpoint heading drift" \_ERR from steps 2 to 6; exactly one "Pinpoint reset suspected" \_ERR from step 7 (that one is expected) and the pose did not jump to 0, 0, 0. If you see a "Bad Pinpoint read" line, write it in the notes; it is not a failure by itself.

### T3. Turret direction and encoder sync

The turret angle is now counter-clockwise positive: 0 is forward, positive is left. The code was converted without measuring the turret again, so this test checks it first, carefully. **Do this test with the mentor**, keep a hand near the Stop button, and stop at once if the turret drives into a hard stop and keeps pushing.

1. Park the turret by hand near its **left** hard stop (turned all the way counter-clockwise, seen from above). Run **FtcAuto**, choose **Start Position Left**, and press Init. The turret zero-calibrates: it turns slowly to the left until it touches that hard stop (the same stop it used before), then turns to face forward.
2. In the trace log (or the Driver Station), the pan angle at the hard stop reads about **+84 to +86**, and there is no \_ERR about the zero calibration disagreeing with the Axon.
3. Press Stop. Run **FtcAuto** again, choose **Start Position Right**, and press Init. After zero calibration the turret faces **right** (pan angle about -90).
4. Press Stop, then run **FtcTeleOp** right away (don't turn the robot off). The turret should not zero-calibrate again, and it should point where it is supposed to.
5. Run **FtcTest > Tune Subsystem**, load **Shooter.PanCRServo** (AltFunc+Start) and set the target to **45**: the turret turns **left** to 45 deg. Set the target to **-45**: it turns right. Press DpadUp and DpadDown to step through the presets: DpadUp turns it further left, DpadDown further right.

Pass: every step moves the way described; no \_ERR about turret sync or zero calibration; in step 4 the turret angle matches its real position (check it aims at the target in T6).

### T4. Vision localization

1. Run **FtcAuto**, choose the usual match strategy, and press Init. **Do not press Start** in this test.
2. Pick the robot up and carry it around where the camera can see AprilTags. The robot pose should not change while it moves.
3. Set it down on the field and leave it still. Within about 1 second the pose should jump to where the robot really is. Check the numbers with the new coordinates: in the half of the field nearer the blue wall, **x is positive**; to the left of a red driver looking at the blue wall, **y is positive**; facing the blue wall, the **heading is about 0**, facing left (as seen by a red driver) about 90.
4. Nudge it to a new spot and leave it still. The pose should update again.
5. Turn the turret slowly by hand. The pose should not change until the turret stops.
6. Press Stop. Run **FtcTeleOp**, drive to a spot where the camera sees AprilTags, stop, and press the driver's **Back** button. Within about 1 second the pose should match where the robot really is.
7. Still in **FtcTeleOp**, push the robot square into a field corner (any corner, facing any direction) and press **AltFunc+Back** on the driver gamepad. The pose should jump to that corner, with the heading snapped to the nearest 90 deg. Try two different corners.
8. Drive to within 2 ft of the field center and press **AltFunc+Back** again. It should refuse: the driver gamepad rumbles, the status LED blinks magenta, and the pose doesn't change.
9. Press Stop. Run **FtcTest > Vision test** and press Start. With AprilTags in view, the Driver Station shows the detected AprilTag and cluster. Move the robot, then press **Start** on the driver gamepad: the pose should update to where the robot really is. Press **AltFunc+Start** to switch the alliance, then tip that alliance's hive: the Driver Station shows the new hive state.
10. Still in the Vision test, check the **bearing** shown for a detected target: a target to the robot's **left** has a **positive** bearing, a target to the right a negative one.

Pass: steps 2 to 10 behave as described. In the notes, write down one pose you checked in step 3 (where the robot was and what the Driver Station showed), and whether "Vision pose not stable yet" keeps showing on the Driver Station while you drive (that tells the mentor whether the stability check needs loosening).

### T5. Tune Subsystem: shooter motors

The PID code changed internally; tuned subsystems must behave exactly as before. Use the tuning procedure (Tune Subsystem, AltFunc+Start to load, Start to move, DpadUp/DpadDown for presets, Back to stop) on each item:

1. **Shooter.ShootMotor1**: spin to a target, then step through the presets. The flywheel reaches each target and holds it; the graph looks like it used to.
2. **Shooter.TiltMotor**: move through the presets. The hood reaches each target without overshoot or hunting.
3. **Shooter.PanCRServo**: move through the presets. The turret reaches each target and holds. (T3 already checked the directions.)

Pass: each item reaches and holds its targets like before. Write any difference you notice in the notes.

### T6. Shooting

Load balls as in a match. Run **FtcTeleOp** unless the step says otherwise.

1. **Four balls, auto shoot:** load 4 balls and shoot with the AutoShoot button. All 4 shoot, one after another.
2. **One ball:** load a single ball and shoot. It shoots.
3. **Wedged ball:** wedge one ball slightly in the transfer and shoot. The code tries to clear it (reverses briefly) and shoots it, or stops cleanly.
4. **Empty:** shoot with no balls. The shooter stops by itself after about 2 seconds.
5. **Cancel:** start shooting 4 balls and cancel halfway. Everything stops.
6. **Manual (wall) shot:** shoot 4 balls with the manual shot button from the wall shot position.
7. **Tracking:** drive around with the target in view. The turret keeps pointing at the target. Try it from both sides of the hive.
8. **Shooting on the move:** drive slowly sideways past the hive while auto shooting. The balls land on the target (the turret leads the shot in the right direction). If they miss consistently to one side, write down which side and which way the robot was driving.
9. **Data log:** with the mentor, set `debugFlywheel` to true, deploy, and shoot one 4-ball volley, then keep the flywheel spinning for about 20 seconds. Check the trace log folder for a file named like `<date@time>_ShooterDataLog.csv`. Set `debugFlywheel` back to false.
10. **Tune Shoot Table:** run **FtcTest > Tune Shoot Table** and shoot a few balls as usual.

Pass: each step behaves as described, with no \_ERR lines. For steps 3 and 4, write down what the trace log says happened.

### T7. Drive base PIDs

The drive PIDs are tuned in **FtcTest > Tune Subsystem**, with the items **DriveBase.X** (forward), **DriveBase.Y** (sideways, **left is positive**) and **DriveBase.Turn** (**left is positive**). These names changed meaning: X used to be sideways and Y forward. The robot drives by itself: press **Back** to stop a move at any time.

1. Put the robot on the taped start mark facing along the tape line, with at least 5 ft clear in front of it and 3 ft to its **left**. Run **FtcTest > Tune Subsystem** and press Start.
2. On FTC Dashboard, set **TuneSubsystem.subsystemName** to `DriveBase.X` and **target** to 48. Press **AltFunc+Start** to load the current PID values; this also makes the robot's current spot the start position.
3. Press **Start**: the robot drives **48 in forward** and stops. Press **DpadDown** to drive back to the start position, then **DpadUp** to drive the 48 in again. Repeat twice.
4. Do the same with `DriveBase.Y` and a **target** of 24: the robot strafes **24 in to the left**. Load it with **AltFunc+Start** first.
5. Do the same with `DriveBase.Turn` and a **target** of 90: the robot turns **90 deg to the left**.

Pass: every move goes the direction described and stops within 1 in of its target (2 deg for Turn), with no oscillation at the end; repeated moves drive at the same speed and stop at the same place. Write any difference from before in the notes.

### T8. LEDs

Run **FtcTeleOp** and check that the Prism LEDs show their patterns as before (for example, the hive-up pattern when the robot is in the shooting zone and the hive is up). Drive into each shooting zone on both halves of the field: the LED shows the shooting zone, and the turret aims at the right hive.

Pass: LEDs work as before, in every shooting zone.

### T9. Full Auto runs

Every Auto path was converted to the new coordinates. Run each Auto the team used in matches, on **both alliances**, and watch that the robot goes where it used to. **For the first run of each Auto, a student keeps a hand on the Driver Station Stop button.**

1. Run **FtcAuto**. In the match menu, choose **Practice** match **1**, then the alliance, start position and strategy. Before the last menu, press the menu BACK button (Dpad left) a few times: each press goes back to the menu you came from, one at a time. Go forward again and press Init, put the robot at its start position, and wait for it to localize.
2. Press Start and let the Auto finish. Press Stop.
3. Check the trace log.
4. Repeat for each Auto you used in matches (for example, Pasteur Left and Right, BioBuzz Auto, Turing Auto), first on the **blue** alliance, then on **red**.

Pass: each Auto drives the same path as before (to the flowers, the garden, the score positions and the park position), on both alliances; the log is named like `<date@time>!Practice01_Auto.log` with the time you pressed Start; it has the line "Stop Continuous localization: localized=true" near Start; in step 1, BACK always went back to the menu you came from. If an Auto goes somewhere wrong, write down which Auto, which alliance and where it went.

## T10. Drive characterization (last)

This test drives the robot by itself to measure how its wheels respond. It takes about 2 minutes and needs a fresh battery and a measured clear area of floor. It runs straight (forward and back), turn in place, then **turns 90 deg right and strafes** (left first, then back along the same line), and turns back.

**Part A: measure the wheel position scale (inches per encoder count)**

1. Run **FtcTest > Subsystems test** and press Start. Don't touch the gamepads during this part.
2. Put the robot on the taped start mark facing along the tape line. Write down the four `DriveEnc` values (fl, fr, bl, br) shown on the Driver Station.
3. Push the robot by hand straight forward exactly 48 in along the tape, slowly, without turning. Write down the four `DriveEnc` values again.
4. For each wheel, subtract the start value from the end value and ignore the sign. Average the four numbers.
5. Wheel position scale = 48 / that average. Example: average 2010 counts gives 48 / 2010 = 0.02388. Repeat steps 2 to 4 once; the two results should agree within 2%.

**Part B: run the characterization**

1. Put in a **fully charged battery** (12.8 V or more at rest).
2. Measure the clear test area: a rectangle of floor with nothing in it, at least 54 in long and 30 in wide (about 12 ft by 4 ft is better). The robot starts with its back against one end (for example, a wall), centered across the width, facing down the length.
3. On FTC Dashboard, open **Config > DriveCharacterization** and set:
   - **testAreaLength** and **testAreaWidth** = the measured area in inches (the length is the longer side).
   - **wheelPosScale** = the scale from Part A.
   - **minBatteryVoltage** = 12.0 (leave as is).
4. Put the robot in its start position. Run **FtcTest > Tune Subsystem** and press Start. On FTC Dashboard, set **TuneSubsystem.subsystemName** to `DriveBase.Characterize`, then press **Start** on the driver gamepad. Stand clear. The robot first drives forward a few inches so it can turn in place, then runs by itself:
   - Straight: 4 runs, forward and back.
   - Turn in place: 4 runs, both ways.
   - A slow 90 deg turn to the **right**, then strafe: 4 runs along the same line (the first one to the robot's left, down the line), then a slow turn back.
5. **To stop it at any time, press any button on the driver gamepad** (or press Stop on the Driver Station).
6. When the Driver Station shows the fit results (kS, kV, kA, kP, maxWheelVel), press Stop.

If the robot doesn't move at all, the area is set too small or wheelPosScale is 0: the trace log says which, and how big the area must be.

If a run stops early or the robot gets close to the side of the area, stop it, write down which run it was (shown on the Driver Station), and tell the mentor.

**Send to the mentor:** the trace log of the run and the CSV file next to it, named like `<date@time>_CmdDriveCharacterization.csv`, plus the wheel position scale from Part A.

Pass: the run finishes, the CSV file exists, and the trace log shows the fit results. The mentor decides whether the numbers are good.

## T11. Vision pose without the field pose table (mentor only)

The AprilTag and Limelight libraries can also compute the robot pose themselves, without the team's AprilTag field pose table. The robot doesn't use these today, and their headings disagree by 90 deg, so one of them is wrong. The mentor sets up the code for this test.

1. With the mentor's test build, put the robot at a measured spot facing the blue wall (heading 0) where both cameras see AprilTags.
2. Compare the pose from the AprilTag SDK path, the Limelight path and the normal localization (T4).

Pass: the mentor records which path matches the normal localization; the other one gets fixed.

## T12. Data log in AdvantageScope

Every OpMode now writes a data log next to its trace log, with the same name and the extension `.wpilog` (`RobotParams.Preferences.useDataLog`, on by default). It holds the robot's numbers over time: robot pose, drive targets, motor powers, encoders and currents, shooter and intake values. AdvantageScope graphs it and replays the robot on the field.

1. Run **FtcTeleOp**: drive around the field for about a minute, spin up the flywheel and shoot a few balls, run the intake. Press Stop.
2. In the trace log folder, find the new `.wpilog` file. Its name must match the trace log's name except for the extension.
3. Open it in AdvantageScope.
   - **Field:** open a 2D Field tab and add `DriveBase/pose`. The robot must move on the field the way it really drove, starting where it started. Play it back with the timeline.
   - **Graphs:** open a Line Graph tab. Add `Shooter/flywheelRpm` and `Shooter/flywheelTargetRpm`: the axis is labeled rpm, and the rpm dips at each shot and recovers. Add `Shooter/panAngle` (deg) and `Intake/current` (A). The current values change about 5 times a second; the others change every loop.
   - **Trace log match:** put the timeline cursor on one shot, read `modeTime` at that moment, and find the trace log lines near that time. They should describe that shot.
4. Open the `.wpilog` of a T9 Auto run. While the robot follows a path, add `DriveBase/targetPose` and `DriveBase/followingPoint` to the 2D Field tab: they show as extra robots, the path target and the point the robot is steering toward just ahead of it.
5. At the end of the T12 trace log, copy the performance lines (the task timing lines and the "Main robot thread average elapsed times" block) into the notes. The mentor checks that the data log doesn't slow the loops.
6. Mentor only: set `useDataLog` to false, run FtcTeleOp with the Dashboard status on, and check that the subsystem status lines and graphs still update (no NaN values). No `.wpilog` file is written. Set it back to true.

Pass: the `.wpilog` exists with the trace log's name; the robot replays its real path on the field; the graphs show values with units; `modeTime` leads to the matching trace log lines; the targets show during the Auto path; the Dashboard works with `useDataLog` off.

## Results sheet

Fill in one row per test as you go. Use the notes for anything unexpected, even on a pass.

| Test | Result | Date | Trace log file | Notes |
| --- | --- | --- | --- | --- |
| T1. Startup and TeleOp |  |  |  |  |
| T2. Pinpoint odometry |  |  |  |  |
| T3. Turret direction and encoder sync |  |  |  |  |
| T4. Vision localization |  |  |  |  |
| T5. Tune Subsystem: shooter motors |  |  |  |  |
| T6. Shooting |  |  |  |  |
| T7. Drive base PIDs |  |  |  |  |
| T8. LEDs |  |  |  |  |
| T9. Full Auto runs |  |  |  |  |
| T10. Drive characterization |  |  |  |  |
| T11. Vision pose without the field pose table |  |  |  |  |
| T12. Data log in AdvantageScope |  |  |  |  |

T10 also needs the wheel position scale from Part A: \_\_\_\_\_\_ inches per count.
