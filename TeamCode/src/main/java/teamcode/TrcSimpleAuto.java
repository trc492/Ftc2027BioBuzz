// >>> Change to the appropriate package path below.
package teamcode;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.Disabled;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.util.ElapsedTime;

@Autonomous(name="Trc: Simple Auto", group="Autonomous")
// >>> Comment out the Disabled line below.
@Disabled
public class TrcSimpleAuto extends LinearOpMode {
    // >>> Update the following constants appropriately.
    // >>> Update the motor names to their corresponding motor names.
    private static final Boolean IS_2MOTOR_DRIVE = false;  // The default is false, meaning a 4 motor drive
    private static final String LFDRIVE_NAME = "lfDriveMotor";
    private static final String RFDRIVE_NAME = "rfDriveMotor";
    private static final String LBDRIVE_NAME = "lbDriveMotor";
    private static final String RBDRIVE_NAME = "rbDriveMotor";
    // >>> Update their motor directions correspondingly.
    private static final DcMotorSimple.Direction LFDRIVE_DIRECTION = DcMotor.Direction.REVERSE;
    private static final DcMotorSimple.Direction RFDRIVE_DIRECTION = DcMotor.Direction.FORWARD;
    private static final DcMotorSimple.Direction LBDRIVE_DIRECTION = DcMotor.Direction.REVERSE;
    private static final DcMotorSimple.Direction RBDRIVE_DIRECTION = DcMotor.Direction.FORWARD;
    // >>> Update to the appropriate auto running time and auto running power.
    private static final Double FORWARDS_DRIVE_TIME = 0.0; // Change this to the time it takes you to drive forwards (in miliseconds)
    private static final Double BACKWARDS_DRIVE_TIME = 0.0; // Change this to the time it takes you to drive backwards (in miliseconds)
    private static final double FORWARD_RUN_POWER = 0.5;
    private static final double BACKWARD_RUN_POWER = -0.1;
    private boolean runningForward = true;

    @Override
    public void runOpMode() {
        final ElapsedTime runtime = new ElapsedTime();
        final DcMotor lfDrive, rfDrive, lbDrive, rbDrive;

        if (IS_2MOTOR_DRIVE){
            lfDrive = hardwareMap.get(DcMotor.class, LFDRIVE_NAME);
            rfDrive = hardwareMap.get(DcMotor.class, RFDRIVE_NAME);
            lbDrive = null;
            rbDrive = null;
            lfDrive.setDirection(LFDRIVE_DIRECTION);
            rfDrive.setDirection(RFDRIVE_DIRECTION);
        }
        else {
            lfDrive = hardwareMap.get(DcMotor.class, LFDRIVE_NAME);
            rfDrive = hardwareMap.get(DcMotor.class, RFDRIVE_NAME);
            lbDrive = hardwareMap.get(DcMotor.class, LBDRIVE_NAME);
            rbDrive = hardwareMap.get(DcMotor.class, RBDRIVE_NAME);
            lfDrive.setDirection(LFDRIVE_DIRECTION);
            rfDrive.setDirection(RFDRIVE_DIRECTION);
            lbDrive.setDirection(LBDRIVE_DIRECTION);
            rbDrive.setDirection(RBDRIVE_DIRECTION);
        }

        waitForStart();

        runtime.reset();
        while (opModeIsActive())
        {
            if (runningForward)
            {
                if (runtime.milliseconds() < FORWARDS_DRIVE_TIME)
                {
                    if (IS_2MOTOR_DRIVE) {
                        lfDrive.setPower(FORWARD_RUN_POWER);
                        rfDrive.setPower(FORWARD_RUN_POWER);
                    }
                    else {
                        lfDrive.setPower(FORWARD_RUN_POWER);
                        rfDrive.setPower(FORWARD_RUN_POWER);
                        lbDrive.setPower(FORWARD_RUN_POWER);
                        rbDrive.setPower(FORWARD_RUN_POWER);
                    }
                }
                else
                {
                    if (IS_2MOTOR_DRIVE) {
                        lfDrive.setPower(0.0);
                        rfDrive.setPower(0.0);
                    }
                    else {
                        lfDrive.setPower(0.0);
                        rfDrive.setPower(0.0);
                        lbDrive.setPower(0.0);
                        rbDrive.setPower(0.0);
                    }
                    runningForward = false;
                    runtime.reset();
                }
            }
            else {
                if (runtime.milliseconds() < BACKWARDS_DRIVE_TIME){
                    if (IS_2MOTOR_DRIVE){
                        lfDrive.setPower(BACKWARD_RUN_POWER);
                        rfDrive.setPower(BACKWARD_RUN_POWER);
                    }
                    else {
                        lfDrive.setPower(BACKWARD_RUN_POWER);
                        rfDrive.setPower(BACKWARD_RUN_POWER);
                        lbDrive.setPower(BACKWARD_RUN_POWER);
                        rbDrive.setPower(BACKWARD_RUN_POWER);
                    }
                }
                else {
                    if (IS_2MOTOR_DRIVE) {
                        lfDrive.setPower(0.0);
                        rfDrive.setPower(0.0);
                    }
                    else {
                        lfDrive.setPower(0.0);
                        rfDrive.setPower(0.0);
                        lbDrive.setPower(0.0);
                        rbDrive.setPower(0.0);
                    }
                    break;
                }
            }
        }
    }
}
