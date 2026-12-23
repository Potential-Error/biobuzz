package org.firstinspires.ftc.teamcode;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.VoltageSensor;
import com.qualcomm.robotcore.util.ElapsedTime;

import gay.zharel.fateweaver.telemetry.Fate;
import gay.zharel.fateweaver.telemetry.FateTable;


@TeleOp(name="TeleOp Drive Test", group="Testing")
public class teleopDriveTest extends LinearOpMode {

    // ElapsedTime tracks how long the OpMode has been running.
    private ElapsedTime runtime = new ElapsedTime();

    private final FateTable motors = Fate.table("Motors");

    private DcMotor leftFrontDrive  = null;
    private DcMotor leftBackDrive   = null;
    private DcMotor rightFrontDrive = null;
    private DcMotor rightBackDrive  = null;

    private VoltageSensor battery = null;

    @Override
    public void runOpMode() {
        telemetry.addData("Status", "Initialized");
        telemetry.update();

        // hardwareMap links a Java variable to a physical port. Names MUST match the Robot Configuration exactly.
        leftFrontDrive  = hardwareMap.get(DcMotor.class, "left_front_drive");
        leftBackDrive   = hardwareMap.get(DcMotor.class, "left_back_drive");
        rightFrontDrive = hardwareMap.get(DcMotor.class, "right_front_drive");
        rightBackDrive  = hardwareMap.get(DcMotor.class, "right_back_drive");
        battery = hardwareMap.voltageSensor.iterator().next();

        // Reverse right-side motors to account for mirrored drivetrain mounting.
        // If driving behaves backward, verify motor wiring and these direction settings.
        leftFrontDrive.setDirection(DcMotor.Direction.FORWARD);
        leftBackDrive.setDirection(DcMotor.Direction.FORWARD);
        rightFrontDrive.setDirection(DcMotor.Direction.REVERSE);
        rightBackDrive.setDirection(DcMotor.Direction.REVERSE);

        // Pause here until the driver presses START on the Driver Station.
        waitForStart();
        runtime.reset();

        double leftFrontPower  = 0;
        double rightFrontPower = 0;
        double leftBackPower   = 0;
        double rightBackPower  = 0;

        // opModeIsActive() returns false when the driver presses STOP, ending the loop.
        while (opModeIsActive()) {
            double max;

            // Gamepad stick Y is negative when pushed forward; negate so forward = positive axial.
            double axial   = -gamepad1.left_stick_y;  // Note: pushing stick forward gives negative value
            double lateral = -gamepad1.left_stick_x;  // Remove negative sign if strafing wrong direction
            double yaw     = -gamepad1.right_stick_x; // Remove negative sign if turning wrong direction

// ============================================================
// DRIVETRAIN: Mecanum wheel mixing
// ============================================================
            // Each wheel gets a different mix of axial, lateral, and yaw to produce mecanum motion.
            leftFrontPower  = axial + lateral + yaw;
            rightFrontPower = axial - lateral - yaw;
            leftBackPower   = axial - lateral + yaw;
            rightBackPower  = axial + lateral - yaw;

            // If any wheel exceeds 1.0, scale all four down proportionally to preserve the ratio.
            // /= means divide this variable by the value on the right and store the result.
            max = Math.max(Math.abs(leftFrontPower), Math.abs(rightFrontPower));
            max = Math.max(max, Math.abs(leftBackPower));
            max = Math.max(max, Math.abs(rightBackPower));
            if (max > 1.0) {
                leftFrontPower  /= max;
                rightFrontPower /= max;
                leftBackPower   /= max;
                rightBackPower  /= max;
            }

// ============================================================
// WRITE EFFECTORS
// ============================================================
            leftFrontDrive.setPower(leftFrontPower);
            rightFrontDrive.setPower(rightFrontPower);
            leftBackDrive.setPower(leftBackPower);
            rightBackDrive.setPower(rightBackPower);

// ============================================================
// TELEMETRY
// ============================================================
            // telemetry sends labeled data to the Driver Station screen.
            telemetry.addData("Status", "Run Time: " + runtime.toString());
            telemetry.addData("Front left/Right", "%4.2f, %4.2f", leftFrontPower, rightFrontPower);
            telemetry.addData("Back  left/Right", "%4.2f, %4.2f", leftBackPower, rightBackPower);
            telemetry.update();

            // fate logging
            motors.log("LeftFront/Power", leftFrontDrive.getPower());
            motors.log("RightFront/Power", rightFrontDrive.getPower());
            motors.log("LeftBack/Power", leftBackDrive.getPower());
            motors.log("RightBack/Power", rightBackDrive.getPower());
            Fate.log("Battery/Voltage", battery.getVoltage());
        }
    }
}
