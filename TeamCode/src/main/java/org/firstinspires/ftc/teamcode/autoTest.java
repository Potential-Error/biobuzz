package org.firstinspires.ftc.teamcode;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.hardware.CRServo;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.util.ElapsedTime;

/**
 * Starter template for an Autonomous OpMode.
 * <p>
 * Hardware names, directions, and subsystem constants match
 * {@link teleopControlOpModeLinear}. Edit the steps inside the
 * "AUTONOMOUS SEQUENCE" section of runOpMode() to build your routine.
 */
@Autonomous(name="Autonomous Test", group="Test")
public class autoTest extends LinearOpMode {

    // ElapsedTime tracks how long the OpMode (and individual steps) have been running.
    private final ElapsedTime runtime   = new ElapsedTime();
    private final ElapsedTime stepTimer = new ElapsedTime();

// ============================================================
// DRIVETRAIN & MECHANISM HARDWARE DECLARATIONS
// ============================================================
    private DcMotor leftFrontDrive  = null;
    private DcMotor leftBackDrive   = null;
    private DcMotor rightFrontDrive = null;
    private DcMotor rightBackDrive  = null;

    private DcMotor intake    = null;
    private DcMotor catapult1 = null;
    private DcMotor catapult2 = null;

// ============================================================
// SERVO HARDWARE DECLARATIONS
// ============================================================
    // Set to true for continuous-rotation servos, false for positional servos.
    private static final boolean USE_CR_SERVOS = false;

    private CRServo rightFlowerRampCR = null;
    private CRServo leftFlowerRampCR  = null;
    private Servo   rightFlowerRamp   = null;
    private Servo   leftFlowerRamp    = null;

    private static final double SERVO_RANGE_DEG       = 270.0;
    private static final double LEFT_SERVO_START_DEG  = 240.0;
    private static final double RIGHT_SERVO_START_DEG =  30.0;
    private static final double SERVO_TRAVEL_DEG      = 105.0;
    private static final double SERVO_MID_DEG         =  50.0;

// ============================================================
// SUBSYSTEM CONSTANTS
// ============================================================
    private static final double INTAKE_IN_POWER  =  1.0;
    private static final double INTAKE_OUT_POWER = -1.0;
    private static final double INTAKE_OFF_POWER =  0.0;

    private static final double SHOOT_4_POWER       = -1.00;
    private static final double SHOOT_3_POWER       = -0.96;
    private static final double SHOOT_2_POWER       = -0.89;
    private static final double SHOOT_1_POWER       = -0.85;
    private static final double CATAPULT_DOWN_POWER =  1.0;
    private static final double CATAPULT_HOLD_POWER =  0.0;

    private static final double CATAPULT_RUN_MS    = 250.0;
    private static final double CATAPULT_RETURN_MS = 300.0;

    private enum RampPosition { UP, MID, DOWN }

    @Override
    public void runOpMode() {
        initHardware();

        telemetry.addData("Status", "Initialized - Waiting for Start");
        telemetry.update();

        // Wait until the driver presses PLAY on the Driver Station.
        waitForStart();
        runtime.reset();

        if (!opModeIsActive()) {
            return;
        }

// ============================================================
// AUTONOMOUS SEQUENCE
// ============================================================
// Build your autonomous routine here using the helper methods below.
// Positive axial = forward, positive lateral = strafe left, positive yaw = turn left.
// Adjust powers and durations (in milliseconds) after testing on the field.

        // Step 1: Example - Move flower ramp to starting/up position
        updateStepTelemetry("1: Raise ramp");
        setRampPosition(RampPosition.UP);

        // Step 2: Example - Drive forward for 1000 ms at 50% power
        updateStepTelemetry("2: Drive forward");
        driveMecanum(0.5, 0.0, 0.0, 1000);

        // Step 3: Example - Pause briefly before next action
        updateStepTelemetry("3: Pause");
        pauseMs(250);

        // Step 4: Example - Launch catapult (uncomment when ready to test shooting)
        // updateStepTelemetry("4: Launch catapult");
        // launchCatapult(SHOOT_4_POWER);

        // Step 5: Stop all mechanisms cleanly at the end of autonomous
        stopAll();
        updateStepTelemetry("Complete");
    }

// ============================================================
// HARDWARE INITIALIZATION
// ============================================================
    private void initHardware() {
        leftFrontDrive  = hardwareMap.get(DcMotor.class, "left_front_drive");
        leftBackDrive   = hardwareMap.get(DcMotor.class, "left_back_drive");
        rightFrontDrive = hardwareMap.get(DcMotor.class, "right_front_drive");
        rightBackDrive  = hardwareMap.get(DcMotor.class, "right_back_drive");

        intake    = hardwareMap.get(DcMotor.class, "intake");
        catapult1 = hardwareMap.get(DcMotor.class, "catapult1");
        catapult2 = hardwareMap.get(DcMotor.class, "catapult2");

        // Match drivetrain directions from TeleOp.
        leftFrontDrive.setDirection(DcMotor.Direction.FORWARD);
        leftBackDrive.setDirection(DcMotor.Direction.FORWARD);
        rightFrontDrive.setDirection(DcMotor.Direction.REVERSE);
        rightBackDrive.setDirection(DcMotor.Direction.REVERSE);

        // BRAKE helps the robot stop crisply between autonomous steps.
        leftFrontDrive.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        leftBackDrive.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        rightFrontDrive.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        rightBackDrive.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);

        intake.setDirection(DcMotor.Direction.FORWARD);
        catapult1.setDirection(DcMotor.Direction.FORWARD);
        catapult2.setDirection(DcMotor.Direction.REVERSE);

        catapult1.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        catapult2.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);

        if (USE_CR_SERVOS) {
            rightFlowerRampCR = hardwareMap.get(CRServo.class, "right_servo");
            leftFlowerRampCR  = hardwareMap.get(CRServo.class, "left_servo");
            leftFlowerRampCR.setDirection(CRServo.Direction.FORWARD);
            rightFlowerRampCR.setDirection(CRServo.Direction.REVERSE);
            leftFlowerRampCR.setPower(0.0);
            rightFlowerRampCR.setPower(0.0);
        } else {
            rightFlowerRamp = hardwareMap.get(Servo.class, "right_servo");
            leftFlowerRamp  = hardwareMap.get(Servo.class, "left_servo");
            setRampPosition(RampPosition.UP);
        }

        stopAll();
    }

// ============================================================
// DRIVETRAIN HELPERS
// ============================================================
    /**
     * Drives the mecanum drivetrain for a fixed duration in milliseconds.
     *
     * @param axial      Forward (+1.0) / Backward (-1.0)
     * @param lateral    Strafe Left (+1.0) / Strafe Right (-1.0)
     * @param yaw        Turn Left (+1.0) / Turn Right (-1.0)
     * @param durationMs How long to drive in milliseconds
     */
    private void driveMecanum(double axial, double lateral, double yaw, double durationMs) {
        double leftFrontPower  = axial + lateral + yaw;
        double rightFrontPower = axial - lateral - yaw;
        double leftBackPower   = axial - lateral + yaw;
        double rightBackPower  = axial + lateral - yaw;

        // Normalize powers so no motor exceeds 1.0 while keeping the motion ratio intact.
        double max = Math.max(Math.abs(leftFrontPower), Math.abs(rightFrontPower));
        max = Math.max(max, Math.abs(leftBackPower));
        max = Math.max(max, Math.abs(rightBackPower));
        if (max > 1.0) {
            leftFrontPower  /= max;
            rightFrontPower /= max;
            leftBackPower   /= max;
            rightBackPower  /= max;
        }

        leftFrontDrive.setPower(leftFrontPower);
        rightFrontDrive.setPower(rightFrontPower);
        leftBackDrive.setPower(leftBackPower);
        rightBackDrive.setPower(rightBackPower);

        pauseMs(durationMs);
        stopDrive();
    }

    private void stopDrive() {
        leftFrontDrive.setPower(0.0);
        rightFrontDrive.setPower(0.0);
        leftBackDrive.setPower(0.0);
        rightBackDrive.setPower(0.0);
    }

// ============================================================
// MECHANISM HELPERS
// ============================================================
    private void setIntakePower(double power) {
        intake.setPower(power);
    }

    private void runIntakeForMs(double power, double durationMs) {
        setIntakePower(power);
        pauseMs(durationMs);
        setIntakePower(INTAKE_OFF_POWER);
    }

    /**
     * Runs the timed catapult launch and automatic return cycle.
     *
     * @param shootPower One of SHOOT_1_POWER through SHOOT_4_POWER
     */
    private void launchCatapult(double shootPower) {
        stepTimer.reset();
        while (opModeIsActive() && stepTimer.milliseconds() < CATAPULT_RUN_MS) {
            catapult1.setPower(shootPower);
            catapult2.setPower(shootPower);
            idle();
        }

        stepTimer.reset();
        while (opModeIsActive() && stepTimer.milliseconds() < CATAPULT_RETURN_MS) {
            catapult1.setPower(CATAPULT_DOWN_POWER);
            catapult2.setPower(CATAPULT_DOWN_POWER);
            idle();
        }

        catapult1.setPower(CATAPULT_HOLD_POWER);
        catapult2.setPower(CATAPULT_HOLD_POWER);
    }

    private void setRampPosition(RampPosition position) {
        if (USE_CR_SERVOS) {
            return;
        }

        switch (position) {
            case DOWN:
                leftFlowerRamp.setPosition(angleToServo(LEFT_SERVO_START_DEG - SERVO_TRAVEL_DEG));
                rightFlowerRamp.setPosition(angleToServo(RIGHT_SERVO_START_DEG + SERVO_TRAVEL_DEG));
                break;
            case MID:
                leftFlowerRamp.setPosition(angleToServo(LEFT_SERVO_START_DEG - SERVO_MID_DEG));
                rightFlowerRamp.setPosition(angleToServo(RIGHT_SERVO_START_DEG + SERVO_MID_DEG));
                break;
            case UP:
            default:
                leftFlowerRamp.setPosition(angleToServo(LEFT_SERVO_START_DEG));
                rightFlowerRamp.setPosition(angleToServo(RIGHT_SERVO_START_DEG));
                break;
        }
    }

    private static double angleToServo(double angleDeg) {
        return angleDeg / SERVO_RANGE_DEG;
    }

// ============================================================
// UTILITY HELPERS
// ============================================================
    /**
     * Waits for the specified duration while exiting immediately if STOP is pressed.
     */
    private void pauseMs(double durationMs) {
        stepTimer.reset();
        while (opModeIsActive() && stepTimer.milliseconds() < durationMs) {
            // Yield briefly so hardware and Driver Station stop events are serviced.
            idle();
        }
    }

    private void stopAll() {
        stopDrive();
        intake.setPower(INTAKE_OFF_POWER);
        catapult1.setPower(CATAPULT_HOLD_POWER);
        catapult2.setPower(CATAPULT_HOLD_POWER);
    }

    private void updateStepTelemetry(String stepName) {
        telemetry.addData("Status", "Running");
        telemetry.addData("Run Time", "%.2f s", runtime.seconds());
        telemetry.addData("Step", stepName);
        telemetry.update();
    }
}
