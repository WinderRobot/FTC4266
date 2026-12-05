package org.firstinspires.ftc.teamcode;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.Servo;

/**
 * Code4266 - FTC TeleOp for REV Control Hub / Expansion Hub (Java).
 *
 * GAMEPAD 1 CONTROLS
 *   Left stick Y ........ Drive forward / backward
 *   Left stick X ........ Strafe left / right
 *   Right stick X ....... Turn left / right
 *   Y (toggle) .......... Slow mode ON/OFF (drivetrain at 50% when ON, 100% when OFF)
 *   Left Bumper (toggle)  Intake forward ON/OFF
 *   A (toggle) .......... Intake reverse (eject) ON/OFF
 *   Right Bumper (toggle) Shooter ON/OFF (starts at 70%)
 *   D-Pad Up (toggle) ... Servo "serv" moves between position 0 and its toggled position
 *
 * GAMEPAD 2 CONTROLS
 *   D-Pad Up ............ Shooter speed +1% per press (stays at the new value)
 *   D-Pad Down .......... Shooter speed -1% per press (stays at the new value)
 *
 * ROBOT CONFIGURATION (names must match exactly)
 *   Control Hub:   FR = port 0, BR = port 1, BL = port 2, FL = port 3
 *   Expansion Hub: intake = port 0, shooter = port 1
 */
@TeleOp(name = "Code4266", group = "TeleOp")
public class Code4266 extends LinearOpMode {

    // ======================= HARDWARE =======================
    private DcMotor FR, BR, BL, FL;     // Drivetrain (Control Hub)
    private DcMotor intake, shooter;    // Mechanisms (Expansion Hub)
    private Servo serv;                 // Servo named "serv"

    // ======================= SETTINGS =======================
    // Power levels
    private static final double SLOW_MODE_SCALE = 0.50;  // drivetrain power when slow mode is ON
    private static final double FULL_SCALE      = 1.00;  // drivetrain power when slow mode is OFF
    private static final double INTAKE_POWER    = 1.00;  // intake forward/reverse power
    private static final int    SHOOTER_DEFAULT_PERCENT = 70;  // shooter speed at start
    private static final int    SHOOTER_MIN_PERCENT     = 0;
    private static final int    SHOOTER_MAX_PERCENT     = 100;
    private static final int    SHOOTER_STEP_PERCENT    = 1;   // change per D-Pad press

    // Servo positions (0.0 to 1.0). Starts at SERVO_START_POSITION; D-Pad Up toggles to SERVO_TOGGLE_POSITION.
    private static final double SERVO_START_POSITION  = 0.0;
    private static final double SERVO_TOGGLE_POSITION = 0.5;   // change this to the position you want

    // Motor directions - change these if a motor spins the wrong way.
    // Left side is reversed for a standard mecanum layout.
    private static final DcMotorSimple.Direction FR_DIR      = DcMotorSimple.Direction.FORWARD;
    private static final DcMotorSimple.Direction BR_DIR      = DcMotorSimple.Direction.FORWARD;
    private static final DcMotorSimple.Direction BL_DIR      = DcMotorSimple.Direction.REVERSE;
    private static final DcMotorSimple.Direction FL_DIR      = DcMotorSimple.Direction.REVERSE;
    private static final DcMotorSimple.Direction INTAKE_DIR  = DcMotorSimple.Direction.FORWARD;
    private static final DcMotorSimple.Direction SHOOTER_DIR = DcMotorSimple.Direction.FORWARD;

    // Slight boost to strafing to make up for friction when strafing
    private static final double STRAFE_BOOST = 1.1;

    // ======================= STATE =======================
    private boolean slowMode = false;    // toggled by Y
    private boolean shooterOn = false;   // toggled by right bumper
    private boolean servoToggled = false; // toggled by gamepad 1 D-Pad Up (false = start position)
    private int shooterPercent = SHOOTER_DEFAULT_PERCENT;  // current shooter speed, kept until changed

    // Previous button states, used for edge detection (so one press = one toggle)
    private boolean lastY = false;
    private int intakeMode = 0;          // 0 = off, 1 = forward, -1 = reverse
    private boolean lastLeftBumper = false;
    private boolean lastA = false;
    private boolean lastRightBumper = false;
    private boolean lastServoDpadUp = false;  // gamepad 1 D-Pad Up (servo)
    private boolean lastDpadUp = false;
    private boolean lastDpadDown = false;

    @Override
    public void runOpMode() {

        initHardware();

        telemetry.addData("Status", "Initialized - press START");
        telemetry.update();

        waitForStart();

        while (opModeIsActive()) {
            handleToggles();
            driveMecanum();
            controlIntake();
            controlShooter();
            controlServo();
            updateTelemetry();
        }

        stopAllMotors();
    }

    // ======================= INITIALIZATION =======================
    /** Maps all motors, sets directions, zero-power behavior, and run modes. */
    private void initHardware() {
        // Hardware mapping - names must match the Robot Configuration exactly
        FR = hardwareMap.get(DcMotor.class, "FR");
        BR = hardwareMap.get(DcMotor.class, "BR");
        BL = hardwareMap.get(DcMotor.class, "BL");
        FL = hardwareMap.get(DcMotor.class, "FL");

        intake  = hardwareMap.get(DcMotor.class, "intake");
        shooter = hardwareMap.get(DcMotor.class, "shooter");
        serv    = hardwareMap.get(Servo.class, "serv");

        // Directions
        FR.setDirection(FR_DIR);
        BR.setDirection(BR_DIR);
        BL.setDirection(BL_DIR);
        FL.setDirection(FL_DIR);
        intake.setDirection(INTAKE_DIR);
        shooter.setDirection(SHOOTER_DIR);

        // Drivetrain brakes when the stick is released
        FR.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        BR.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        BL.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        FL.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);

        // Mechanisms stop (brake) when power is 0
        intake.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        shooter.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);

        // Open-loop control (no encoder feedback needed)
        FR.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        BR.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        BL.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        FL.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        intake.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        shooter.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);

        // Servo starts at position 0
        serv.setPosition(SERVO_START_POSITION);

        stopAllMotors();
    }

    // ======================= TOGGLES (EDGE DETECTION) =======================
    /**
     * Gamepad 1: Y toggles slow mode, Left Bumper toggles intake forward,
     * A toggles intake reverse, Right Bumper toggles the shooter.
     * Gamepad 2: D-Pad Up/Down adjust the shooter speed by 1% per press.
     * A toggle only fires on the moment the button goes from released to pressed,
     * so holding the button does not flip the state repeatedly.
     */
    private void handleToggles() {
        // Y - slow mode toggle
        if (gamepad1.y && !lastY) {
            slowMode = !slowMode;
        }
        lastY = gamepad1.y;

        // Left Bumper - intake forward toggle (pressing again turns it off;
        // pressing it while reverse is on switches to forward)
        if (gamepad1.left_bumper && !lastLeftBumper) {
            intakeMode = (intakeMode == 1) ? 0 : 1;
        }
        lastLeftBumper = gamepad1.left_bumper;

        // A - intake reverse toggle (pressing again turns it off;
        // pressing it while forward is on switches to reverse)
        if (gamepad1.a && !lastA) {
            intakeMode = (intakeMode == -1) ? 0 : -1;
        }
        lastA = gamepad1.a;

        // Right Bumper - shooter toggle
        if (gamepad1.right_bumper && !lastRightBumper) {
            shooterOn = !shooterOn;
        }
        lastRightBumper = gamepad1.right_bumper;

        // Gamepad 1 D-Pad Up - servo toggle (start position <-> toggle position)
        if (gamepad1.dpad_up && !lastServoDpadUp) {
            servoToggled = !servoToggled;
        }
        lastServoDpadUp = gamepad1.dpad_up;

        // Gamepad 2 D-Pad Up - shooter speed +1% (one step per press, value is kept)
        if (gamepad2.dpad_up && !lastDpadUp) {
            shooterPercent = Math.min(SHOOTER_MAX_PERCENT, shooterPercent + SHOOTER_STEP_PERCENT);
        }
        lastDpadUp = gamepad2.dpad_up;

        // Gamepad 2 D-Pad Down - shooter speed -1% (one step per press, value is kept)
        if (gamepad2.dpad_down && !lastDpadDown) {
            shooterPercent = Math.max(SHOOTER_MIN_PERCENT, shooterPercent - SHOOTER_STEP_PERCENT);
        }
        lastDpadDown = gamepad2.dpad_down;
    }

    // ======================= DRIVETRAIN =======================
    /** Mecanum drive: left stick = drive + strafe, right stick X = turn. */
    private void driveMecanum() {
        double drive  = -gamepad1.left_stick_y;                 // forward/back (stick up is negative)
        double strafe = gamepad1.left_stick_x * STRAFE_BOOST;   // left/right
        double turn   = gamepad1.right_stick_x;                 // rotate

        // Mecanum wheel power calculations
        double flPower = drive + strafe + turn;
        double blPower = drive - strafe + turn;
        double frPower = drive - strafe - turn;
        double brPower = drive + strafe - turn;

        // Normalize so no wheel exceeds 1.0 while keeping the movement direction correct
        double max = Math.max(1.0,
                Math.max(Math.abs(flPower),
                Math.max(Math.abs(blPower),
                Math.max(Math.abs(frPower), Math.abs(brPower)))));

        // Slow mode only scales the drivetrain (NOT the intake or shooter)
        double scale = slowMode ? SLOW_MODE_SCALE : FULL_SCALE;

        FL.setPower(flPower / max * scale);
        BL.setPower(blPower / max * scale);
        FR.setPower(frPower / max * scale);
        BR.setPower(brPower / max * scale);
    }

    // ======================= INTAKE =======================
    /**
     * Intake state is set by the toggles in handleToggles():
     * forward (Left Bumper), reverse (A), or off. Forward and reverse can never
     * be on at the same time, so there are no conflicting commands.
     */
    private void controlIntake() {
        intake.setPower(intakeMode * INTAKE_POWER);
    }

    // ======================= SHOOTER =======================
    /** Shooter runs at the current percent when toggled ON by the right bumper, stops completely when OFF. */
    private void controlShooter() {
        shooter.setPower(shooterOn ? shooterPercent / 100.0 : 0);
    }

    // ======================= SERVO =======================
    /** Moves the servo to the start position (0) or the toggled position. */
    private void controlServo() {
        serv.setPosition(servoToggled ? SERVO_TOGGLE_POSITION : SERVO_START_POSITION);
    }

    // ======================= TELEMETRY =======================
    private void updateTelemetry() {
        telemetry.addData("Slow Mode (Y)", slowMode ? "ON (50%)" : "OFF (100%)");
        telemetry.addData("Shooter (Right Bumper)", shooterOn ? "ON" : "OFF");
        telemetry.addData("Shooter Speed (Gamepad 2 D-Pad)", shooterPercent + "%");

        String intakeState = "OFF";
        if (intakeMode == 1) intakeState = "FORWARD";
        else if (intakeMode == -1) intakeState = "REVERSE";
        telemetry.addData("Intake (Left Bumper / A)", intakeState);
        telemetry.addData("Servo (D-Pad Up)", servoToggled ? SERVO_TOGGLE_POSITION : SERVO_START_POSITION);
        telemetry.update();
    }

    // ======================= SAFETY =======================
    private void stopAllMotors() {
        FR.setPower(0);
        BR.setPower(0);
        BL.setPower(0);
        FL.setPower(0);
        intake.setPower(0);
        shooter.setPower(0);
    }
}
