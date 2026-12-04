package org.firstinspires.ftc.teamcode.__________.ShooterTests; // <-- change to match the folder this file is in

import com.acmerobotics.dashboard.FtcDashboard;
import com.acmerobotics.dashboard.config.Config;
import com.acmerobotics.dashboard.telemetry.MultipleTelemetry;
import com.qualcomm.hardware.gobilda.GoBildaPinpointDriver;
import com.qualcomm.robotcore.eventloop.opmode.Disabled;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.Gamepad;
import com.qualcomm.robotcore.hardware.PIDFCoefficients;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.robotcore.external.Telemetry;
import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
import org.firstinspires.ftc.robotcore.external.navigation.Pose2D;

import java.util.Locale;

/*
 * Mecanum drive + goBILDA Pinpoint odometry + flywheel tuner (BLUE alliance).
 * Gives the distance from the robot to the blue HIVE so you can write down
 * which flywheel velocity works at which distance.
 *
 * FIELD FRAME (inches): (0,0) = bottom-left corner, (141.5,141.5) = top-right.
 *   +X right, +Y up, heading 0 = facing +X, CCW positive.
 *
 * RELOCALIZE (A): top-right corner. Robot's BACK against the top wall, LEFT side
 *   against the right wall, facing down the field (heading -90).
 *
 * DISTANCE: to the blue hive cell on the same half of the field as the robot
 *   (top cell if Y > 70.75, bottom cell otherwise).
 *
 * CONTROLS (gamepad1)
 *   Left stick   drive / strafe      Right stick X   turn
 *   RT (hold)    slow drive          A               relocalize in corner
 *   D-pad L/R    pick P / D / F / VELOCITY
 *   D-pad U/D    raise / lower the picked value
 *   RB / LB      step size x10 / /10 (for the picked value)
 *   X            flywheel on / off
 *   B            step test on / off (flywheel jumps between VELOCITY and VELOCITY - STEP_TEST_DELTA)
 *   Y            reset shot stats
 *   BACK         undo all changes (back to the values at INIT)
 *   LT (hold)    unjam: intake + transfer run backward
 *
 * INTAKE + TRANSFER: always running while the OpMode is active. Keep hands clear!
 *
 * FLYWHEELS: both run the same target velocity (ticks/sec). The PIDF values below are
 *   only applied to flywheel2 - flywheel1 keeps the motor's default PIDF.
 *   READY, shot stats and error all use flywheel2. I can only be changed in FTC Dashboard.
 */
@Disabled
@Config
@TeleOp(name = "shooterDistance", group = "TeleOp")
public class shooterDistance extends LinearOpMode {

    // ===================== FIELD / PINPOINT (inches) =====================
    public static double FIELD_SIZE = 141.5;

    public static double ROBOT_LENGTH = 17.9;   // front-to-back
    public static double ROBOT_WIDTH  = 17.9;   // side-to-side

    // Top-right corner pose: back on top wall, left side on right wall, facing -Y
    public static double CORNER_HEADING = -90.0;  // degrees

    // Blue hive cells - estimated from the field picture, measure to confirm
    public static double BLUE_HIVE_TOP_X    = 87.5;
    public static double BLUE_HIVE_TOP_Y    = 84.25;
    public static double BLUE_HIVE_BOTTOM_X = 87.5;
    public static double BLUE_HIVE_BOTTOM_Y = 57.25;

    public static double X_POD_OFFSET = 2.014597644956093;
    public static double Y_POD_OFFSET = -5.210694440706509;

    public static double SLOW_DRIVE_SPEED = 0.4;

    // ===================== FLYWHEELS =====================
    private static final String FLYWHEEL1_NAME = "flywheel1";   // <-- match your config names
    private static final String FLYWHEEL2_NAME = "flywheel2";
    public static boolean FLYWHEEL1_REVERSED = true;
    public static boolean FLYWHEEL2_REVERSED = false;

    // PIDF for flywheel2 only
    public static double FLYWHEEL_P = 76.5;
    public static double FLYWHEEL_I = 0.0;    // Dashboard only
    public static double FLYWHEEL_D = 0.0;
    public static double FLYWHEEL_F = 50.0;
    public static double FLYWHEEL_VELOCITY = 1420;   // ticks/sec

    public static double MAX_VELOCITY      = 2000;
    public static double MIN_TUNE_VELOCITY = 150;
    public static double READY_TOLERANCE   = 30;     // tps - "READY" when this close to target

    // Step test
    public static double STEP_TEST_DELTA     = 300;
    public static long   STEP_TEST_PERIOD_MS = 1500;

    // Shot detection: a shot = velocity drops this far below target
    public static double SHOT_DROP_TPS = 40;

    public static double TRIGGER_THRESHOLD = 0.3;

    // ===================== INTAKE + TRANSFER =====================
    private static final String INTAKE_NAME   = "intake";
    private static final String TRANSFER_NAME = "transfer";
    public static double INTAKE_POWER   = 1.0;   // flip sign if it spins the wrong way
    public static double TRANSFER_POWER = 1.0;

    // ===================== TUNER =====================
    private enum Param {P, D, F, VELOCITY}
    private static final double[] BASE_STEP = {0.5, 0.1, 0.5, 25};
    private final double[] stepScale = {1, 1, 1, 1};
    private Param selected = Param.F;

    // ===================== STATE =====================
    public double distance = 0.0;

    private DcMotor frontLeft, frontRight, backLeft, backRight;
    private DcMotor intake, transfer;
    private DcMotorEx flywheel1, flywheel2;
    private GoBildaPinpointDriver pinpoint;
    private Telemetry dash;

    private double robotX, robotY, robotHeading;
    private boolean hiveTopHalf;

    private final Gamepad g1 = new Gamepad();
    private final Gamepad g1Prev = new Gamepad();
    private final ElapsedTime stepTimer = new ElapsedTime();
    private final ElapsedTime shotTimer = new ElapsedTime();

    private boolean flywheelOn = false;
    private boolean stepTest = false;
    private boolean stepHigh = true;
    private boolean wasReady = false;
    private double targetVelocity = 0;

    private double appliedP = Double.NaN, appliedI = Double.NaN, appliedD = Double.NaN, appliedF = Double.NaN;

    private boolean inDip = false;
    private double dipMin = 0;
    private double lastDrop = Double.NaN;
    private double lastRecoveryMs = Double.NaN;
    private int shots = 0;

    private double startP, startI, startD, startF, startVelocity;

    @Override
    public void runOpMode() {
        dash = new MultipleTelemetry(telemetry, FtcDashboard.getInstance().getTelemetry());

        initDrive();
        initPinpoint();
        initFlywheel();
        initIntakeTransfer();

        startP = FLYWHEEL_P;
        startI = FLYWHEEL_I;
        startD = FLYWHEEL_D;
        startF = FLYWHEEL_F;
        startVelocity = FLYWHEEL_VELOCITY;

        dash.addLine("Intake and transfer start running at PLAY - keep hands clear.");
        dash.addLine("Ready. Square the robot in the top-right corner and press A to relocalize.");
        dash.update();

        waitForStart();
        if (isStopRequested()) return;

        stepTimer.reset();

        while (opModeIsActive()) {
            try {
                g1Prev.copy(g1);
                g1.copy(gamepad1);
            } catch (Exception ignored) {
            }

            pinpoint.update();

            if (pressed(g1.a, g1Prev.a)) {
                relocalizeCorner();
                pinpoint.update();
                gamepad1.rumble(200);
            }

            updateDistance();
            drive();

            buttons();
            applyGains();
            applyVelocity();
            applyFeed();
            measureShots();
            readyRumble();

            addTelemetry();
        }

        stopDrive();
        flywheel1.setVelocity(0);
        flywheel2.setVelocity(0);
        intake.setPower(0);
        transfer.setPower(0);
    }

    // ===================== TUNER BUTTONS =====================

    private void buttons() {
        if (pressed(g1.dpad_right, g1Prev.dpad_right)) {
            selected = Param.values()[(selected.ordinal() + 1) % Param.values().length];
        }
        if (pressed(g1.dpad_left, g1Prev.dpad_left)) {
            int n = Param.values().length;
            selected = Param.values()[(selected.ordinal() + n - 1) % n];
        }
        if (pressed(g1.dpad_up, g1Prev.dpad_up)) {
            change(+step());
        }
        if (pressed(g1.dpad_down, g1Prev.dpad_down)) {
            change(-step());
        }
        if (pressed(g1.right_bumper, g1Prev.right_bumper)) {
            stepScale[selected.ordinal()] = Math.min(100, stepScale[selected.ordinal()] * 10);
        }
        if (pressed(g1.left_bumper, g1Prev.left_bumper)) {
            stepScale[selected.ordinal()] = Math.max(0.001, stepScale[selected.ordinal()] / 10);
        }
        if (pressed(g1.x, g1Prev.x)) {
            flywheelOn = !flywheelOn;
            gamepad1.rumbleBlips(flywheelOn ? 2 : 1);
        }
        if (pressed(g1.b, g1Prev.b)) {
            stepTest = !stepTest;
            stepHigh = true;
            stepTimer.reset();
            gamepad1.rumbleBlips(stepTest ? 2 : 1);
        }
        if (pressed(g1.y, g1Prev.y)) {
            lastDrop = Double.NaN;
            lastRecoveryMs = Double.NaN;
            shots = 0;
            gamepad1.rumbleBlips(1);
        }
        if (pressed(g1.back, g1Prev.back)) {
            FLYWHEEL_P = startP;
            FLYWHEEL_I = startI;
            FLYWHEEL_D = startD;
            FLYWHEEL_F = startF;
            FLYWHEEL_VELOCITY = startVelocity;
            gamepad1.rumble(300);
        }
    }

    private double step() {
        return BASE_STEP[selected.ordinal()] * stepScale[selected.ordinal()];
    }

    private void change(double delta) {
        switch (selected) {
            case P:
                FLYWHEEL_P = round(Math.max(0, FLYWHEEL_P + delta));
                break;
            case D:
                FLYWHEEL_D = round(Math.max(0, FLYWHEEL_D + delta));
                break;
            case F:
                FLYWHEEL_F = round(Math.max(0, FLYWHEEL_F + delta));
                break;
            case VELOCITY:
                FLYWHEEL_VELOCITY = round(Math.max(MIN_TUNE_VELOCITY,
                        Math.min(MAX_VELOCITY, FLYWHEEL_VELOCITY + delta)));
                break;
        }
    }

    private static double round(double v) {
        return Math.round(v * 10000.0) / 10000.0;
    }

    // ===================== FLYWHEEL =====================

    private void initFlywheel() {
        flywheel1 = hardwareMap.get(DcMotorEx.class, FLYWHEEL1_NAME);
        flywheel2 = hardwareMap.get(DcMotorEx.class, FLYWHEEL2_NAME);
        flywheel1.setDirection(FLYWHEEL1_REVERSED ? DcMotorSimple.Direction.REVERSE : DcMotorSimple.Direction.FORWARD);
        flywheel2.setDirection(FLYWHEEL2_REVERSED ? DcMotorSimple.Direction.REVERSE : DcMotorSimple.Direction.FORWARD);
        for (DcMotorEx m : new DcMotorEx[]{flywheel1, flywheel2}) {
            m.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);
            m.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
            m.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        }
        applyGains();
    }

    /** Push the PIDF values to flywheel2 only (only when they've changed). */
    private void applyGains() {
        if (FLYWHEEL_P != appliedP || FLYWHEEL_I != appliedI
                || FLYWHEEL_D != appliedD || FLYWHEEL_F != appliedF) {
            flywheel2.setPIDFCoefficients(DcMotor.RunMode.RUN_USING_ENCODER,
                    new PIDFCoefficients(FLYWHEEL_P, FLYWHEEL_I, FLYWHEEL_D, FLYWHEEL_F));
            appliedP = FLYWHEEL_P;
            appliedI = FLYWHEEL_I;
            appliedD = FLYWHEEL_D;
            appliedF = FLYWHEEL_F;
        }
    }

    private double commandedVelocity() {
        if (!flywheelOn) return 0;
        double base = Math.max(MIN_TUNE_VELOCITY, Math.min(MAX_VELOCITY, FLYWHEEL_VELOCITY));
        if (stepTest) {
            if (stepTimer.milliseconds() >= STEP_TEST_PERIOD_MS) {
                stepHigh = !stepHigh;
                stepTimer.reset();
            }
            return stepHigh ? base : Math.max(MIN_TUNE_VELOCITY, base - STEP_TEST_DELTA);
        }
        return base;
    }

    private void applyVelocity() {
        targetVelocity = commandedVelocity();
        flywheel1.setVelocity(targetVelocity);   // same target, default PIDF
        flywheel2.setVelocity(targetVelocity);   // same target, tuned PIDF
    }

    private boolean flywheelReady() {
        return flywheelOn && Math.abs(targetVelocity - flywheel2.getVelocity()) <= READY_TOLERANCE;
    }

    private void readyRumble() {
        boolean ready = flywheelReady();
        if (ready && !wasReady && !stepTest) {
            gamepad1.rumbleBlips(2);
        }
        wasReady = ready;
    }

    /** Shot = velocity dips SHOT_DROP_TPS below target, then recovers to within READY_TOLERANCE. */
    private void measureShots() {
        if (stepTest || !flywheelOn) {
            inDip = false;
            return;
        }
        double v = flywheel2.getVelocity();   // shots measured on flywheel2
        if (!inDip) {
            if (v < targetVelocity - SHOT_DROP_TPS) {
                inDip = true;
                dipMin = v;
                shotTimer.reset();
            }
        } else {
            dipMin = Math.min(dipMin, v);
            if (Math.abs(v - targetVelocity) <= READY_TOLERANCE) {
                inDip = false;
                shots++;
                lastDrop = targetVelocity - dipMin;
                lastRecoveryMs = shotTimer.milliseconds();
            } else if (shotTimer.milliseconds() > 3000) {
                inDip = false;
            }
        }
    }

    // ===================== INTAKE + TRANSFER =====================

    private void initIntakeTransfer() {
        intake   = hardwareMap.get(DcMotor.class, INTAKE_NAME);
        transfer = hardwareMap.get(DcMotor.class, TRANSFER_NAME);
        intake.setDirection(DcMotorSimple.Direction.REVERSE);
        transfer.setDirection(DcMotorSimple.Direction.REVERSE);
        intake.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);
        transfer.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);
        intake.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        transfer.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
    }

    /** Always on; LT held = run backward to unjam. */
    private void applyFeed() {
        boolean unjam = g1.left_trigger > TRIGGER_THRESHOLD;
        intake.setPower(unjam ? -INTAKE_POWER : INTAKE_POWER);
        transfer.setPower(unjam ? -TRANSFER_POWER : TRANSFER_POWER);
    }

    // ===================== TELEMETRY =====================

    private void addTelemetry() {
        double v  = flywheel2.getVelocity();
        double v1 = flywheel1.getVelocity();

        dash.addData("Distance to hive (in)", "%.1f  (%s cell)", distance, hiveTopHalf ? "TOP" : "BOTTOM");
        dash.addData("Pose (x, y, heading)", "%.1f, %.1f, %.1f", robotX, robotY, robotHeading);
        dash.addData("Pinpoint status", pinpoint.getDeviceStatus());

        dash.addLine();
        dash.addData(">> Editing", "%s   (step %s)", selected, fmt(step()));
        dash.addData(mark(Param.P) + "P", fmt(FLYWHEEL_P));
        dash.addData(mark(Param.D) + "D", fmt(FLYWHEEL_D));
        dash.addData(mark(Param.F) + "F", fmt(FLYWHEEL_F));
        dash.addData(mark(Param.VELOCITY) + "Velocity (tps)", fmt(FLYWHEEL_VELOCITY));
        dash.addData("   I (Dashboard only)", fmt(FLYWHEEL_I));

        dash.addLine();
        dash.addData("Flywheel", !flywheelOn ? "OFF" : (stepTest ? "STEP TEST" : (flywheelReady() ? "READY" : "spinning up")));
        dash.addData("Flywheel 1 / 2", "%.0f / %.0f  (target %.0f)", v1, v, targetVelocity);
        dash.addData("Feed", g1.left_trigger > TRIGGER_THRESHOLD ? "REVERSE (unjam)" : "intake + transfer ON");
        dash.addData("Shots measured", shots);
        dash.addData("Last shot drop (tps)", Double.isNaN(lastDrop) ? "-" : String.format(Locale.US, "%.0f", lastDrop));
        dash.addData("Last recovery (ms)", Double.isNaN(lastRecoveryMs) ? "-" : String.format(Locale.US, "%.0f", lastRecoveryMs));

        // Graphable in Dashboard
        dash.addData("target", targetVelocity);
        dash.addData("velocity2", v);
        dash.addData("error2", targetVelocity - v);
        dash.addData("velocity1 (not tuned)", v1);
        dash.addData("distance", distance);

        dash.addLine();
        dash.addLine(String.format(Locale.US,
                "Record: distance = %.1f in -> flywheel = %s tps", distance, fmt(FLYWHEEL_VELOCITY)));
        dash.addLine(String.format(Locale.US,
                "Save: FLYWHEEL_P = %s; FLYWHEEL_D = %s; FLYWHEEL_F = %s;",
                fmt(FLYWHEEL_P), fmt(FLYWHEEL_D), fmt(FLYWHEEL_F)));
        dash.addLine();
        dash.addLine("L stick drive | R stick turn | RT slow | A relocalize (top-right)");
        dash.addLine("D-pad L/R pick | D-pad U/D change | RB/LB step x10 / /10");
        dash.addLine("X flywheel | B step test | Y reset shot stats | BACK undo all | LT unjam");
        dash.update();
    }

    private String mark(Param p) {
        return p == selected ? "> " : "   ";
    }

    private static String fmt(double v) {
        String s = String.format(Locale.US, "%.4f", v);
        s = s.replaceAll("0+$", "");
        return s.endsWith(".") ? s + "0" : s;
    }

    private static boolean pressed(boolean now, boolean before) {
        return now && !before;
    }

    // ===================== PINPOINT / DISTANCE =====================

    private void initPinpoint() {
        pinpoint = hardwareMap.get(GoBildaPinpointDriver.class, "pinpoint");
        pinpoint.setOffsets(X_POD_OFFSET, Y_POD_OFFSET, DistanceUnit.INCH);
        pinpoint.setEncoderResolution(GoBildaPinpointDriver.GoBildaOdometryPods.goBILDA_4_BAR_POD);
        pinpoint.setEncoderDirections(
                GoBildaPinpointDriver.EncoderDirection.FORWARD,
                GoBildaPinpointDriver.EncoderDirection.FORWARD);
        pinpoint.resetPosAndIMU();   // keep the robot still during init!
        relocalizeCorner();
    }

    /** Snap the Pinpoint's pose to the known top-right corner pose. */
    private void relocalizeCorner() {
        double cornerX = FIELD_SIZE - ROBOT_WIDTH / 2.0;
        double cornerY = FIELD_SIZE - ROBOT_LENGTH / 2.0;
        pinpoint.setPosition(new Pose2D(
                DistanceUnit.INCH, cornerX, cornerY,
                AngleUnit.DEGREES, CORNER_HEADING));
    }

    private void updateDistance() {
        Pose2D pose = pinpoint.getPosition();
        robotX = pose.getX(DistanceUnit.INCH);
        robotY = pose.getY(DistanceUnit.INCH);
        robotHeading = pose.getHeading(AngleUnit.DEGREES);

        hiveTopHalf = robotY > FIELD_SIZE / 2.0;
        double hiveX = hiveTopHalf ? BLUE_HIVE_TOP_X : BLUE_HIVE_BOTTOM_X;
        double hiveY = hiveTopHalf ? BLUE_HIVE_TOP_Y : BLUE_HIVE_BOTTOM_Y;
        distance = Math.hypot(hiveX - robotX, hiveY - robotY);
    }

    // ===================== DRIVE =====================

    private void initDrive() {
        frontLeft  = hardwareMap.get(DcMotor.class, "fl");
        frontRight = hardwareMap.get(DcMotor.class, "fr");
        backLeft   = hardwareMap.get(DcMotor.class, "bl");
        backRight  = hardwareMap.get(DcMotor.class, "br");

        frontLeft.setDirection(DcMotorSimple.Direction.REVERSE);
        backLeft.setDirection(DcMotorSimple.Direction.REVERSE);

        for (DcMotor m : new DcMotor[]{frontLeft, frontRight, backLeft, backRight}) {
            m.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
            m.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        }
    }

    private void drive() {
        double driveIn = -g1.left_stick_y;
        double strafe  =  g1.left_stick_x;
        double turn    =  g1.right_stick_x;
        double speed   = g1.right_trigger > TRIGGER_THRESHOLD ? SLOW_DRIVE_SPEED : 1.0;

        double fl = driveIn + strafe + turn;
        double fr = driveIn - strafe - turn;
        double bl = driveIn - strafe + turn;
        double br = driveIn + strafe - turn;

        double max = Math.max(1.0, Math.max(Math.max(Math.abs(fl), Math.abs(fr)),
                Math.max(Math.abs(bl), Math.abs(br))));
        frontLeft.setPower(fl / max * speed);
        frontRight.setPower(fr / max * speed);
        backLeft.setPower(bl / max * speed);
        backRight.setPower(br / max * speed);
    }

    private void stopDrive() {
        frontLeft.setPower(0);
        frontRight.setPower(0);
        backLeft.setPower(0);
        backRight.setPower(0);
    }
}