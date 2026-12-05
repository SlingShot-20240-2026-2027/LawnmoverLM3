package org.firstinspires.ftc.teamcode.__________.ShooterTests;

import static org.firstinspires.ftc.teamcode.globals.RobotConstants.IN_POWER;
import static org.firstinspires.ftc.teamcode.globals.RobotConstants.OUT_POWER;

import com.acmerobotics.dashboard.FtcDashboard;
import com.acmerobotics.dashboard.config.Config;
import com.acmerobotics.dashboard.telemetry.MultipleTelemetry;
import com.qualcomm.robotcore.eventloop.opmode.Disabled;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.Gamepad;
import com.qualcomm.robotcore.hardware.PIDFCoefficients;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.robotcore.external.Telemetry;
import org.firstinspires.ftc.teamcode.CommandBase.subsystems.Gate;
import org.firstinspires.ftc.teamcode.CommandBase.subsystems.Intake;
import org.firstinspires.ftc.teamcode.CommandBase.subsystems.Subsystem;
import org.firstinspires.ftc.teamcode.globals.BulkCache;
import org.firstinspires.ftc.teamcode.globals.RobotConstants;
import org.firstinspires.ftc.teamcode.globals.RobotHardware;

import java.util.Locale;

@Disabled
@Config
@TeleOp(name = "ShooterTuner", group = "TeleOp")
public class ShooterTuner extends LinearOpMode {

    public static double TRIGGER_THRESHOLD = 0.3;
    public static double STEP_TEST_DELTA = 300;
    public static long STEP_TEST_PERIOD_MS = 1500;
    public static double SHOT_DROP_TPS = 40;
    public static double MAX_VELOCITY = 1500;
    public static double DEFAULT_VELOCITY = 855;
    public static double MIN_TUNE_VELOCITY = 150;

    // Working values, start from RobotConstants. Edit them here (D-pad or Dashboard),
    // then copy the final numbers into RobotConstants (see the "Save to RobotConstants" line).
    public static double FLYWHEEL_P = RobotConstants.P;
    public static double FLYWHEEL_I = RobotConstants.I;
    public static double FLYWHEEL_D = RobotConstants.D;
    public static double FLYWHEEL_F = RobotConstants.F;
    public static double FLYWHEEL_VELOCITY = RobotConstants.SHOOTER_VELOCITY;
    public static double FLYWHEEL_READY_TOLERANCE = 30;

    private enum Param {P, D, F, VELOCITY}

    private static final double[] BASE_STEP = {0.5, 0.1, 0.5, 25};

    private BulkCache bulkCache;
    private RobotHardware robot;
    private DcMotorEx f1, f2;
    private Intake intake;
    private Gate gate;
    private Subsystem[] subsystems;
    private Telemetry dash;

    private final Gamepad g1 = new Gamepad();
    private final Gamepad g1Prev = new Gamepad();
    private final ElapsedTime stepTimer = new ElapsedTime();
    private final ElapsedTime shotTimer = new ElapsedTime();

    private Param selected = Param.F;
    private final double[] stepScale = {1, 1, 1, 1};
    private boolean flywheelOn = true;
    private boolean stepTest = false;
    private boolean stepHigh = true;
    private boolean wasReady = false;

    private boolean shooterOn = false;
    private double targetVelocity = 0;

    private double appliedP = Double.NaN, appliedI = Double.NaN, appliedD = Double.NaN, appliedF = Double.NaN;
    private double appliedVelocity = Double.NaN;

    private boolean inDip = false;
    private double dipMin = 0;
    private double lastDrop = Double.NaN;
    private double lastRecoveryMs = Double.NaN;
    private int shots = 0;

    private double startP, startI, startD, startF, startVelocity;

    @Override
    public void runOpMode() {
        dash = new MultipleTelemetry(telemetry, FtcDashboard.getInstance().getTelemetry());

        bulkCache = new BulkCache(hardwareMap);
        robot = RobotHardware.getInstance(this);

        f1 = robot.f1;
        f2 = robot.f2;
        // Only flywheel 2 gets velocity mode + PIDF (same as the Flywheel subsystem).
        f2.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
        f2.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        f2.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);
        refreshPIDF();

        intake = new Intake(robot);
        gate = new Gate(robot);
        subsystems = new Subsystem[]{intake, gate};
        for (Subsystem s : subsystems) s.init();

        startP = FLYWHEEL_P;
        startI = FLYWHEEL_I;
        startD = FLYWHEEL_D;
        startF = FLYWHEEL_F;
        if (FLYWHEEL_VELOCITY < MIN_TUNE_VELOCITY) {
            FLYWHEEL_VELOCITY = DEFAULT_VELOCITY;
        }
        startVelocity = FLYWHEEL_VELOCITY;

        gate.close();
        gate.update();

        dash.addLine("ShooterTuner ready. Intake, transfer and flywheel start at PLAY.");
        dash.addLine("Keep hands clear of the intake.");
        dash.update();

        waitForStart();
        if (isStopRequested()) return;

        stepTimer.reset();

        while (opModeIsActive()) {
            bulkCache.clearCache();

            // Catching Exception works on both old SDKs (copy throws RobotCoreException)
            // and new SDKs (copy throws nothing).
            try {
                g1Prev.copy(g1);
                g1.copy(gamepad1);
            } catch (Exception ignored) {
            }

            buttons();
            applyGains();
            applyVelocity();

            applyFeed();
            for (Subsystem s : subsystems) s.update();
            measureShots();
            readyRumble();
            addTelemetry();
        }

        stopShooter();
        intake.idle();
        robot.transfer.setPower(0);
        gate.close();
        for (Subsystem s : subsystems) s.update();
    }

    // ---------------- direct flywheel control (replaces the old Shooter class) ----------------

    private void refreshPIDF() {
        f2.setPIDFCoefficients(DcMotor.RunMode.RUN_USING_ENCODER,
                new PIDFCoefficients(FLYWHEEL_P, FLYWHEEL_I, FLYWHEEL_D, FLYWHEEL_F));
    }

    private void spinShooter(double velocity) {
        shooterOn = true;
        targetVelocity = velocity;
        f1.setVelocity(velocity);
        f2.setVelocity(velocity);
    }

    private void stopShooter() {
        shooterOn = false;
        targetVelocity = 0;
        f1.setVelocity(0);
        f2.setVelocity(0);
    }

    // ------------------------------------------------------------------------------------------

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

    private void applyGains() {
        if (FLYWHEEL_P != appliedP || FLYWHEEL_I != appliedI
                || FLYWHEEL_D != appliedD || FLYWHEEL_F != appliedF) {
            refreshPIDF();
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
        double velocity = commandedVelocity();
        if (velocity != appliedVelocity) {
            if (velocity <= 0) {
                stopShooter();
            } else {
                boolean wasOff = !shooterOn;
                spinShooter(velocity);
                if (wasOff) {
                    // Make sure the current gains are on the motor after it starts.
                    refreshPIDF();
                    appliedP = FLYWHEEL_P;
                    appliedI = FLYWHEEL_I;
                    appliedD = FLYWHEEL_D;
                    appliedF = FLYWHEEL_F;
                }
            }
            appliedVelocity = velocity;
        }
    }

    private void applyFeed() {
        if (g1.left_trigger > TRIGGER_THRESHOLD) {
            intake.out();
            robot.transfer.setPower(OUT_POWER);
            gate.close();
            return;
        }
        intake.in();
        robot.transfer.setPower(IN_POWER);
        if (g1.right_trigger > TRIGGER_THRESHOLD) gate.open();
        else gate.close();
    }

    private void measureShots() {
        if (stepTest || !shooterOn) {
            inDip = false;
            return;
        }
        double target = targetVelocity;
        double v2 = f2.getVelocity(); // only flywheel 2 is being tuned
        if (!inDip) {
            if (gate.getState() == Gate.State.OPEN && v2 < target - SHOT_DROP_TPS) {
                inDip = true;
                dipMin = v2;
                shotTimer.reset();
            }
        } else {
            dipMin = Math.min(dipMin, v2);
            if (Math.abs(v2 - target) <= FLYWHEEL_READY_TOLERANCE) {
                inDip = false;
                shots++;
                lastDrop = target - dipMin;
                lastRecoveryMs = shotTimer.milliseconds();
            } else if (shotTimer.milliseconds() > 3000) {
                inDip = false;
            }
        }
    }

    // "Ready" based on flywheel 2 only, since that's the one being tuned.
    private boolean flywheel2Ready() {
        return shooterOn
                && Math.abs(targetVelocity - f2.getVelocity()) <= FLYWHEEL_READY_TOLERANCE;
    }

    private void readyRumble() {
        boolean ready = flywheel2Ready();
        if (ready && !wasReady && !stepTest) {
            gamepad1.rumbleBlips(2);
        }
        wasReady = ready;
    }

    private void addTelemetry() {
        double v1 = f1.getVelocity();
        double v2 = f2.getVelocity();
        double target = targetVelocity;
        dash.addData("target", target);
        dash.addData("velocity2", v2);
        dash.addData("error2", target - v2);
        dash.addData("velocity1 (not tuned)", v1);

        dash.addLine();
        dash.addData(">> Editing", "%s   (step %s)", selected, fmt(step()));
        dash.addData(mark(Param.P) + "P", fmt(FLYWHEEL_P));
        dash.addData(mark(Param.D) + "D", fmt(FLYWHEEL_D));
        dash.addData(mark(Param.F) + "F", fmt(FLYWHEEL_F));
        dash.addData(mark(Param.VELOCITY) + "Velocity (tps)", fmt(FLYWHEEL_VELOCITY));
        dash.addData("   I (Dashboard only)", fmt(FLYWHEEL_I));

        dash.addLine();
        dash.addData("Flywheel", !flywheelOn ? "OFF" : (stepTest ? "STEP TEST" : (flywheel2Ready() ? "READY" : "spinning up")));
        dash.addData("Flywheel 1 / 2", "%.0f / %.0f  (target %.0f)", v1, v2, target);
        dash.addData("Gate", gate.getState());
        dash.addData("Feed", g1.left_trigger > TRIGGER_THRESHOLD ? "REVERSE (unjam)" : "intake + transfer ON");
        dash.addData("Shots measured", shots);
        dash.addData("Last shot drop (tps)", Double.isNaN(lastDrop) ? "-" : String.format(Locale.US, "%.0f", lastDrop));
        dash.addData("Last recovery (ms)", Double.isNaN(lastRecoveryMs) ? "-" : String.format(Locale.US, "%.0f", lastRecoveryMs));

        dash.addLine();
        dash.addLine("D-pad L/R pick | D-pad U/D change | RB/LB step x10 / /10");
        dash.addLine("X flywheel | B step test | RT shoot | LT unjam | Y reset shot stats | BACK undo all");
        dash.addLine(String.format(Locale.US,
                "Save to RobotConstants: P = %s; D = %s; F = %s; SHOOTER_VELOCITY = %s;",
                fmt(FLYWHEEL_P), fmt(FLYWHEEL_D), fmt(FLYWHEEL_F), fmt(FLYWHEEL_VELOCITY)));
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
}