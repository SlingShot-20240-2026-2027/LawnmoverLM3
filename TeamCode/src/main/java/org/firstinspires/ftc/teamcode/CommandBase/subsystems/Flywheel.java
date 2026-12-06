package org.firstinspires.ftc.teamcode.CommandBase.subsystems;

import static org.firstinspires.ftc.teamcode.globals.RobotConstants.D;
import static org.firstinspires.ftc.teamcode.globals.RobotConstants.F;
import static org.firstinspires.ftc.teamcode.globals.RobotConstants.FLYWHEEL_MAX_VELOCITY;
import static org.firstinspires.ftc.teamcode.globals.RobotConstants.FLYWHEEL_MIN_VELOCITY;
import static org.firstinspires.ftc.teamcode.globals.RobotConstants.FLYWHEEL_TRIM_STEP;
import static org.firstinspires.ftc.teamcode.globals.RobotConstants.FLYWHEEL_VEL_INTERCEPT;
import static org.firstinspires.ftc.teamcode.globals.RobotConstants.FLYWHEEL_VEL_SLOPE;
import static org.firstinspires.ftc.teamcode.globals.RobotConstants.I;
import static org.firstinspires.ftc.teamcode.globals.RobotConstants.P;
import static org.firstinspires.ftc.teamcode.globals.RobotConstants.SHOOTER_VELOCITY;

import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.PIDFCoefficients;
import com.qualcomm.robotcore.util.Range;

import org.firstinspires.ftc.teamcode.globals.RobotHardware;

/*
 * Flywheel velocity from distance (distance comes from the Localizer).
 * Regression fit to 8 measured shots (38 - 93 in):
 *   velocity (tps) = FLYWHEEL_VEL_INTERCEPT + FLYWHEEL_VEL_SLOPE * distance
 * Before the robot is localized it uses SHOOTER_VELOCITY.
 */
public class Flywheel implements Subsystem {

    public enum State { RUN, STOP }

    private final DcMotorEx f1, f2;
    private final Localizer localizer;

    private State state = State.RUN;

    private double trim = 0;

    public Flywheel(RobotHardware robotHardware, Localizer localizer) {
        this.f1 = robotHardware.f1;
        this.f2 = robotHardware.f2;
        this.localizer = localizer;
    }

    @Override
    public void init() {
        // Only flywheel 2 gets velocity mode + PIDF.
        // (Putting both in velocity mode made one run at full power - its encoder reads ~0.)
        f2.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
        f2.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        f2.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);
        f2.setPIDFCoefficients(DcMotor.RunMode.RUN_USING_ENCODER, new PIDFCoefficients(P, I, D, F));
    }

    @Override
    public void update() {
        double target = 0;
        switch (state) {
            case RUN:
                double base = localizer.isLocalized()
                        ? FLYWHEEL_VEL_INTERCEPT + FLYWHEEL_VEL_SLOPE * localizer.getAimDistance()
                        : SHOOTER_VELOCITY;
                target = Range.clip(base + trim, FLYWHEEL_MIN_VELOCITY, FLYWHEEL_MAX_VELOCITY);
                break;
            case STOP:
                target = 0;
                break;
        }
        f1.setVelocity(target);
        f2.setVelocity(target);
    }

    public void run()  { state = State.RUN; }
    public void stop() { state = State.STOP; }

    public void trimUp()   { trim += FLYWHEEL_TRIM_STEP; }
    public void trimDown() { trim -= FLYWHEEL_TRIM_STEP; }

    public State getState() { return state; }
    public double getVelocity1() { return f1.getVelocity(); }
    public double getVelocity2() { return f2.getVelocity(); }
}