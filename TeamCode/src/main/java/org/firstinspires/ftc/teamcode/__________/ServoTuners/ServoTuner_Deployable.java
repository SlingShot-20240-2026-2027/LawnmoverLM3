package org.firstinspires.ftc.teamcode.__________.ServoTuners;

import com.qualcomm.robotcore.eventloop.opmode.Disabled;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.Servo;

@TeleOp(name = "Servo Tuner_Deployable")
public class ServoTuner_Deployable extends OpMode {

    private static final double[] STEPS = {0.001, 0.005, 0.01, 0.05, 0.1};

    private Servo gate;

    private double pos1 = 0.5;
    private double pos2 = 0.5;
    private int stepIndex = 2; // starts at 0.01

    private boolean lastUp, lastDown, lastLeft, lastRight, lastLB, lastRB;

    @Override
    public void init() {
        gate = hardwareMap.get(Servo.class, "deployable");

        gate.setPosition(pos1);
    }

    @Override
    public void loop() {
        boolean up = gamepad1.dpad_up;
        boolean down = gamepad1.dpad_down;
        boolean left = gamepad1.dpad_left;
        boolean right = gamepad1.dpad_right;
        boolean lb = gamepad1.left_bumper;
        boolean rb = gamepad1.right_bumper;

        // Bumpers change step size
        if (rb && !lastRB) stepIndex = Math.min(stepIndex + 1, STEPS.length - 1);
        if (lb && !lastLB) stepIndex = Math.max(stepIndex - 1, 0);

        double step = STEPS[stepIndex];

        // Servo 1: d-pad up/down
        if (up && !lastUp) pos1 += step;
        if (down && !lastDown) pos1 -= step;

        // Servo 2: d-pad right/left
        if (right && !lastRight) pos2 += step;
        if (left && !lastLeft) pos2 -= step;

        pos1 = clamp(pos1);
        pos2 = clamp(pos2);

        gate.setPosition(pos1);

        lastUp = up;
        lastDown = down;
        lastLeft = left;
        lastRight = right;
        lastLB = lb;
        lastRB = rb;

        telemetry.addData("Step size", step);
        telemetry.addData("Servo ", "%.3f", pos1);
        telemetry.update();
    }

    private double clamp(double v) {
        return Math.max(0.0, Math.min(1.0, v));
    }
}