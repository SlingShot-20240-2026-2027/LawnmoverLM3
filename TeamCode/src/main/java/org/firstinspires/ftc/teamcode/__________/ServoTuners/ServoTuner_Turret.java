package org.firstinspires.ftc.teamcode.__________.ServoTuners;

import com.qualcomm.robotcore.eventloop.opmode.Disabled;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.util.Range;

/*
 * Simple 3-Servo Tuner (all servos in standard position mode, moving in sync)
 *
 * Controls (gamepad1):
 *   DPAD UP     -> increase position by current step
 *   DPAD DOWN   -> decrease position by current step
 *   RIGHT BUMPER-> next (larger) step size
 *   LEFT BUMPER -> previous (smaller) step size
 *   A           -> jump to center (0.5)
 *
 * Change the names below to match your Robot Configuration.
 */
@Disabled
@TeleOp(name = "Servo Tuner", group = "Tuning")
public class ServoTuner_Turret extends LinearOpMode {

    // ---- Hardware config names ----
    private static final String SERVO_1_NAME = "1";
    private static final String SERVO_2_NAME = "2";
    private static final String SERVO_3_NAME = "3";

    // ---- Step sizes to cycle through ----
    private static final double[] STEP_SIZES = {0.001, 0.005, 0.01, 0.05, 0.1};

    // ---- Starting position ----
    private static final double START_POSITION = 0.5;

    @Override
    public void runOpMode() {
        Servo servo1 = hardwareMap.get(Servo.class, SERVO_1_NAME);
        Servo servo2 = hardwareMap.get(Servo.class, SERVO_2_NAME);
        Servo servo3 = hardwareMap.get(Servo.class, SERVO_3_NAME);

        // If one servo is mounted mirrored, uncomment and set its direction:
        // servo2.setDirection(Servo.Direction.REVERSE);

        double position = START_POSITION;
        int stepIndex = 2; // start at 0.01

        // Previous button states for edge detection (one press = one action)
        boolean prevUp = false, prevDown = false;
        boolean prevRB = false, prevLB = false, prevA = false;

        telemetry.addLine("Servo Tuner ready. Press START.");
        telemetry.addData("Start Position", "%.3f", position);
        telemetry.update();

        waitForStart();

        // Move to starting position once started
        servo1.setPosition(position);
        servo2.setPosition(position);
        servo3.setPosition(position);

        while (opModeIsActive()) {
            boolean up   = gamepad1.dpad_up;
            boolean down = gamepad1.dpad_down;
            boolean rb   = gamepad1.right_bumper;
            boolean lb   = gamepad1.left_bumper;
            boolean a    = gamepad1.a;

            // Change step size
            if (rb && !prevRB) {
                stepIndex = Math.min(stepIndex + 1, STEP_SIZES.length - 1);
            }
            if (lb && !prevLB) {
                stepIndex = Math.max(stepIndex - 1, 0);
            }

            double step = STEP_SIZES[stepIndex];

            // Change position
            if (up && !prevUp) {
                position += step;
            }
            if (down && !prevDown) {
                position -= step;
            }
            if (a && !prevA) {
                position = 0.5;
            }

            position = Range.clip(position, 0.0, 1.0);

            // All three servos move together
            servo1.setPosition(position);
            servo2.setPosition(position);
            servo3.setPosition(position);

            // Save button states
            prevUp = up;
            prevDown = down;
            prevRB = rb;
            prevLB = lb;
            prevA = a;

            // Telemetry
            telemetry.addData("Step Size", "%.3f", step);
            telemetry.addData("Position", "%.3f", position);
            telemetry.addLine();
            telemetry.addLine("DPAD UP/DOWN: move | RB/LB: step size | A: center");
            telemetry.update();
        }
    }
}