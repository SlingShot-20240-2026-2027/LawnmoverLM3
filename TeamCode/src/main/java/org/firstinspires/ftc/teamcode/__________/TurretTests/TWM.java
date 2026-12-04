package org.firstinspires.ftc.teamcode.__________.TurretTests; // <-- change to match the folder this file is in

import com.acmerobotics.dashboard.FtcDashboard;
import com.acmerobotics.dashboard.config.Config;
import com.acmerobotics.dashboard.telemetry.MultipleTelemetry;
import com.qualcomm.hardware.gobilda.GoBildaPinpointDriver;
import com.qualcomm.robotcore.eventloop.opmode.Disabled;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.util.Range;

import org.firstinspires.ftc.robotcore.external.Telemetry;
import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
import org.firstinspires.ftc.robotcore.external.navigation.Pose2D;

/*
 * Mecanum drive + goBILDA Pinpoint odometry + auto-aiming turret (BLUE alliance).
 *
 * FIELD FRAME (inches): (0,0) = bottom-left corner, (141.5,141.5) = top-right.
 *   +X right, +Y up, heading 0 = facing +X, CCW positive.
 *
 * TURRET MATH (from the whiteboard):
 *   theta        = atan2(yT - yR, xT - xR)   field angle from robot to target
 *   thetaTurret  = theta - thetaRobot        angle the turret must turn, relative to robot front
 *   servo pos    = CENTER - thetaTurret * |CENTER - BACK| / 180
 *   (0.52 = forward, 0.15 = backward via the LEFT; positive thetaTurret = turn LEFT / CCW)
 *   Servos are limited to 0.04 - 0.62, so the turret reaches ~48 deg right and ~233 deg left.
 *
 * RELOCALIZE (A): bottom-right corner. Robot's BACK against the bottom wall, RIGHT side
 *   against the right wall, facing up the field (heading 90).
 *
 * CONTROLS (gamepad1)
 *   Left stick   drive / strafe      Right stick X   turn
 *   RB (hold)    slow drive          A               relocalize in corner
 *   B (hold)     turret straight forward (TURRET_CENTER_POS) - use for checking alignment
 *
 * The turret does NOT move (not even B) until A has been pressed once.
 */
@Disabled
@Config
@TeleOp(name = "TWM", group = "TeleOp")
public class TWM extends LinearOpMode {

    // ===================== FIELD / PINPOINT (inches) =====================
    public static double FIELD_SIZE = 144;

    public static double ROBOT_LENGTH = 18.0;   // front-to-back
    public static double ROBOT_WIDTH  = 18.0;   // side-to-side

    // Bottom-right corner pose: back on bottom wall, right side on right wall, facing +Y
    public static double CORNER_HEADING = 90.0;  // degrees

    // Blue hive cells - estimated from the field picture, measure to confirm
    public static double BLUE_HIVE_TOP_X    = 87.5;
    public static double BLUE_HIVE_TOP_Y    = 84.25;
    public static double BLUE_HIVE_BOTTOM_X = 87.5;   // matched to the measured top X
    public static double BLUE_HIVE_BOTTOM_Y = 57.25;

    public static double X_POD_OFFSET = 2.014597644956093;
    public static double Y_POD_OFFSET = -5.210694440706509;

    public static double SLOW_DRIVE_SPEED = 0.6;

    // ===================== TURRET =====================
    // Measured servo positions:
    //   TURRET_CENTER_POS = turret facing straight ahead
    //   TURRET_BACK_POS   = turret facing straight backward, reached by turning LEFT
    // Position goes UP when the turret turns right, DOWN when it turns left.
    public static double TURRET_CENTER_POS = 0.52;
    public static double TURRET_BACK_POS   = 0.15;

    // Servo position limits - the servos are never sent anything outside this range
    public static double SERVO_MIN_POS = 0.04;   // furthest LEFT
    public static double SERVO_MAX_POS = 0.62;   // furthest RIGHT

    // true if that servo is mounted mirrored (facing servo 1), so it must spin the opposite way.
    // A mirrored servo gets (1 - pos), so its straight-ahead position is 1 - 0.52 = 0.48.
    public static boolean SERVO2_MIRRORED = false;
    public static boolean SERVO3_MIRRORED = false;

    // Where the turret pivot sits relative to the robot's center (inches).
    // Leave at 0 if the turret is in the middle of the robot.
    public static double TURRET_OFFSET_FORWARD = 0.0;
    public static double TURRET_OFFSET_LEFT    = 0.0;

    // ===================== STATE =====================
    public double distance = 0.0;

    private DcMotor frontLeft, frontRight, backLeft, backRight;
    private Servo turretServo1, turretServo2, turretServo3;
    private GoBildaPinpointDriver pinpoint;
    private Telemetry dash;

    private double robotX, robotY, robotHeading;
    private double hiveX, hiveY;
    private boolean hiveTopHalf;

    private double targetFieldAngle;   // theta
    private double turretAngle;        // theta_turret (what we want)
    private double turretCommand;      // after limits
    private double servoPos;
    private boolean outOfRange;
    private boolean localized = false;   // turret stays still until A is pressed

    @Override
    public void runOpMode() {
        dash = new MultipleTelemetry(telemetry, FtcDashboard.getInstance().getTelemetry());

        initDrive();
        initTurret();
        initPinpoint();

        dash.addLine("Ready. Square the robot in the bottom-right corner and press A to relocalize.");
        dash.update();

        waitForStart();
        if (isStopRequested()) return;

        boolean lastA = false;

        while (opModeIsActive()) {
            pinpoint.update();

            if (gamepad1.a && !lastA) {
                relocalizeCorner();
                pinpoint.update();
                localized = true;
                gamepad1.rumble(200);
            }
            lastA = gamepad1.a;

            updatePoseAndTarget();

            // Turret does nothing until the robot has been localized with A
            if (localized) {
                if (gamepad1.b) {
                    setTurretServos(TURRET_CENTER_POS);   // straight forward
                } else {
                    aimTurret();
                }
            }

            drive();

            if (!localized) {
                dash.addLine("TURRET OFF - square up in the bottom-right corner and press A");
            }
            dash.addData("Distance to hive (in)", "%.1f  (%s cell)", distance, hiveTopHalf ? "TOP" : "BOTTOM");
            dash.addData("Aiming at (x, y)", "%.1f, %.1f  (%s)", hiveX, hiveY, hiveTopHalf ? "TOP" : "BOTTOM");
            dash.addData("Pose (x, y, heading)", "%.1f, %.1f, %.1f", robotX, robotY, robotHeading);
            dash.addData("Target field angle (theta)", "%.1f", targetFieldAngle);
            dash.addData("Turret angle wanted", "%.1f", turretAngle);
            dash.addData("Turret angle cmd", "%.1f%s", turretCommand, outOfRange ? "  ** OUT OF RANGE **" : "");
            dash.addData("Servo pos", "%.3f", servoPos);
            dash.addData("distance", distance);
            dash.addData("Pinpoint status", pinpoint.getDeviceStatus());
            dash.addLine("L stick drive | R stick turn | RB slow | A relocalize | B center turret");
            dash.update();
        }

        stopDrive();
    }

    // ===================== TURRET =====================

    private void initTurret() {
        turretServo1 = hardwareMap.get(Servo.class, "1");  // <-- match your config names
        turretServo2 = hardwareMap.get(Servo.class, "2");
        turretServo3 = hardwareMap.get(Servo.class, "3");
        // No setPosition here - the turret doesn't move until A is pressed
    }

    /** Whiteboard math: theta = atan2(dy, dx), thetaTurret = theta - thetaRobot. */
    private void aimTurret() {
        // Turret pivot position on the field (same as robot center if offsets are 0)
        double h = Math.toRadians(robotHeading);
        double turretX = robotX + TURRET_OFFSET_FORWARD * Math.cos(h) - TURRET_OFFSET_LEFT * Math.sin(h);
        double turretY = robotY + TURRET_OFFSET_FORWARD * Math.sin(h) + TURRET_OFFSET_LEFT * Math.cos(h);

        // theta = tan^-1((yT - yR) / (xT - xR))
        // atan2 is the same thing but gets the quadrant right when xT - xR is negative
        targetFieldAngle = Math.toDegrees(Math.atan2(hiveY - turretY, hiveX - turretX));

        // theta_turret = theta - theta_robot, wrapped to -180..180 so it takes the short way
        turretAngle = wrapDeg(targetFieldAngle - robotHeading);

        // Servo position change per turret degree (from the measured center and backward positions)
        double posPerDeg = Math.abs(TURRET_CENTER_POS - TURRET_BACK_POS) / 180.0;   // 0.37 / 180 = 0.00206

        // How far the turret can turn each way within the servo limits (+ = left, - = right)
        double max =  (TURRET_CENTER_POS - SERVO_MIN_POS) / posPerDeg;   // (0.52 - 0.04) / k = ~233 deg left
        double min = -(SERVO_MAX_POS - TURRET_CENTER_POS) / posPerDeg;   // (0.62 - 0.52) / k = ~48 deg right

        // The turret can go past 180 to the left, so a target behind-right can be reached
        // by going the long way around to the left (e.g. -150 right = +210 left).
        double angle = turretAngle;
        if (angle < min && angle + 360.0 <= max) angle += 360.0;
        else if (angle > max && angle - 360.0 >= min) angle -= 360.0;

        outOfRange = angle < min || angle > max;
        if (outOfRange) {
            // Can't reach it either way - park at whichever limit is closer to the target
            double toMin = Math.abs(wrapDeg(angle - min));
            double toMax = Math.abs(wrapDeg(angle - max));
            angle = toMin <= toMax ? min : max;
        }
        turretCommand = angle;

        // Angle -> servo position.
        // thetaTurret is + for LEFT, but the servo position goes UP for RIGHT, so subtract.
        double pos = TURRET_CENTER_POS - turretCommand * posPerDeg;
        setTurretServos(pos);
    }

    private void setTurretServos(double pos) {
        servoPos = Range.clip(pos, SERVO_MIN_POS, SERVO_MAX_POS);
        turretServo1.setPosition(servoPos);
        turretServo2.setPosition(SERVO2_MIRRORED ? 1.0 - servoPos : servoPos);
        turretServo3.setPosition(SERVO3_MIRRORED ? 1.0 - servoPos : servoPos);
    }
    private static double wrapDeg(double a) {
        while (a > 180.0)   a -= 360.0;
        while (a <= -180.0) a += 360.0;
        return a;
    }
    // ===================== POSE / TARGET =====================
    private void updatePoseAndTarget() {
        Pose2D pose = pinpoint.getPosition();
        robotX = pose.getX(DistanceUnit.INCH);
        robotY = pose.getY(DistanceUnit.INCH);
        robotHeading = wrapDeg(pose.getHeading(AngleUnit.DEGREES));

        hiveTopHalf = robotY > FIELD_SIZE / 2.0;
        hiveX = hiveTopHalf ? BLUE_HIVE_TOP_X : BLUE_HIVE_BOTTOM_X;
        hiveY = hiveTopHalf ? BLUE_HIVE_TOP_Y : BLUE_HIVE_BOTTOM_Y;
        distance = Math.hypot(hiveX - robotX, hiveY - robotY);
    }
    // ===================== PINPOINT =====================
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
    private void relocalizeCorner() {
        // Bottom-right corner: robot center is half a robot in from the right and bottom walls
        double cornerX = FIELD_SIZE - ROBOT_WIDTH / 2.0;   // 144 - 9 = 135
        double cornerY = ROBOT_LENGTH / 2.0;               // 0 + 9 = 9
        pinpoint.setPosition(new Pose2D(
                DistanceUnit.INCH, cornerX, cornerY,
                AngleUnit.DEGREES, CORNER_HEADING));
    }

    // ===================== DRIVE =====================

    private void initDrive() {
        frontLeft  = hardwareMap.get(DcMotor.class, "fl");
        frontRight = hardwareMap.get(DcMotor.class, "fr");
        backLeft   = hardwareMap.get(DcMotor.class, "bl");
        backRight  = hardwareMap.get(DcMotor.class, "br");

        // Right side motors reversed
        frontRight.setDirection(DcMotorSimple.Direction.REVERSE);
        backRight.setDirection(DcMotorSimple.Direction.REVERSE);

        for (DcMotor m : new DcMotor[]{frontLeft, frontRight, backLeft, backRight}) {
            m.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
            m.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        }
    }

    private void drive() {
        double driveIn = -gamepad1.left_stick_y;
        double strafe  =  gamepad1.left_stick_x;
        double turn    =  gamepad1.right_stick_x;
        double speed   = gamepad1.right_bumper ? SLOW_DRIVE_SPEED : 1.0;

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