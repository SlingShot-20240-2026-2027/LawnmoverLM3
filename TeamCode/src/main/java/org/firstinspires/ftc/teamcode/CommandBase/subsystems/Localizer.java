package org.firstinspires.ftc.teamcode.CommandBase.subsystems;

import static org.firstinspires.ftc.teamcode.globals.RobotConstants.BLUE_HIVE_BOTTOM_X;
import static org.firstinspires.ftc.teamcode.globals.RobotConstants.BLUE_HIVE_BOTTOM_Y;
import static org.firstinspires.ftc.teamcode.globals.RobotConstants.BLUE_HIVE_TOP_X;
import static org.firstinspires.ftc.teamcode.globals.RobotConstants.BLUE_HIVE_TOP_Y;
import static org.firstinspires.ftc.teamcode.globals.RobotConstants.CORNER_HEADING;
import static org.firstinspires.ftc.teamcode.globals.RobotConstants.FIELD_SIZE;
import static org.firstinspires.ftc.teamcode.globals.RobotConstants.RED_CORNER_HEADING;
import static org.firstinspires.ftc.teamcode.globals.RobotConstants.RED_HIVE_BOTTOM_X;
import static org.firstinspires.ftc.teamcode.globals.RobotConstants.RED_HIVE_BOTTOM_Y;
import static org.firstinspires.ftc.teamcode.globals.RobotConstants.RED_HIVE_TOP_X;
import static org.firstinspires.ftc.teamcode.globals.RobotConstants.RED_HIVE_TOP_Y;
import static org.firstinspires.ftc.teamcode.globals.RobotConstants.ROBOT_LENGTH;
import static org.firstinspires.ftc.teamcode.globals.RobotConstants.ROBOT_WIDTH;
import static org.firstinspires.ftc.teamcode.globals.RobotConstants.SOTM_ENABLED;
import static org.firstinspires.ftc.teamcode.globals.RobotConstants.SOTM_FLIGHT_TIME;

import com.qualcomm.hardware.gobilda.GoBildaPinpointDriver;

import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
import org.firstinspires.ftc.robotcore.external.navigation.Pose2D;
import org.firstinspires.ftc.teamcode.globals.Alliance;
import org.firstinspires.ftc.teamcode.globals.RobotHardware;

/*
 * Pinpoint localization + hive target for the given alliance.
 *
 * FIELD FRAME (inches): (0,0) = bottom-left corner, (141.5,141.5) = top-right.
 *   +X right, +Y up, heading 0 = facing +X, CCW positive.
 *
 * RELOCALIZE (the robot sits in its alliance's corner, back to the end wall, side to the side wall):
 *   BLUE = bottom-right corner, facing up the field (heading 90).
 *   RED  = top-left corner, facing down the field (heading 270).
 *
 * SHOOT ON THE MOVE (both alliances): aim point = hive - robot velocity * SOTM_FLIGHT_TIME.
 *   getHiveX/Y/getDistance   = the real hive
 *   getAimX/Y/getAimDistance = the point to aim the turret at and size the flywheel for
 */
public class Localizer implements Subsystem {

    public enum State { UNLOCALIZED, LOCALIZED }

    private final GoBildaPinpointDriver pinpoint;
    private final Alliance alliance;

    private State state = State.UNLOCALIZED;

    private double x, y, heading;
    private double hiveX, hiveY, distance;
    private double aimX, aimY, aimDistance;

    public Localizer(RobotHardware robotHardware, Alliance alliance) {
        this.pinpoint = robotHardware.pinpoint;
        this.alliance = alliance;
    }

    @Override
    public void init() {
        pinpoint.resetPosAndIMU();   // keep the robot still during init!
        setCornerPose();
    }

    @Override
    public void update() {
        pinpoint.update();
        updatePoseAndTarget();
    }

    // Square up in the alliance corner, then call this
    public void relocalize() {
        setCornerPose();
        pinpoint.update();
        updatePoseAndTarget();
        state = State.LOCALIZED;
    }

    private void updatePoseAndTarget() {
        Pose2D pose = pinpoint.getPosition();
        x = pose.getX(DistanceUnit.INCH);
        y = pose.getY(DistanceUnit.INCH);
        heading = wrapDeg(pose.getHeading(AngleUnit.DEGREES));

        boolean topHalf = y > FIELD_SIZE / 2.0;
        if (alliance == Alliance.BLUE) {
            hiveX = topHalf ? BLUE_HIVE_TOP_X : BLUE_HIVE_BOTTOM_X;
            hiveY = topHalf ? BLUE_HIVE_TOP_Y : BLUE_HIVE_BOTTOM_Y;
        } else {
            hiveX = topHalf ? RED_HIVE_TOP_X : RED_HIVE_BOTTOM_X;
            hiveY = topHalf ? RED_HIVE_TOP_Y : RED_HIVE_BOTTOM_Y;
        }
        distance = Math.hypot(hiveX - x, hiveY - y);

        // Pinpoint velocity is in the same field frame as the pose
        aimX = hiveX;
        aimY = hiveY;
        if (SOTM_ENABLED) {
            aimX = hiveX - pinpoint.getVelX(DistanceUnit.INCH) * SOTM_FLIGHT_TIME;
            aimY = hiveY - pinpoint.getVelY(DistanceUnit.INCH) * SOTM_FLIGHT_TIME;
        }
        aimDistance = Math.hypot(aimX - x, aimY - y);
    }

    private void setCornerPose() {
        boolean blue = alliance == Alliance.BLUE;
        double cornerX = blue ? FIELD_SIZE - ROBOT_WIDTH / 2.0 : ROBOT_WIDTH / 2.0;
        double cornerY = blue ? ROBOT_LENGTH / 2.0 : FIELD_SIZE - ROBOT_LENGTH / 2.0;
        pinpoint.setPosition(new Pose2D(
                DistanceUnit.INCH, cornerX, cornerY,
                AngleUnit.DEGREES, blue ? CORNER_HEADING : RED_CORNER_HEADING));
    }

    private static double wrapDeg(double a) {
        while (a > 180.0)   a -= 360.0;
        while (a <= -180.0) a += 360.0;
        return a;
    }

    public State getState() { return state; }
    public boolean isLocalized() { return state == State.LOCALIZED; }

    public double getX() { return x; }
    public double getY() { return y; }
    public double getHeading() { return heading; }
    public double getHiveX() { return hiveX; }
    public double getHiveY() { return hiveY; }
    public double getDistance() { return distance; }
    public double getAimX() { return aimX; }
    public double getAimY() { return aimY; }
    public double getAimDistance() { return aimDistance; }
}