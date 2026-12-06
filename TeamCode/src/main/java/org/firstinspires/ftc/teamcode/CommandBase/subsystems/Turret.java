package org.firstinspires.ftc.teamcode.CommandBase.subsystems;

import static org.firstinspires.ftc.teamcode.globals.RobotConstants.TURRET_BACK_POS;
import static org.firstinspires.ftc.teamcode.globals.RobotConstants.TURRET_CENTER_POS;
import static org.firstinspires.ftc.teamcode.globals.RobotConstants.TURRET_MAX_POS;
import static org.firstinspires.ftc.teamcode.globals.RobotConstants.TURRET_MIN_POS;
import static org.firstinspires.ftc.teamcode.globals.RobotConstants.TURRET_OFFSET_FORWARD;
import static org.firstinspires.ftc.teamcode.globals.RobotConstants.TURRET_OFFSET_LEFT;
import static org.firstinspires.ftc.teamcode.globals.RobotConstants.TURRET_SERVO2_MIRRORED;
import static org.firstinspires.ftc.teamcode.globals.RobotConstants.TURRET_SERVO3_MIRRORED;

import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.util.Range;

import org.firstinspires.ftc.teamcode.globals.RobotHardware;

/*
 * Auto-aiming turret (field frame, inches / degrees, heading 0 = +X, CCW positive).
 * Does nothing until the Localizer has been localized.
 *
 *   theta        = atan2(yT - yR, xT - xR)   field angle from robot to target
 *   thetaTurret  = theta - thetaRobot        angle the turret must turn, relative to robot front
 *   servo pos    = CENTER - thetaTurret * |CENTER - BACK| / 180
 */
public class Turret implements Subsystem {

    public enum State { CENTER, AIM }

    private final Servo t1, t2, t3;
    private final Localizer localizer;

    private State state = State.AIM;

    public Turret(RobotHardware robotHardware, Localizer localizer) {
        this.t1 = robotHardware.t1;
        this.t2 = robotHardware.t2;
        this.t3 = robotHardware.t3;
        this.localizer = localizer;
    }

    @Override
    public void init() {}   // no setPosition - the turret doesn't move until localized

    @Override
    public void update() {
        if (!localizer.isLocalized()) return;
        switch (state) {
            case CENTER: setServos(TURRET_CENTER_POS); break;
            case AIM:    aimAtTarget(); break;
        }
    }

    public void center() { state = State.CENTER; }
    public void aim()    { state = State.AIM; }

    private void aimAtTarget() {
        double h = Math.toRadians(localizer.getHeading());
        double turretX = localizer.getX() + TURRET_OFFSET_FORWARD * Math.cos(h) - TURRET_OFFSET_LEFT * Math.sin(h);
        double turretY = localizer.getY() + TURRET_OFFSET_FORWARD * Math.sin(h) + TURRET_OFFSET_LEFT * Math.cos(h);

        double targetFieldAngle = Math.toDegrees(Math.atan2(localizer.getAimY() - turretY, localizer.getAimX() - turretX));
        double turretAngle = wrapDeg(targetFieldAngle - localizer.getHeading());

        double posPerDeg = Math.abs(TURRET_CENTER_POS - TURRET_BACK_POS) / 180.0;
        double max =  (TURRET_CENTER_POS - TURRET_MIN_POS) / posPerDeg;   // furthest left (+)
        double min = -(TURRET_MAX_POS - TURRET_CENTER_POS) / posPerDeg;   // furthest right (-)

        // Go the long way around to the left if that's the only way to reach it
        double angle = turretAngle;
        if (angle < min && angle + 360.0 <= max) angle += 360.0;
        else if (angle > max && angle - 360.0 >= min) angle -= 360.0;

        if (angle < min || angle > max) {
            double toMin = Math.abs(wrapDeg(angle - min));
            double toMax = Math.abs(wrapDeg(angle - max));
            angle = toMin <= toMax ? min : max;
        }

        setServos(TURRET_CENTER_POS - angle * posPerDeg);
    }

    private void setServos(double pos) {
        double servoPos = Range.clip(pos, TURRET_MIN_POS, TURRET_MAX_POS);
        t1.setPosition(servoPos);
        t2.setPosition(TURRET_SERVO2_MIRRORED ? 1.0 - servoPos : servoPos);
        t3.setPosition(TURRET_SERVO3_MIRRORED ? 1.0 - servoPos : servoPos);
    }

    private static double wrapDeg(double a) {
        while (a > 180.0)   a -= 360.0;
        while (a <= -180.0) a += 360.0;
        return a;
    }

    public State getState() { return state; }
}