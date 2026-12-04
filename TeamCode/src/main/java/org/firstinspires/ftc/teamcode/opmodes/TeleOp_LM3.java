package org.firstinspires.ftc.teamcode.opmodes;

import com.acmerobotics.dashboard.FtcDashboard;
import com.acmerobotics.dashboard.telemetry.MultipleTelemetry;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.hardware.DcMotor;

import org.firstinspires.ftc.robotcore.external.Telemetry;
import org.firstinspires.ftc.teamcode.CommandBase.subsystems.Drivetrain;
import org.firstinspires.ftc.teamcode.CommandBase.subsystems.Flywheel;
import org.firstinspires.ftc.teamcode.CommandBase.subsystems.Gate;
import org.firstinspires.ftc.teamcode.CommandBase.subsystems.Intake;
import org.firstinspires.ftc.teamcode.CommandBase.subsystems.Localizer;
import org.firstinspires.ftc.teamcode.CommandBase.subsystems.Subsystem;
import org.firstinspires.ftc.teamcode.CommandBase.subsystems.Turret;
import org.firstinspires.ftc.teamcode.globals.Alliance;
import org.firstinspires.ftc.teamcode.globals.BulkCache;
import org.firstinspires.ftc.teamcode.globals.RobotHardware;

/*
 * CONTROLS (gamepad1)
 *   Left stick     drive / strafe          Right stick X   turn
 *   RT (hold)      shoot (gate open)
 *   RB             intake + transfer on/off
 *   D-pad down     reverse intake + transfer (hold)
 *   D-pad L / R    flywheel trim -/+ FLYWHEEL_TRIM_STEP (in case shots are short/long)
 *   A              relocalize in the alliance's corner
 *   B (hold)       turret straight forward (for checking alignment)
 */
public abstract class TeleOp_LM3 extends OpMode {

    protected abstract Alliance getAlliance();

    private BulkCache bulkCache;
    private RobotHardware robot;
    private Localizer localizer;
    private Drivetrain drivetrain;
    private Gate gate;
    private Intake intake;
    private Flywheel flywheel;
    private Turret turret;
    private Subsystem[] subsystems;
    private DcMotor transfer;
    private Telemetry dash;

    private boolean lastRB = false, running = false;   // RB = intake toggle
    private boolean lastA = false;                       // A = relocalize
    private boolean lastDpadLeft = false, lastDpadRight = false;

    @Override
    public void init() {
        dash = new MultipleTelemetry(telemetry, FtcDashboard.getInstance().getTelemetry());
        bulkCache = new BulkCache(hardwareMap);
        robot = RobotHardware.getInstance(this);

        localizer = new Localizer(robot, getAlliance());
        drivetrain = new Drivetrain(robot);
        gate = new Gate(robot);
        intake = new Intake(robot);
        flywheel = new Flywheel(robot, localizer);
        turret = new Turret(robot, localizer);
        // Localizer first so everything after it sees this loop's pose
        subsystems = new Subsystem[]{localizer, drivetrain, gate, intake, flywheel, turret};
        for (Subsystem s : subsystems) s.init();

        transfer = robot.transfer;
    }

    @Override
    public void loop() {
        // Must be first: clears the hubs' bulk cache so this loop reads fresh values
        bulkCache.clearCache();

        // ---------- Relocalize ----------
        boolean a = gamepad1.a;
        if (a && !lastA) {
            localizer.relocalize();
            gamepad1.rumble(200);
        }
        lastA = a;

        // ---------- Turret ----------
        if (gamepad1.b) turret.center();   // straight forward
        else turret.aim();

        // ---------- Flywheel trim ----------
        boolean dl = gamepad1.dpad_left, dr = gamepad1.dpad_right;
        if (dl && !lastDpadLeft)  flywheel.trimDown();
        if (dr && !lastDpadRight) flywheel.trimUp();
        lastDpadLeft = dl;
        lastDpadRight = dr;

        // ---------- Gate: open only while RT is held ----------
        boolean shootHeld = gamepad1.right_trigger > 0.5;
        if (shootHeld) gate.open();
        else gate.close();

        // ---------- Drive: left stick translates, right stick turns ----------
        drivetrain.drive(
                gamepad1.left_stick_x,
                -gamepad1.left_stick_y,
                gamepad1.right_stick_x
        );

        // ---------- Intake + transfer: RB toggles, D-pad down reverses while held ----------
        boolean rb = gamepad1.right_bumper;
        if (rb && !lastRB) running = !running;
        lastRB = rb;

        if (gamepad1.dpad_down) {
            intake.out();
            transfer.setPower(-1);
        } else if (running) {
            intake.in();
            transfer.setPower(1);
        } else {
            intake.idle();
            transfer.setPower(0);
        }

        for (Subsystem s : subsystems) s.update();

        // ---------- Telemetry: flywheel velocities only ----------
        dash.addData("Flywheel 1 (tps)", flywheel.getVelocity1());
        dash.addData("Flywheel 2 (tps)", flywheel.getVelocity2());
        dash.update();
    }

    @Override
    public void stop() {
        flywheel.stop();
        flywheel.update();
        transfer.setPower(0);

    }
}