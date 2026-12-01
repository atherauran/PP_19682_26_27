package org.firstinspires.ftc.teamcode.tele;

import static org.firstinspires.ftc.teamcode.constants.panelConstants.FIRE_POWER;
import static org.firstinspires.ftc.teamcode.constants.robotConstants.PANEL_MAX;
import static org.firstinspires.ftc.teamcode.constants.robotConstants.PANEL_MIN;
import static org.firstinspires.ftc.teamcode.constants.robotConstants.TURRET_ABS_RANGE_DEGREE;


import com.bylazar.telemetry.JoinedTelemetry;
import com.bylazar.telemetry.PanelsTelemetry;
import com.qualcomm.hardware.gobilda.GoBildaPinpointDriver.DeviceStatus;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.util.Range;

import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
import org.firstinspires.ftc.robotcore.external.navigation.Pose2D;
import org.firstinspires.ftc.robotcore.external.navigation.UnnormalizedAngleUnit;
import org.firstinspires.ftc.teamcode.constants.FieldPose;
import org.firstinspires.ftc.teamcode.subsystems.AutoAimSubsystem;
import org.firstinspires.ftc.teamcode.subsystems.Drivetrain;
import org.firstinspires.ftc.teamcode.subsystems.Intake;
import org.firstinspires.ftc.teamcode.subsystems.Shooter;
import org.firstinspires.ftc.teamcode.subsystems.TargetSelector;

@TeleOp(name = "Manual TeleOp 2027", group = "Competition")
public class ManualTeleOp extends LinearOpMode {
    private static final double TRIGGER_THRESHOLD = 0.1;
    private static final double FLYWHEEL_STEP = 20.0;
    private static final double TURRET_STEP_DEG = 1.0;
    private static final double PANEL_STEP = 0.01;

    @Override
    public void runOpMode() throws InterruptedException {
        Drivetrain drivetrain = new Drivetrain();
        Intake intake = new Intake();
        Shooter shooter = new Shooter();
        AutoAimSubsystem autoAim = new AutoAimSubsystem();
        drivetrain.init(hardwareMap);
        intake.init(hardwareMap);
        shooter.init(hardwareMap);
        JoinedTelemetry display = new JoinedTelemetry(telemetry, PanelsTelemetry.INSTANCE.getFtcTelemetry());

        boolean flywheelOn = false;
        double flywheelVelocity = 1800.0;
        double panelPosition = 0;
        double aimOffsetDeg = 0.0;
        boolean redAlliance = false;


            intake.gateClose();
            shooter.panelTo(panelPosition);
            while (opModeInInit()) {
                if (gamepad1.xWasPressed()) redAlliance = false;
                if (gamepad1.bWasPressed()) redAlliance = true;
                display.addData("Alliance (X = Blue, B = Red)", redAlliance ? "Red" : "Blue");
                display.addLine("Standalone start: point the turret straight ahead before START.");
                display.update();
                idle();

            waitForStart();
            if (isStopRequested()) return;

            // 自动末位和手动摆位共用 Pedro 坐标。单独开手动时，把摆正的炮台设为 0°。
            // 接着自动开手动时，继续使用自动阶段的炮台编码器零点。
            Pose2D startPose = FieldPose.takeAutoPose();
            if (startPose == null) {
                startPose = FieldPose.configuredStart();
                shooter.reset();
            }
            autoAim.init(hardwareMap);

            while (opModeIsActive()) {
                drivetrain.drive(gamepad1, 1.0);

                if (gamepad1.leftBumperWasPressed()) flywheelOn = !flywheelOn;
                // Consume the press from both gamepads so simultaneous presses count once.
                if (gamepad1.dpadUpWasPressed() | gamepad2.dpadUpWasPressed()) flywheelVelocity += FLYWHEEL_STEP;
                if (gamepad1.dpadDownWasPressed() | gamepad2.dpadDownWasPressed()) flywheelVelocity -= FLYWHEEL_STEP;
                if (gamepad1.dpadLeftWasPressed() | gamepad2.dpadLeftWasPressed()) aimOffsetDeg += TURRET_STEP_DEG;
                if (gamepad1.dpadRightWasPressed() | gamepad2.dpadRightWasPressed()) aimOffsetDeg -= TURRET_STEP_DEG;
                if (gamepad2.yWasPressed()) panelPosition += PANEL_STEP;
                if (gamepad2.aWasPressed()) panelPosition -= PANEL_STEP;

                flywheelVelocity = Math.max(0.0, flywheelVelocity);
                panelPosition = Range.clip(panelPosition, PANEL_MIN, PANEL_MAX);
                aimOffsetDeg = Range.clip(aimOffsetDeg, -TURRET_ABS_RANGE_DEGREE, TURRET_ABS_RANGE_DEGREE);
                shooter.panelTo(panelPosition);

                Pose2D pose = drivetrain.getPosition();

                if (startPose != null && drivetrain.pinPoint.getDeviceStatus() == DeviceStatus.READY) {
                    drivetrain.pinPoint.setPosition(startPose);
                    startPose = null; // 只写一次初始位置，以后由 Pinpoint 随车辆移动更新。
                    pose = drivetrain.getPosition();
                }

                double robotX = pose.getX(DistanceUnit.INCH);
                double robotY = pose.getY(DistanceUnit.INCH);
                double headingDeg = pose.getHeading(AngleUnit.DEGREES);
                DeviceStatus pinpointStatus = drivetrain.pinPoint.getDeviceStatus();
                display.addData("Pinpoint", pinpointStatus);
                display.addData("Alliance / aim trim (deg)", "%s / %.0f", redAlliance ? "Red" : "Blue", aimOffsetDeg);
                if (startPose == null && pinpointStatus == DeviceStatus.READY
                        && Double.isFinite(robotX) && Double.isFinite(robotY) && Double.isFinite(headingDeg)) {
                    // TargetSelector 用 Pedro Y 和中线选靶，炮台控制器再用车头角度算相对转角。
                    Pose2D target = TargetSelector.getTarget(robotY, redAlliance);
                    double targetX = target.getX(DistanceUnit.INCH);
                    double targetY = target.getY(DistanceUnit.INCH);
                    double omegaDeg = drivetrain.pinPoint.getHeadingVelocity(UnnormalizedAngleUnit.DEGREES);
                    AutoAimSubsystem.TurretCommand aim = autoAim.update(robotX, robotY, headingDeg,
                            Double.isFinite(omegaDeg) ? omegaDeg : 0.0, targetX, targetY, aimOffsetDeg);
                    display.addData("Pedro X / Y / H", "%.1f / %.1f / %.1f", robotX, robotY, headingDeg);
                    display.addData("Target X / Y (in)", "%.1f / %.1f", targetX, targetY);
                    display.addData("Auto aim", aim.hasTarget ? "Tracking" : "Target unavailable");
                    display.addData("Turret target / actual (deg)", "%.1f / %.1f",
                            aim.targetTurretAngle, autoAim.getFilteredTurretAngle());
                } else {
                    autoAim.stop(); // 定位不可靠时撤掉炮台电机功率，等定位恢复再继续瞄准。
                    display.addData("Auto aim", "Waiting for valid position");
                }
                if (flywheelOn && flywheelVelocity > 0.0) {
                    shooter.setShooterVelocity(flywheelVelocity);
                } else {
                    shooter.shooterStop();
                }

                if (gamepad1.right_trigger > TRIGGER_THRESHOLD) {
                    intake.gateClose();
                    intake.intakeIn();
                } else if (gamepad1.left_trigger > TRIGGER_THRESHOLD) {
                    intake.gateOpen();
                    intake.intakeOut(gamepad1.left_trigger);
                } else if (gamepad1.right_bumper) {
                    intake.gateOpen();
                    intake.intakeFire(FIRE_POWER);
                } else {
                    intake.intakeStop();
                    intake.gateClose();
                }

                display.addData("Flywheel", flywheelOn ? "ON" : "OFF");
                display.addData("Flywheel target / actual (ticks/s)", "%.0f / %.0f",
                        flywheelVelocity, shooter.getShooterVelocity());
                display.addData("Panel position", "%.2f", panelPosition);
                display.update();
            }
        }
    }
}
