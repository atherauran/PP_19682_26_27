package org.firstinspires.ftc.teamcode.tele;

import com.bylazar.telemetry.JoinedTelemetry;
import com.bylazar.telemetry.PanelsTelemetry;
import com.qualcomm.hardware.gobilda.GoBildaPinpointDriver.DeviceStatus;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.util.ElapsedTime;

import static org.firstinspires.ftc.teamcode.constants.panelConstants.*;

import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
import org.firstinspires.ftc.robotcore.external.navigation.Pose2D;
import org.firstinspires.ftc.robotcore.external.navigation.UnnormalizedAngleUnit;
import org.firstinspires.ftc.teamcode.constants.FieldPose;
import org.firstinspires.ftc.teamcode.constants.panelConstants;
import org.firstinspires.ftc.teamcode.subsystems.AutoAimSubsystem;
import org.firstinspires.ftc.teamcode.subsystems.Robot;
import org.firstinspires.ftc.teamcode.subsystems.TargetSelector;

@TeleOp(name = "Velocity TeleOp", group = "Competition")
public class VelocityTeleOp extends LinearOpMode {
    private static final double TRIGGER_THRESHOLD = 0.1;
    private static final double TURRET_HOLD_TOLERANCE_DEG = 0.75; // 约两个编码器格，微调一步仍是 2°。
    private final Robot robot = new Robot();
    private JoinedTelemetry joinedTele;
    int leftTargetCorrection = 0;
    int rightTargetCorrection = 0;

    double previousTarget = Double.NaN;
    double inBandSince = Double.NaN, dropTime = Double.NaN, lastRecovery = Double.NaN;
    boolean wasStable;
    final ElapsedTime speedClock = new ElapsedTime();

    // 回速指“第一次低于目标范围”到“重新进入范围并站稳”的时间，起转阶段不算。
    private void measureRecovery(double target, double actual) {
        double now = speedClock.seconds();
        double tolerance = Math.max(1, VELOCITY_TOR);
        if (target == 0 || actual <= 0 || robot.shooter.batteryVolts == 0
                || robot.shooter.hasFlywheelFeedbackFault() || target != previousTarget) {
            wasStable = false;
            inBandSince = dropTime = lastRecovery = Double.NaN;
        } else if (Math.abs(actual - Math.abs(target)) <= tolerance) {
            if (Double.isNaN(inBandSince)) inBandSince = now;
            // 连续 0.15 秒都在范围内才算站稳，偶尔一次读到目标不算。
            if (now - inBandSince >= 0.15) {
                if (!Double.isNaN(dropTime)) lastRecovery = inBandSince - dropTime;
                dropTime = Double.NaN;
                wasStable = true;
            }
        } else {
            inBandSince = Double.NaN;
            if (wasStable && actual < Math.abs(target) - tolerance) {
                dropTime = now;
                wasStable = false;
            }
        }
        previousTarget = target;
    }

    @Override
    public void runOpMode() throws InterruptedException {
        robot.init(hardwareMap);
        robot.intake.gateClose();
        joinedTele = new JoinedTelemetry(telemetry, PanelsTelemetry.INSTANCE.getFtcTelemetry());
        boolean redAlliance = true; // 默认红方，INIT 时可用手柄 1 选择联盟。
        while (opModeInInit()) {
            if (gamepad1.xWasPressed()) redAlliance = false;
            if (gamepad1.bWasPressed()) redAlliance = true;
            joinedTele.addData("Alliance (X = Blue, B = Red)", redAlliance ? "Red" : "Blue");
            joinedTele.addLine("Standalone start: point the turret straight ahead before START.");
            joinedTele.update();
            idle();
        }
        waitForStart();
        if (isStopRequested()) return;

        // 接续自动时沿用自动末位和炮台零点。单独测试时，按 START 前先把炮台对准车头。
        Pose2D startPose = FieldPose.takeAutoPose();
        if (startPose == null) {
            startPose = FieldPose.configuredStart();
            robot.shooter.reset();
        }
        AutoAimSubsystem autoAim = new AutoAimSubsystem();
        autoAim.init(hardwareMap);
        autoAim.setHoldToleranceDeg(TURRET_HOLD_TOLERANCE_DEG);
        boolean gateRequestedOpen = false; // START 后飞轮和自瞄启动，闸门初始关闭。
        boolean firing = false;

        while (opModeIsActive()) {
            robot.drivetrain.drive(gamepad1, 1);

            if (gamepad2.dpadUpWasPressed()) VELOCITY += 20;
            if (gamepad2.dpadDownWasPressed()) VELOCITY -= 20;
            if (gamepad2.leftBumperWasPressed()) panelConstants.FIRE_POWER -= 0.05;
            if (gamepad2.rightBumperWasPressed()) panelConstants.FIRE_POWER += 0.05;
            panelConstants.FIRE_POWER = Math.max(0, Math.min(panelConstants.FIRE_POWER, 1));

            if (gamepad2.yWasPressed()) POSITION += 0.02;
            if (gamepad2.aWasPressed()) POSITION -= 0.02;
            POSITION = Math.max(0, Math.min(POSITION, 1));

            if (gamepad2.dpadLeftWasPressed()) leftTargetCorrection += 3;
            if (gamepad2.dpadRightWasPressed()) leftTargetCorrection -= 3;
            if (gamepad2.xWasPressed()) rightTargetCorrection -= 3;
            if (gamepad2.bWasPressed()) rightTargetCorrection += 3;

            boolean firePressed = gamepad1.rightBumperWasPressed();
            if (gamepad1.leftBumperWasPressed()) {
                gateRequestedOpen = !gateRequestedOpen;
            }

            Pose2D current = robot.drivetrain.getPosition();
            if (startPose != null && robot.drivetrain.pinPoint.getDeviceStatus() == DeviceStatus.READY) {
                robot.drivetrain.pinPoint.setPosition(startPose);
                startPose = null;
                current = robot.drivetrain.getPosition();
            }
            double robotX = current.getX(DistanceUnit.INCH);
            double robotY = current.getY(DistanceUnit.INCH);
            double headingDeg = current.getHeading(AngleUnit.DEGREES);
            DeviceStatus pinpointStatus = robot.drivetrain.pinPoint.getDeviceStatus();
            boolean poseReady = startPose == null && pinpointStatus == DeviceStatus.READY
                    && Double.isFinite(robotX) && Double.isFinite(robotY) && Double.isFinite(headingDeg);

            AutoAimSubsystem.TurretCommand aim = null;
            String aimStatus;
            if (poseReady) {
                // 选靶坐标和选补偿都用 TargetSelector 的左右靶判断。
                Pose2D target = TargetSelector.getTarget(robotY, redAlliance);
                boolean leftTarget = TargetSelector.isLeftTarget(robotY, redAlliance);
                int turretCorrection = leftTarget ? leftTargetCorrection : rightTargetCorrection;
                double targetX = target.getX(DistanceUnit.INCH);
                double targetY = target.getY(DistanceUnit.INCH);
                joinedTele.addData("distance", Math.hypot(targetX - robotX, targetY - robotY));
                joinedTele.addData("Target X / Y (in)", "%.1f / %.1f", targetX, targetY);
                joinedTele.addData("Selected target / trim (deg)", "%s / %+d",
                        leftTarget ? "Left (D-pad)" : "Right (X/B)", turretCorrection);
                double omegaDeg = robot.drivetrain.pinPoint.getHeadingVelocity(UnnormalizedAngleUnit.DEGREES);
                aim = autoAim.update(robotX, robotY, headingDeg,
                        Double.isFinite(omegaDeg) ? omegaDeg : 0.0, targetX, targetY, turretCorrection);
                aimStatus = aim.hasTarget ? "Tracking" : "Target unavailable";
            } else {
                autoAim.stop();
                aimStatus = "Waiting for valid position";
            }

            robot.shooter.setShooterVelocity(VELOCITY);
            robot.shooter.panelTo(POSITION);

            // 扳机优先于发射。收球关闸，吐球开闸，松开后恢复 LB 选定的闸门状态。
            boolean collecting = gamepad1.right_trigger > TRIGGER_THRESHOLD;
            boolean ejecting = gamepad1.left_trigger > TRIGGER_THRESHOLD;
            boolean gateOpen = !collecting && (gateRequestedOpen || ejecting);
            if (gateOpen) robot.intake.gateOpen();
            else robot.intake.gateClose();

            // RB 只在飞轮开启、有可追踪靶点且闸门开启时开始送球。松手或条件失效就停。
            boolean canFire = VELOCITY > 0 && robot.shooter.flywheelSpeed > 0
                    && robot.shooter.batteryVolts > 0 && !robot.shooter.hasFlywheelFeedbackFault()
                    && aim != null && aim.hasTarget && gateOpen && !ejecting;
            if (!canFire || !gamepad1.right_bumper) firing = false;
            else if (firePressed) firing = true;

            if (collecting) robot.intake.intakeIn();
            else if (ejecting) robot.intake.intakeOut(gamepad1.left_trigger);
            else if (firing) robot.intake.intakeFire(panelConstants.FIRE_POWER);
            else robot.intake.intakeStop();

            measureRecovery(VELOCITY, Math.abs(robot.shooter.flywheelSpeed));
            joinedTele.addData("Pinpoint", pinpointStatus);
            joinedTele.addData("Pedro X / Y / H (in / in / deg)", "%.1f / %.1f / %.1f", robotX, robotY, headingDeg);
            joinedTele.addData("Auto aim", aimStatus);
            joinedTele.addData("Alliance / left trim / right trim (deg)", "%s / %d / %d",
                    redAlliance ? "Red" : "Blue", leftTargetCorrection, rightTargetCorrection);
            if (aim != null) {
                joinedTele.addData("Turret target / actual (deg, +left)", "%.1f / %.1f",
                        aim.targetTurretAngle, autoAim.getFilteredTurretAngle());
                joinedTele.addData("Turret raw ticks", robot.shooter.getTurretPosition());
            }
            joinedTele.addData("intakePower", panelConstants.FIRE_POWER);
            joinedTele.addData("target velocity", VELOCITY);
            joinedTele.addData("current velocity", VELOCITY != 0
                    ? robot.shooter.flywheelSpeed : robot.shooter.getShooterVelocity());
            joinedTele.addData("flywheel output (V)", robot.shooter.appliedFlywheelVolts);
            if (Double.isFinite(lastRecovery)) joinedTele.addData("last recovery (s)", lastRecovery);
            joinedTele.addData("left / right (ticks/s)", "%.0f / %.0f",
                    robot.shooter.leftShooter.getVelocity(), robot.shooter.rightShooter.getVelocity());
            joinedTele.addData("Flywheel feedback fault", robot.shooter.hasFlywheelFeedbackFault());
            joinedTele.addData("POSITION", POSITION);
            joinedTele.update();
        }
    }
}
