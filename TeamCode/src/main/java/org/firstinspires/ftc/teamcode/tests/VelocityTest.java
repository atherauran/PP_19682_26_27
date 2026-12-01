package org.firstinspires.ftc.teamcode.tests;

import com.bylazar.telemetry.JoinedTelemetry;
import com.bylazar.telemetry.PanelsTelemetry;
import com.qualcomm.hardware.gobilda.GoBildaPinpointDriver.DeviceStatus;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.util.ElapsedTime;

import static org.firstinspires.ftc.teamcode.constants.panelConstants.*;
import static org.firstinspires.ftc.teamcode.constants.robotConstants.LEFT_TARGET_AIM_OFFSET_DEG;

import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
import org.firstinspires.ftc.robotcore.external.navigation.Pose2D;
import org.firstinspires.ftc.robotcore.external.navigation.UnnormalizedAngleUnit;
import org.firstinspires.ftc.teamcode.constants.FieldPose;
import org.firstinspires.ftc.teamcode.constants.panelConstants;
import org.firstinspires.ftc.teamcode.subsystems.AutoAimSubsystem;
import org.firstinspires.ftc.teamcode.subsystems.Robot;
import org.firstinspires.ftc.teamcode.subsystems.Shooter;
import org.firstinspires.ftc.teamcode.subsystems.TargetSelector;

@TeleOp
public class VelocityTest extends LinearOpMode {
    private static final double TRIGGER_THRESHOLD = 0.1;
    private static final double TURRET_HOLD_TOLERANCE_DEG = 0.75; // 约两个编码器格，微调一步仍是 2°。
    Robot robot = new Robot();
    JoinedTelemetry joinedTele;
    boolean shootOn = false;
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
        // 距离轻微抖动时继续计时，目标转速累计变化 5 ticks/s 才重新测回速。
        if (!shootOn || !(target > 0) || !Double.isFinite(target) || actual <= 0 || robot.shooter.batteryVolts == 0
                || robot.shooter.hasFlywheelFeedbackFault() || !Double.isFinite(previousTarget)
                || Math.abs(target - previousTarget) >= 5.0) {
            wasStable = false;
            inBandSince = dropTime = lastRecovery = Double.NaN;
            previousTarget = target;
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
    }

    @Override
    public void runOpMode() throws InterruptedException {
        robot.init(hardwareMap);
        robot.intake.gateClose();
        joinedTele = new JoinedTelemetry(telemetry, PanelsTelemetry.INSTANCE.getFtcTelemetry());
        boolean redAlliance = true; // VelocityTest 原先使用红方靶点。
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
        boolean holdCenter = false;
        boolean firing = false;
        double velocityCorrection = 0.0;

        while (opModeIsActive()) {
            robot.drivetrain.drive(gamepad1, 1);

            if (gamepad1.yWasPressed()) robot.intake.shovelUp();
            if (gamepad1.aWasPressed()) robot.intake.shovelDown();

            if (gamepad2.dpadUpWasPressed()) velocityCorrection += 10;
            if (gamepad2.dpadDownWasPressed()) velocityCorrection -= 10;
            if (gamepad2.leftBumperWasPressed()) panelConstants.FIRE_POWER -= 0.01;
            if (gamepad2.rightBumperWasPressed()) panelConstants.FIRE_POWER += 0.01;
            panelConstants.FIRE_POWER = Math.max(0, Math.min(panelConstants.FIRE_POWER, 1));

            if (gamepad2.yWasPressed()) POSITION += 0.01;
            if (gamepad2.aWasPressed()) POSITION -= 0.01;
            POSITION = Math.max(0, Math.min(POSITION, 1));

            if (gamepad2.dpadLeftWasPressed()) leftTargetCorrection += 2;
            if (gamepad2.dpadRightWasPressed()) leftTargetCorrection -= 2;
            if (gamepad2.xWasPressed()) rightTargetCorrection += 2;
            if (gamepad2.bWasPressed()) rightTargetCorrection -= 2;

            boolean firePressed = gamepad1.rightBumperWasPressed();
            if (gamepad1.leftBumperWasPressed()) {
                shootOn = !shootOn;
                holdCenter = !shootOn;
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
            String aimStatus = "Off";
            double distanceIn = Double.NaN;
            if (poseReady) {
                // 选靶坐标和选补偿都用 TargetSelector 的左右靶判断。
                Pose2D target = TargetSelector.getTarget(robotY, redAlliance);
                boolean leftTarget = TargetSelector.isLeftTarget(robotY, redAlliance);
                double turretCorrection = leftTarget
                        ? leftTargetCorrection + LEFT_TARGET_AIM_OFFSET_DEG
                        : rightTargetCorrection;
                double targetX = target.getX(DistanceUnit.INCH);
                double targetY = target.getY(DistanceUnit.INCH);
                distanceIn = Math.hypot(targetX - robotX, targetY - robotY);
                joinedTele.addData("distance", distanceIn);
                joinedTele.addData("Target X / Y (in)", "%.1f / %.1f", targetX, targetY);
                joinedTele.addData("Selected target / trim (deg)", "%s / %+.2f",
                        leftTarget ? "Left (D-pad)" : "Right (X/B)", turretCorrection);
                if (shootOn) {
                    double omegaDeg = robot.drivetrain.pinPoint.getHeadingVelocity(UnnormalizedAngleUnit.DEGREES);
                    aim = autoAim.update(robotX, robotY, headingDeg,
                            Double.isFinite(omegaDeg) ? omegaDeg : 0.0, targetX, targetY, turretCorrection);
                    aimStatus = aim.hasTarget ? "Tracking" : "Target unavailable";
                }
            } else if (shootOn) {
                autoAim.stop();
                aimStatus = "Waiting for valid position";
            }
            if (!shootOn && holdCenter) {
                // 回中只需要炮台编码器，Pinpoint 暂时读不到也可以回中。
                aim = autoAim.center();
                aimStatus = "Center";
            }

            double tableVelocity = Shooter.flywheelVelocityForDistance(distanceIn);
            double baseVelocity = Double.isFinite(tableVelocity) ? tableVelocity : VELOCITY;
            double targetVelocity = Math.max(0.0, baseVelocity + velocityCorrection);
            if (shootOn) robot.shooter.setShooterVelocity(targetVelocity);
            else robot.shooter.shooterStop();
            robot.shooter.panelTo(POSITION);

            // 扳机优先于发射。收球关闸，吐球开闸，松开后恢复 LB 选定的闸门状态。
            boolean collecting = gamepad1.right_trigger > TRIGGER_THRESHOLD;
            boolean ejecting = gamepad1.left_trigger > TRIGGER_THRESHOLD;
            boolean gateOpen = !collecting && (shootOn || ejecting);
            if (gateOpen) robot.intake.gateOpen();
            else robot.intake.gateClose();

            // RB 只在飞轮开启、有可追踪靶点且闸门开启时开始送球。松手或条件失效就停。
            boolean canFire = shootOn && targetVelocity > 0 && robot.shooter.flywheelSpeed > 0
                    && robot.shooter.batteryVolts > 0 && !robot.shooter.hasFlywheelFeedbackFault()
                    && aim != null && aim.hasTarget && gateOpen && !ejecting;
            if (!canFire || !gamepad1.right_bumper) firing = false;
            else if (firePressed) firing = true;

            if (collecting) robot.intake.intakeIn();
            else if (ejecting) robot.intake.intakeOut(gamepad1.left_trigger);
            else if (firing) robot.intake.intakeFire(panelConstants.FIRE_POWER);
            else robot.intake.intakeStop();

            measureRecovery(targetVelocity, Math.abs(robot.shooter.flywheelSpeed));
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
            joinedTele.addData("base / trim / target velocity (ticks/s)", "%.0f / %+.0f / %.0f",
                    baseVelocity, velocityCorrection, targetVelocity);
            joinedTele.addData("current velocity", shootOn && targetVelocity > 0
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
