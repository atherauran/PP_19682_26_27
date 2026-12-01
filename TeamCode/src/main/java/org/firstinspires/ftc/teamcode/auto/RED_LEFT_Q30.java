package org.firstinspires.ftc.teamcode.auto;

import static org.firstinspires.ftc.teamcode.constants.AutoConstRed.RED_PARK_1;
import static org.firstinspires.ftc.teamcode.constants.AutoConstRed.RED_PARK_2;
import static org.firstinspires.ftc.teamcode.constants.AutoConstRed.RED_PARK_4;
import static org.firstinspires.ftc.teamcode.constants.AutoConstRed.RED_PARK_4_MID;
import static org.firstinspires.ftc.teamcode.constants.AutoConstRed.RED_PARK_3;
import static org.firstinspires.ftc.teamcode.constants.AutoConstRed.RED_START_2;
import static org.firstinspires.ftc.teamcode.constants.AutoConstRed.RED_START_3;
import static org.firstinspires.ftc.teamcode.constants.AutoConstRed.TOTAL_SHOOT_TIME;
import static org.firstinspires.ftc.teamcode.constants.panelConstants.AUTO_PANEL;
import static org.firstinspires.ftc.teamcode.constants.panelConstants.VELOCITY;

import com.arcrobotics.ftclib.command.CommandScheduler;
import com.arcrobotics.ftclib.command.InstantCommand;
import com.arcrobotics.ftclib.command.ParallelDeadlineGroup;
import com.arcrobotics.ftclib.command.SequentialCommandGroup;
import com.arcrobotics.ftclib.command.WaitCommand;
import com.bylazar.configurables.annotations.IgnoreConfigurable;
import com.bylazar.telemetry.PanelsTelemetry;
import com.bylazar.telemetry.TelemetryManager;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;

import org.firstinspires.ftc.teamcode.commands.DriveCurrentToPoint;
import org.firstinspires.ftc.teamcode.constants.FieldPose;
import org.firstinspires.ftc.teamcode.subsystems.Drawing;
import org.firstinspires.ftc.teamcode.subsystems.FollowerSubsystem;
import org.firstinspires.ftc.teamcode.subsystems.Robot;

@Autonomous
public class RED_LEFT_Q30 extends OpMode {
    private static FollowerSubsystem follower;
    @IgnoreConfigurable
    static TelemetryManager telemetryM;
    Robot robot = new Robot();
    double distance = 50;
    private double velocityTarget = 0;

    @Override
    public void init() {
        telemetryM = PanelsTelemetry.INSTANCE.getTelemetry();
        follower = new FollowerSubsystem(hardwareMap, telemetryM);
        follower.setStartingPose(RED_START_3.copy());
        robot.autoInit(hardwareMap);
        telemetryM.update();
        Drawing.init();
    }

    public static void drawOnlyCurrent() {
        try {
            Drawing.drawRobot(follower.getPose());
            Drawing.sendPacket();
        } catch (Exception e) {
            throw new RuntimeException("Drawing failed " + e);
        }
    }

    public static void draw() {
        Drawing.drawDebug(follower.follower);
    }

    @Override
    public void init_loop() {
        follower.follower.update();
        drawOnlyCurrent();
        telemetryM.addData("posX:",follower.follower.getPose().getX());
        telemetryM.addData("posY:",follower.follower.getPose().getY());
        telemetryM.addData("heading:",follower.follower.getPose().getHeading());
        telemetryM.update();
    }

    @Override
    public void loop() {
        CommandScheduler.getInstance().run();
        // 飞轮调速要每轮执行一次，指令里只改目标值
        robot.shooter.setShooterVelocity(velocityTarget);
        follower.follower.update();
        follower.saveAutoPose();
        draw();
        telemetryM.addData("posX:",follower.follower.getPose().getX());
        telemetryM.addData("posY:",follower.follower.getPose().getY());
        telemetryM.addData("heading:",follower.follower.getPose().getHeading());
        telemetryM.update();
    }

    @Override
    public void start() {
        FieldPose.saveAutoPose(null);
        follower.saveAutoPose();
        follower.follower.activateAllPIDFs();
        CommandScheduler.getInstance().schedule(
                new SequentialCommandGroup(
                        new InstantCommand(() -> velocityTarget = 1480),
                        new WaitCommand(7000),

                        // 发射预载四球
                        new InstantCommand(() -> robot.shooter.turretToDegree(-30)),
                        new InstantCommand(() -> robot.intake.gateOpen()),
                        new InstantCommand(() -> robot.shooter.panelTo(0.32)),
                        new WaitCommand(1500),
                        new InstantCommand(() -> robot.intake.intakeFire(0.7)),
                        new WaitCommand(TOTAL_SHOOT_TIME),

                        new ParallelDeadlineGroup(
                                new WaitCommand(1500),
                                new DriveCurrentToPoint(follower, RED_PARK_4_MID)
                        ),
                        new WaitCommand(500),
                        new DriveCurrentToPoint(follower, RED_PARK_4),

                        new InstantCommand(() -> robot.intake.intakeStop()),
                        new InstantCommand(() -> robot.intake.gateClose()),

                        new InstantCommand(() -> velocityTarget = 0),


                        new WaitCommand(5000),
                        new InstantCommand(this::stop)
                )
        );
    }

    @Override
    public void stop() {
        CommandScheduler.getInstance().reset();
        follower.breakFollowing();
    }
}