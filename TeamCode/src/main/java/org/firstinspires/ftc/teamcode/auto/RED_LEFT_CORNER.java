package org.firstinspires.ftc.teamcode.auto;

import static org.firstinspires.ftc.teamcode.constants.AutoConstRed.RED_PARK_1;
import static org.firstinspires.ftc.teamcode.constants.AutoConstRed.RED_START_2;
import static org.firstinspires.ftc.teamcode.constants.AutoConstRed.RED_START_CORNER;
import static org.firstinspires.ftc.teamcode.constants.AutoConstRed.TOTAL_SHOOT_TIME;
import static org.firstinspires.ftc.teamcode.constants.panelConstants.AUTO_PANEL;
import static org.firstinspires.ftc.teamcode.constants.panelConstants.VELOCITY;

import com.arcrobotics.ftclib.command.CommandScheduler;
import com.arcrobotics.ftclib.command.InstantCommand;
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

// 左侧出发：发射预载，等待，停靠
@Autonomous(name = "左侧出发, 25s后停靠左侧")
public class RED_LEFT_CORNER extends OpMode {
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
        follower.setStartingPose(RED_START_CORNER.copy());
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
                        new WaitCommand(25000),

                        // 停靠
                        new DriveCurrentToPoint(follower, RED_PARK_1),
//                        new DriveCurrentToPoint(follower, RED_PARK_2),

                        new WaitCommand(100),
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