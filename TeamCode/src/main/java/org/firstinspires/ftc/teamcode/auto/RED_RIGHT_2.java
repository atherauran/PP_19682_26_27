package org.firstinspires.ftc.teamcode.auto;

import static org.firstinspires.ftc.teamcode.constants.AutoConstRed.*  ;
import static org.firstinspires.ftc.teamcode.constants.panelConstants.AUTO_PANEL;
import static org.firstinspires.ftc.teamcode.constants.panelConstants.VELOCITY;


import com.arcrobotics.ftclib.command.CommandScheduler;
import com.arcrobotics.ftclib.command.InstantCommand;
import com.arcrobotics.ftclib.command.ParallelCommandGroup;
import com.arcrobotics.ftclib.command.ParallelDeadlineGroup;
import com.arcrobotics.ftclib.command.SequentialCommandGroup;
import com.arcrobotics.ftclib.command.WaitCommand;
import com.bylazar.configurables.annotations.IgnoreConfigurable;
import com.bylazar.telemetry.PanelsTelemetry;
import com.bylazar.telemetry.TelemetryManager;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;

import org.firstinspires.ftc.teamcode.commands.DriveCurrentToPoint;
import org.firstinspires.ftc.teamcode.subsystems.Drawing;
import org.firstinspires.ftc.teamcode.constants.FieldPose;
import org.firstinspires.ftc.teamcode.subsystems.FollowerSubsystem;
import org.firstinspires.ftc.teamcode.subsystems.Robot;

// 右侧出发：发射预载，花园（左侧发射），左侧花（左侧发射），右侧花（左侧发射）
@Autonomous(name = "右侧出发, 两翻转（常用）")
public class RED_RIGHT_2 extends OpMode {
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
        follower.setStartingPose(RED_START.copy());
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
                        // 发射预载四球
                        new InstantCommand(() -> robot.shooter.turretToDegree(90)),
                        new InstantCommand(() -> robot.intake.gateOpen()),
                        new InstantCommand(() -> robot.shooter.panelTo(AUTO_PANEL)),
                        new InstantCommand(() -> velocityTarget = VELOCITY),
                        new WaitCommand(1500),
                        new InstantCommand(() -> robot.intake.intakeFire(0.7)),
                        new WaitCommand(TOTAL_SHOOT_TIME),
                        new InstantCommand(() -> robot.intake.intakeStop()),
                        new InstantCommand(() -> robot.intake.gateClose()),

                        // 第一次收球: 去花园区收球
                        new DriveCurrentToPoint(follower, RED_INTAKE_GARDEN_PRE),
                        new ParallelDeadlineGroup(
                                new WaitCommand(1100), // 等待吸取时间
                                new InstantCommand(() -> robot.intake.intakeIn()),
                                new DriveCurrentToPoint(follower,
                                        RED_INTAKE_GARDEN_INTAKE).setMaxPower(0.6)
                        ),

                        new WaitCommand(500), // 等待吸取时间

                        // 移动到发射位置
                        new ParallelCommandGroup(
                                new SequentialCommandGroup(
                                        new WaitCommand(400),
                                        new InstantCommand(() -> robot.intake.intakeStop())
                                ),
                                new InstantCommand(() -> robot.shooter.turretToDegree(60)),
                                new DriveCurrentToPoint(follower,
                                        RED_LEFT_SHOOT_CONTROL,
                                        RED_LEFT_SHOOT)
                        ),

                        // 第二次发射, 花园区的球
                        new InstantCommand(() -> robot.shooter.turretToDegree(60)),
                        new InstantCommand(() -> robot.intake.gateOpen()),
                        new InstantCommand(() -> velocityTarget = VELOCITY),
                        new WaitCommand(SHOOTER_READY_TIME),
                        new InstantCommand(() -> robot.intake.intakeFire(0.7)),
                        new WaitCommand(TOTAL_SHOOT_TIME),
                        new InstantCommand(() -> robot.intake.intakeStop()),
                        new InstantCommand(() -> robot.intake.gateClose()),

                        // 左侧 flower 中的球
                        new ParallelCommandGroup(
                                new InstantCommand(() -> robot.intake.intakeIn()),
                                new DriveCurrentToPoint(follower,
                                        LEFT_FLOWER_INTAKE_PRE_C,
                                        LEFT_FLOWER_INTAKE_PRE),
                                new InstantCommand(() -> robot.intake.shovelDown())
                        ),

                        new ParallelDeadlineGroup(
                                new WaitCommand(1500),
                                new InstantCommand(() -> robot.intake.intakeIn()),
                                new DriveCurrentToPoint(follower,
                                        LEFT_FLOWER_INTAKE)
                        ),

                        new ParallelDeadlineGroup(
                                new WaitCommand(1200),
                                new SequentialCommandGroup(
                                        new DriveCurrentToPoint(follower, LEFT_FLOWER_INTAKE_2),
                                        new WaitCommand(300),
                                        new DriveCurrentToPoint(follower, LEFT_FLOWER_INTAKE)
                                )
                        ),

                        new ParallelCommandGroup(
                                new SequentialCommandGroup(
                                        new WaitCommand(700),
                                        new InstantCommand(() -> robot.intake.intakeStop()),
                                        new InstantCommand(() -> robot.intake.shovelUp())
                                ),
                                new InstantCommand(() -> robot.shooter.turretToDegree(60)),
                                new DriveCurrentToPoint(follower, RED_LEFT_SHOOT)
                        ),

                        new InstantCommand(() -> robot.shooter.turretToDegree(60)),
                        new InstantCommand(() -> robot.intake.gateOpen()),
                        new InstantCommand(() -> velocityTarget = VELOCITY),
                        new WaitCommand(SHOOTER_READY_TIME),
                        new InstantCommand(() -> robot.intake.intakeFire(0.7)),
                        new WaitCommand(TOTAL_SHOOT_TIME),
                        new InstantCommand(() -> robot.intake.intakeStop()),
                        new InstantCommand(() -> robot.intake.gateClose()),

                        // 右侧 flower
                        new ParallelCommandGroup(
                                new InstantCommand(() -> robot.intake.intakeIn()),
                                new DriveCurrentToPoint(follower, RIGHT_FLOWER_INTAKE_PRE),
                                new SequentialCommandGroup(
                                        new WaitCommand(500),
                                        new InstantCommand(() -> robot.intake.shovelDown())
                                )
                        ),

                        new ParallelDeadlineGroup(
                                new WaitCommand(1500),
                                new InstantCommand(() -> robot.intake.intakeIn()),
                                new DriveCurrentToPoint(follower,
                                        RIGHT_FLOWER_INTAKE)
                        ),

                        new ParallelDeadlineGroup(
                                new WaitCommand(1200),
                                new SequentialCommandGroup(
                                        new DriveCurrentToPoint(follower, RIGHT_FLOWER_INTAKE_2),
                                        new WaitCommand(300),
                                        new DriveCurrentToPoint(follower, RIGHT_FLOWER_INTAKE)
                                )
                        ),

                        new ParallelCommandGroup(
                                new SequentialCommandGroup(
                                        new WaitCommand(700),
                                        new InstantCommand(() -> robot.intake.intakeStop()),
                                        new InstantCommand(() -> robot.intake.shovelUp())
                                ),
                                new InstantCommand(() -> robot.shooter.turretToDegree(60)),
                                new DriveCurrentToPoint(follower, RED_LEFT_SHOOT)
                        ),

                        new InstantCommand(() -> robot.shooter.turretToDegree(60)),
                        new InstantCommand(() -> robot.intake.gateOpen()),
                        new InstantCommand(() -> velocityTarget = VELOCITY),
                        new WaitCommand(SHOOTER_READY_TIME),
                        new InstantCommand(() -> robot.intake.intakeFire(0.7)),
                        new WaitCommand(TOTAL_SHOOT_TIME),
                        new InstantCommand(() -> robot.intake.intakeStop()),
                        new InstantCommand(() -> robot.intake.gateClose()),

                        // 停靠
                        new InstantCommand(() -> velocityTarget = 0),
//                        new DriveCurrentToPoint(follower, RED_PARK_1),
                        new DriveCurrentToPoint(follower, RED_PARK_C, RED_PARK_2),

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