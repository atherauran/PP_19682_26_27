package org.firstinspires.ftc.teamcode.subsystems;

import static org.firstinspires.ftc.teamcode.constants.panelConstants.*;
import static org.firstinspires.ftc.teamcode.constants.robotConfigs.*;
import static org.firstinspires.ftc.teamcode.constants.robotConstants.*;

import com.bylazar.configurables.annotations.Configurable;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.hardware.VoltageSensor;
import com.qualcomm.robotcore.util.ElapsedTime;
import com.qualcomm.robotcore.util.Range;

@Configurable
public class Shooter {
    public DcMotorEx leftShooter;
    public DcMotorEx rightShooter;
    public DcMotorEx turret;
    public Servo panel;

    public static double targetVelocity = 0;
    public static double targetPanel = 0;

    // 每行是 {距离（英寸）, 飞轮转速（ticks/s）}，浮板在 0.30 时实测。
    private static final double[][] FLYWHEEL_DISTANCE_TABLE = {
            {24.822, 1280}, {30.016, 1280}, {34.36, 1320}, {39.5878, 1320},
            {43.345, 1360}, {46.633, 1360}, {50.15, 1380}, {55.52, 1440}
    };

    // 刚启动时两边都是 0 很正常。先给小功率起转，最多等半秒看到编码器读数。
    private static final double START_POWER_LIMIT = 0.20;
    private static final double FEEDBACK_TIMEOUT_SECONDS = 0.50;
    private final ElapsedTime feedbackTimer = new ElapsedTime();
    private int flywheelDirection; // 1 正转，-1 反转，0 关闭
    private boolean sawSpeed; // 是否已看到目标速度
    private boolean feedbackFault; // 反馈故障
    private Iterable<VoltageSensor> batterySensors;
    // 保存同一轮控制的数据，标定时才能把速度和它对应的电压配成一组。
    public double batteryVolts, appliedFlywheelVolts, flywheelSpeed;

    public void init(HardwareMap hardwareMap) {
        batterySensors = hardwareMap.voltageSensor;
        leftShooter = hardwareMap.get(DcMotorEx.class, LEFT_SHOOTER);
        rightShooter = hardwareMap.get(DcMotorEx.class, RIGHT_SHOOTER);
        turret = hardwareMap.get(DcMotorEx.class, TURRET);
        panel = hardwareMap.get(Servo.class, PANEL);

        // 我们自己读编码器、算功率。这个模式仍能读转速，只关闭 Hub 给每台电机单独调速的功能。
        leftShooter.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        rightShooter.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);

        turret.setMode(DcMotor.RunMode.RUN_USING_ENCODER);

        leftShooter.setDirection(DcMotorSimple.Direction.FORWARD);
        rightShooter.setDirection(DcMotorSimple.Direction.REVERSE);

        turret.setDirection(DcMotorSimple.Direction.REVERSE);

        leftShooter.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);
        rightShooter.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);

        turret.setPositionPIDFCoefficients(15);

        shooterStop();
    }

    public void reset() {
        turret.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
        turret.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        turret.setPower(0);
    }

    public void setShooterVelocity(double velocity) {
        if (velocity == 0 || !Double.isFinite(velocity)) {
            shooterStop();
            return;
        }
        updateFlywheels(velocity, 0);
    }

    public static double flywheelVelocityForDistance(double distanceIn) {
        if (!Double.isFinite(distanceIn)) return Double.NaN;
        if (distanceIn <= FLYWHEEL_DISTANCE_TABLE[0][0]) return FLYWHEEL_DISTANCE_TABLE[0][1];
        for (int i = 1; i < FLYWHEEL_DISTANCE_TABLE.length; i++) {
            double[] near = FLYWHEEL_DISTANCE_TABLE[i - 1];
            double[] far = FLYWHEEL_DISTANCE_TABLE[i];
            if (distanceIn <= far[0]) {
                // 距离走到两个实测点之间的几成，转速就增加两点转速差的几成。
                double fraction = (distanceIn - near[0]) / (far[0] - near[0]);
                return near[1] + fraction * (far[1] - near[1]);
            }
        }
        return FLYWHEEL_DISTANCE_TABLE[FLYWHEEL_DISTANCE_TABLE.length - 1][1];
    }

    // 标定时只给固定电压，让飞轮自己达到稳定速度；测速断线保护和比赛时相同。
    public void setFlywheelTestVoltage(double volts) {
        if (volts > 0 && Double.isFinite(volts)) updateFlywheels(0, volts);
        else shooterStop();
    }

    private void updateFlywheels(double velocity, double testVolts) {
        int direction = velocity < 0 ? -1 : 1;
        if (flywheelDirection != direction) {
            flywheelDirection = direction;
            sawSpeed = false;
            feedbackTimer.reset();
        }

        double target = Math.abs(velocity);
        flywheelSpeed = getShooterVelocity();
        double actual = flywheelSpeed * direction; // 沿目标方向的速度大小
        batteryVolts = readBatteryVolts();
        boolean measuring = testVolts > 0;
        double baseVolts = measuring ? testVolts : SHOOTER_KS + SHOOTER_KV * target;
        double power = 0;
        if (!feedbackFault && batteryVolts > 0) {
            double minSpeed = measuring ? 20.0 : Math.min(20.0, target * 0.1);
            if (actual > 0 && actual >= minSpeed) {
                sawSpeed = true;
                feedbackTimer.reset();
                // 先给维持目标速度的电压，再按速度差补一点。标定时只测基础电压和速度的关系。
                double volts = baseVolts;
                if (!measuring) volts += SHOOTER_KP * (target - actual);
                // 例如要给 6 V：电池 12 V 时输出 50%，电池 10 V 时输出 60%。
                power = volts / batteryVolts;
            } else if (feedbackTimer.seconds() >= FEEDBACK_TIMEOUT_SECONDS) {
                // 两边都没有有效读数已达半秒：保持停机，直到操作者关闭飞轮再开启。
                feedbackFault = true;
            } else if (!sawSpeed) {
                power = Math.min(baseVolts / batteryVolts, START_POWER_LIMIT);
            }
            // 运行中两边读数同时消失时，本轮功率就是 0。半秒内恢复读数可继续调速。
        }
        // 两台始终收到同一个逻辑功率。右电机装反所需的转向已在 init 中设置。
        power = Double.isFinite(power) ? direction * Range.clip(power, 0, 1) : 0;
        appliedFlywheelVolts = power * batteryVolts;
        leftShooter.setPower(power);
        rightShooter.setPower(power);
    }

    private double readBatteryVolts() {
        for (VoltageSensor sensor : batterySensors) {
            double volts = sensor.getVoltage();
            // 排除掉线或明显错误的 12 V 电池读数，避免拿它当除数。
            if (volts >= 6 && volts <= 16) return volts;
        }
        return 0;
    }

    public double getShooterVelocity() {
        // 每轮读两边。例：左 1800、右 0，用 1800；左 0、右 1800，也用 1800。
        // 两边都有读数时，用沿目标方向较快的一边，避免接触不良的低读数把功率拉高。
        double left = leftShooter.getVelocity();
        double right = rightShooter.getVelocity();
        if (!Double.isFinite(left)) left = 0;
        if (!Double.isFinite(right)) right = 0;
        if (flywheelDirection > 0) return Math.max(0, Math.max(left, right));
        if (flywheelDirection < 0) return Math.min(0, Math.min(left, right));
        // 关闭后飞轮可能还在滑行，界面仍显示实际读数及方向。
        return Math.abs(left) >= Math.abs(right) ? left : right;
    }

    public void shooterHold() {
        setShooterVelocity(800);
    }

    public void shooterStop() {
        flywheelDirection = 0;
        sawSpeed = false;
        feedbackFault = false;
        appliedFlywheelVolts = 0;
        leftShooter.setPower(0);
        rightShooter.setPower(0);
    }

    public boolean hasFlywheelFeedbackFault() {
        return feedbackFault;
    }

    public void turretRotateLeft() {
        turret.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        turret.setPower(0.5);
    }

    public void turretRotateRight() {
        turret.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        turret.setPower(-0.5);
    }

    public void turretRotateStop() {
        turret.setPower(0);
    }

    public void setShooter(double panel, double velocity) {
        panelTo(Range.clip(panel, PANEL_MIN, PANEL_MAX));
        setShooterVelocity(velocity);
    }

    public void setShooterByDis(double distance) {
        targetVelocity = f(RPM_A, RPM_B, RPM_C, RPM_D, distance);
        targetPanel = f(PANEL_A, PANEL_B, PANEL_C, PANEL_D, distance);
        setShooter(Range.clip(targetPanel, PANEL_MIN, PANEL_MAX), targetVelocity);
    }

    public void setShooterByDis(double distance, double VelocityCorrection, double panelCorrection) {
        targetVelocity = f(RPM_A, RPM_B, RPM_C, RPM_D, distance) + VelocityCorrection;
        targetPanel = f(PANEL_A, PANEL_B, PANEL_C, PANEL_D, distance) + panelCorrection;
        setShooter(Range.clip(targetPanel, PANEL_MIN, PANEL_MAX), targetVelocity);
    }


    public void setShooterByDisShow(double distance, double VelocityCorrection, double panelCorrection) {
        targetVelocity = f(RPM_A, RPM_B, RPM_C, RPM_D, distance) + VelocityCorrection;
        targetPanel = f(PANEL_A, PANEL_B, PANEL_C, PANEL_D, distance) + panelCorrection;
    }

    public double calculateIntakePower() {
        double v = targetVelocity;
        if (v < 1540.0) return 1;
        if (v < 1720.0) return 0.85;
        if (v < 1800.0) return 0.85;//0.75
        return 0.75;//0.65
    }

    public double f(double a, double b, double c, double d, double x) {
        return a * Math.pow(x, 3) + b * Math.pow(x, 2) + c * x + d;
    }

    public int getTurretPosition() {
        return turret.getCurrentPosition();
    }

    public double getTurretDegree() {
        return getTurretPosition() / TURRET_FULL_RANGE_ENCODER * TURRET_FULL_RANGE_DEGREE;
    }

    public void turretToDegree(double degree) {
        int position = (int) (degree * TURRET_FULL_RANGE_ENCODER / TURRET_FULL_RANGE_DEGREE);
        turret.setTargetPosition(position);
        turret.setMode(DcMotor.RunMode.RUN_TO_POSITION);
        turret.setPower(1);
    }

    public void panelTo(double pos) {
        panel.setPosition(pos);
    }
}
