package org.firstinspires.ftc.teamcode.subsystems;

import static org.firstinspires.ftc.teamcode.constants.robotConstants.*;

import com.arcrobotics.ftclib.controller.PIDFController;
import com.bylazar.configurables.annotations.Configurable;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.VoltageSensor;
import com.qualcomm.robotcore.util.Range;

/**
 * 让炮台在机器人移动或转向时继续指向给定的场地目标。
 *
 * <p>先读外层的 {@link #update}，看程序怎样算出炮台该转到的角度。
 * 再读 {@link TurretController}，看程序怎样根据编码器反馈调整电机功率。
 * 编码器记录转轴转了多少格，把格数换成角度，就能知道炮台实际指向哪里。
 * TeleOp 的 while 循环每转一圈就是一帧。每帧测一次、算一次、再给一次功率，这叫闭环控制。
 *
 * <p>{@code ManualTeleOp} 读取 Pinpoint 的位置和朝向，由 {@code TargetSelector}
 * 按红蓝方和中线选靶，再把靶点交给这里。飞轮转速和浮板仍由操作手调整。
 *
 * <p>INIT 时调用 {@link #init}。运行时每帧选 {@link #update} 追踪目标，或选 {@link #center} 回中。
 * 两个方法都直接给炮台电机下发功率，并返回供遥测显示的数据。结束时调用 {@link #stop}。
 */
@Configurable
public class AutoAimSubsystem {

    /** 当前帧的遥测数据。同一个对象每帧会清空并重填。 */
    public static class TurretCommand {
        // true 表示目标可追踪。看 aimError 的绝对值，才能知道炮台偏离目标多少度。
        public boolean hasTarget = false;
        public double targetDist = 0.0;        // 机器人到本帧瞄准点的直线距离，单位英寸
        public double targetTurretAngle = 0.0; // 炮台相对车头的目标角，单位度
        public double aimError = 0.0;          // 目标角减去炮台当前角，单位度

        void reset() {
            hasTarget = false;
            targetDist = 0.0;
            targetTurretAngle = 0.0;
            aimError = 0.0;
        }
    }

    /**
     * EMA（指数滑动平均）用新读数和上一帧的平滑值做加权平均。
     * 比如旧值是 10，新读数是 20，alpha 为 0.8，结果就是 {@code 10 + 0.8 * (20 - 10) = 18}。
     * alpha 越大，越快跟随新读数。alpha 越小，越能压住一帧的跳动，也越慢跟上真实变化。
     */
    public static class EmaFilter {
        private double value;
        private boolean init;
        private final double alpha;

        public EmaFilter(double alpha) {
            if (alpha <= 0.0 || alpha > 1.0) throw new IllegalArgumentException("alpha must be in (0,1]");
            this.alpha = alpha;
        }

        public double update(double raw) {
            // 第一帧直接采用读数，避免从 0 开始慢慢追上实际角度。
            if (!init) { value = raw; init = true; }
            else        value += alpha * (raw - value);
            return value;
        }

        public double get() { return value; }
        public void reset() { init = false; value = 0.0; }
        public boolean isInit() { return init; }
    }

    /**
     * 接收炮台的当前角、目标角和车身转动补偿，算出应该给电机多少功率。
     * PID 根据角度误差来修正。前馈根据已知的车身转动或计划的炮台运动提前给出指令。
     */
    @Configurable
    public static class TurretController {

        // P 看现在偏多少，I 看一段时间内累积的误差，D 看误差变化有多快。
        // FTCLib 的 F 项是 kF 乘目标角。这里把库的输出当成角速度指令。
        public static double kP = 12.0, kI = 0.0, kD = 0.5, kF = 0.0001;

        // kS 对应起动时的摩擦，kV 对应持续旋转所需功率，kA 对应加减速所需功率。
        public static double kV = 0.001121, kS = 0.0034708, kA = 0.000005;
        // 根据实测角速度估计惯性冲程。二次项默认是 0，标定后可使用。
        public static double kLinearBraking = 0.061702;
        public static double kQuadraticBraking = 0.0;

        // 自瞄以左转为正。19682 实车左转时原始编码器格数减小，所以这里填 -1。
        // 向左转时如果格数增加，这里填 +1。读角度和发功率都要用同一个方向符号。
        public static int ENCODER_LEFT_SIGN = -1;
        // TurretFullAutoTuner 标定的是“让原始格数增加”所需的电机功率符号。
        public static double POWER_SIGN = 1.0, MAX_POWER = 1.0;
        public static double TUNING_VOLTAGE = 13.84;

        // 角度范围以车头为基准。默认取 robotConstants 中的左右限位，避免炮台过转拉扯线材。
        public static double MIN_SAFE_ANGLE = -TURRET_ABS_RANGE_DEGREE;
        public static double MAX_SAFE_ANGLE = TURRET_ABS_RANGE_DEGREE;
        public static double CENTER_ANGLE = 0.0;
        public static boolean RESET_ENCODER_ON_INIT = false;

        // 分别平滑实测角度、实测角速度和指令角加速度。建控制器时读入这些权重。
        public static double ANGLE_ALPHA = 0.8, VEL_ALPHA = 0.8, ACCEL_ALPHA = 0.15;

        private DcMotorEx motor;
        private HardwareMap hwMap;

        private final PIDFController pidf = new PIDFController(kP, kI, kD, kF);
        private final EmaFilter angleF = new EmaFilter(ANGLE_ALPHA);
        private final EmaFilter velF   = new EmaFilter(VEL_ALPHA);
        private final EmaFilter accelF = new EmaFilter(ACCEL_ALPHA);

        private double lastRawAngle, lastTargetVel;
        private double holdToleranceDeg;
        private long lastVoltTime;
        private double battery = 12.0;

        public void init(HardwareMap hm) {
            hwMap = hm;
            motor = hm.get(DcMotorEx.class, org.firstinspires.ftc.teamcode.constants.robotConfigs.TURRET);
            motor.setDirection(DcMotorSimple.Direction.REVERSE);
            // 清零会把炮台当前位置定为 0°。启用该选项时，INIT 前要把炮台摆向车头。
            if (RESET_ENCODER_ON_INIT) motor.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
            // 此模式下，本类自己决定电机功率，编码器仍用于读取炮台角度。
            motor.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
            motor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
            battery = readBattery();
            pidf.setPIDF(kP, kI, kD, kF);
        }

        /**
         * @param curAngle 炮台实际角度或加入刹车预判后的角度，单位度
         * @param tgtAngle 炮台目标角，单位度，会限制在允许范围内
         * @param ffVel    需要提前补上的角速度，单位度/秒
         * @param dt       帧间隔，单位秒，用于算指令角加速度时限定在 5–100 毫秒
         */
        public void update(double curAngle, double tgtAngle, double ffVel, double dt) {
            dt = clampDt(dt);
            pidf.setPIDF(kP, kI, kD, kF); // 每帧读取最新系数，便于在线调参。
            refVolt();

            tgtAngle = Range.clip(tgtAngle, MIN_SAFE_ANGLE, MAX_SAFE_ANGLE);
            // 车身基本不转、实际角度已经够准时，用零功率刹车，避免为一两格计数反复换向。
            if (holdToleranceDeg > 0 && Math.abs(tgtAngle - lastRawAngle) <= holdToleranceDeg
                    && Math.abs(ffVel) < 2.0) {
                halt();
                pidf.reset();
                accelF.reset();
                lastTargetVel = 0.0;
                return;
            }

            // 先由角度误差算出需要的转速，再加上抵消车身转动的角速度。
            double pidVel   = pidf.calculate(curAngle, tgtAngle);
            double tgtVel   = pidVel + ffVel;
            // 指令加速度 = 这帧和上帧的目标角速度之差 ÷ 时间。平滑后再用于算功率。
            double rawAccel = (tgtVel - lastTargetVel) / dt;
            lastTargetVel = tgtVel;
            double filtAccel = accelF.update(rawAccel);

            // 计划转速超过 0.5 度/秒时，加上对应方向的摩擦补偿，减少静止附近的抖动。
            double ks = Math.abs(tgtVel) > 0.5 ? Math.signum(tgtVel) : 0.0;
            // 把加速、维持转速、克服摩擦三部分相加，得到电机功率指令。
            double pwr = filtAccel * kA + tgtVel * kV + ks * kS;
            // 低于标定电压时放大指令。例如 13.84 V ÷ 12 V 约为 1.15，最终仍受功率上限限制。
            pwr *= TUNING_VOLTAGE / battery;
            // 到达限位后只允许往回转。用刚读到的编码器角度 lastRawAngle 判断，避免滤波延迟。
            if ((lastRawAngle <= MIN_SAFE_ANGLE && pwr < 0) || (lastRawAngle >= MAX_SAFE_ANGLE && pwr > 0)) {
                pwr = 0.0;
            }
            // 先把炮台的左转功率换到原始编码器方向，再换成电机的正负功率。
            motor.setPower(Range.clip(ENCODER_LEFT_SIGN * POWER_SIGN * pwr, -MAX_POWER, MAX_POWER));
        }

        /**
         * 炮台仍在转，若误差要求反向修正或已到目标，就估算沿原方向还会多转几度。
         * 把这段惯性冲程加到当前角度上，再交给 PID，让控制器更早给出反向修正。
         */
        public double predictBraking(double curAngle, double error) {
            double v = velF.get();
            if (Math.signum(error) != Math.signum(v) && Math.abs(v) > 0.5) {
                double d = kLinearBraking * Math.abs(v) + kQuadraticBraking * v * v;
                return curAngle + Math.signum(v) * d;
            }
            return curAngle;
        }

        public void halt() { motor.setPower(0.0); }
        // 先把格数换成度，再统一成相对车头左正右负。例：原始 -45 格约等于左转 16.7°。
        public double rawAngle() {
            return ENCODER_LEFT_SIGN * motor.getCurrentPosition() / TURRET_FULL_RANGE_ENCODER * TURRET_FULL_RANGE_DEGREE;
        }
        public double filtAngle() { return angleF.get(); }
        public double filtVel()   { return velF.get(); }
        public double getBattery(){ return battery; }

        public void stop() {
            motor.setPower(0);
            // 停机后清掉上次误差和滤波值，避免恢复自瞄时继续按上次的方向纠偏。
            pidf.reset();
            angleF.reset(); velF.reset(); accelF.reset();
            lastTargetVel = 0;
        }

        private void updateFilters(double dt) {
            double raw = rawAngle();
            // 实测角速度 = 两帧原始角度之差 ÷ 时间。第一帧先记下角度，速度从第二帧开始估计。
            // 比如 0.02 秒内从 10° 转到 12°，滤波前是 100 度/秒。
            double velocity = angleF.isInit() ? (raw - lastRawAngle) / clampDt(dt) : 0.0;
            angleF.update(raw);
            velF.update(velocity);
            lastRawAngle = raw;
        }

        private void refVolt() {
            long n = System.nanoTime();
            // 两次电压读取相隔至少约 0.25 秒，中间各帧复用最近的电压。
            if (n - lastVoltTime > 250_000_000L) { battery = readBattery(); lastVoltTime = n; }
        }

        private double readBattery() {
            double m = 0;
            for (VoltageSensor s : hwMap.voltageSensor) m = Math.max(m, s.getVoltage());
            // 使用读到的最高电压。缺少有效读数时用标定电压，补偿公式里的分母至少为 8 V。
            return Math.max(8, m > 0 ? m : TUNING_VOLTAGE);
        }

        private static double clampDt(double dt) {
            // 角度差和速度差都要除以时间。计算时统一把分母限制在 5–100 毫秒。
            if (dt < 0.005) return 0.005;
            if (dt > 0.100) return 0.100;
            return dt;
        }
    }

    // 以下方法负责把场地方向换成炮台目标角，再调用上面的电机控制器。

    private final TurretController turret = new TurretController();
    private final TurretCommand cmd = new TurretCommand();
    private long lastTime = 0;

    public void init(HardwareMap hm) {
        turret.init(hm);
    }

    /** 设置到位后停止纠偏的角度误差范围，单位度。默认 0 表示继续纠偏。 */
    public void setHoldToleranceDeg(double toleranceDeg) {
        turret.holdToleranceDeg = toleranceDeg;
    }

    /**
     * 每帧算一次目标角，并按当前角度调整电机功率。
     * 例如靶点在场地方向 90°，车头朝 20°，炮台已经相对车头转了 10°。
     * 炮台当前的场地朝向是 30°，还差 60°，所以相对车头的目标角是 70°。
     *
     * @param robotX     机器人场地 teleOpX 坐标，单位英寸
     * @param robotY     机器人场地 teleOpY 坐标，单位英寸
     * @param headingDeg 车头在场地上的朝向，单位度
     * @param omegaDeg   车头转得多快，单位度/秒
     * @param targetX    本帧要瞄准的场地 teleOpX 坐标，单位英寸
     * @param targetY    本帧要瞄准的场地 teleOpY 坐标，单位英寸
     * @param yawOffset  操作手用方向键加上的角度微调，单位度
     */
    public TurretCommand update(double robotX, double robotY, double headingDeg, double omegaDeg,
                                double targetX, double targetY, double yawOffset) {
        cmd.reset();

        double dt = sampleTurret();

        // 靶点坐标减去机器人坐标，得到从机器人指向靶点的箭头。hypot 求这条箭头的长度。
        double dx = targetX - robotX, dy = targetY - robotY;
        double dist = Math.hypot(dx, dy);
        if (!Double.isFinite(dist) || dist < 0.1) {
            // 两点几乎重合时无法可靠地确定方向，本帧给电机 0 功率。
            turret.halt();
            return cmd;
        }
        cmd.hasTarget = true;
        cmd.targetDist = dist;

        // atan2 用箭头的两个分量判断方向，按逆时针从场地 +teleOpX 轴量角。由弧度转成度后加微调。
        double absTarget = Math.toDegrees(Math.atan2(dy, dx)) + yawOffset;
        // 靶点场地方向减车头方向，得到炮台相对车头应该转到的角度。
        double relTarget = normalizeDeg(absTarget - headingDeg);
        // 炮台不能转整圈。例如从 +150° 到 -150°，必须经过 0°，不能从后面抄近路。
        double error = relTarget - turret.filtAngle();

        cmd.targetTurretAngle = relTarget;
        cmd.aimError = error;

        if (relTarget < TurretController.MIN_SAFE_ANGLE || relTarget > TurretController.MAX_SAFE_ANGLE) {
            // 超限判断用的是炮台相对车头的目标角。超限先回中，下一帧重新计算。
            cmd.hasTarget = false;
            cmd.targetTurretAngle = TurretController.CENTER_ANGLE;
            turret.update(turret.filtAngle(), TurretController.CENTER_ANGLE, 0.0, dt);
            return cmd;
        }

        double predictedAngle = turret.predictBraking(turret.filtAngle(), error);
        // 车头每秒转 +30° 时，炮台相对车头每秒转 -30°，两者在场地上就能互相抵消。
        turret.update(predictedAngle, relTarget, -omegaDeg, dt);
        return cmd;
    }

    public double getCurrentTurretAngle()  { return turret.rawAngle(); }
    public double getFilteredTurretAngle() { return turret.filtAngle(); }
    public double getFilteredTurretVelocity() { return turret.filtVel(); }
    public double getCurrentBatteryVoltage()  { return turret.getBattery(); }

    /**
     * 手柄关闭自瞄时，让炮台回到相对车头的中心角并保持在那里。
     * 此时车头转，炮台也随整车转，所以车身转动补偿给 0。
     */
    public TurretCommand center() {
        cmd.reset();

        double dt = sampleTurret();
        turret.update(turret.filtAngle(), TurretController.CENTER_ANGLE, 0.0, dt);

        cmd.hasTarget = false;
        cmd.targetTurretAngle = TurretController.CENTER_ANGLE;
        return cmd;
    }

    private double sampleTurret() {
        long now = System.nanoTime();
        // 两次采样的时间差原本是纳秒，除以 10 亿换成秒。首帧使用初始值。
        double dt = lastTime == 0 ? 0.0001 : (now - lastTime) / 1e9;
        lastTime = now;
        turret.updateFilters(dt);
        return dt;
    }

    public void stop() {
        turret.stop();
        lastTime = 0;
    }

    /**
     * 加减整圈，把角度差折到 -180° 到 +180°。例如目标 -179°，当前 +179°，
     * 直接相减是 -358°，加上一圈后得到 +2°。实际能否转到目标仍由炮台限位决定。
     */
    private static double normalizeDeg(double a) {
        while (a > 180.0) a -= 360.0;
        while (a < -180.0) a += 360.0;
        return a;
    }
}
