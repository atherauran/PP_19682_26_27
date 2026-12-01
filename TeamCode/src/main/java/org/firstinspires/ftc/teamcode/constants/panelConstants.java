package org.firstinspires.ftc.teamcode.constants;

import com.bylazar.configurables.annotations.Configurable;

@Configurable
public class panelConstants {
    // 第一步：空转运行 Flywheel Feedforward Test，把屏幕上测出的 kS、kV 填在这里。
    // kS 是克服摩擦的电压。kV 表示转速每提高 1 tick/s 要多给多少伏。
    public static double SHOOTER_KS = 2.5;
    public static double SHOOTER_KV = 0.00375;
    // 第二步：在 VelocityTest 里调 kP。如果比目标慢 100 ticks/s，当前值会补 0.36 V。
    // kV 和 kP 的初值来自原程序按 12 V 换算，最终值要用这台车测。
    public static double SHOOTER_KP = 0.015;

    public static double VELOCITY_TOR = 20;

    public static double VELOCITY = 1460;
    public static double POSITION = 0.30;
    public static double FIRE_POWER = 0.9;
    public static double AUTO_PANEL = 0.04;
}
