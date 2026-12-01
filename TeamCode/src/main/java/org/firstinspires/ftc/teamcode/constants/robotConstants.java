package org.firstinspires.ftc.teamcode.constants;

import com.bylazar.configurables.annotations.Configurable;

@Configurable
public class robotConstants {

    public static double TURRET_FULL_RANGE_DEGREE = 240.0; // 120
    public static double TURRET_FULL_RANGE_ENCODER = 650; // 650
    public static double TURRET_ABS_RANGE_DEGREE = 120; // 175
    // VelocityTest 瞄准本方左靶时的自动补偿，单位度。正值让炮台向左多转。
    public static double LEFT_TARGET_AIM_OFFSET_DEG = 3.0;

    public static double RPM_A = -0.0004036439;
    public static double RPM_B =  0.1057019636;
    public static double RPM_C = -1.8999025678;
    public static double RPM_D =  1153.0825835107;

    public static double PANEL_A =  2.39680e-7;
    public static double PANEL_B = -9.05038e-5;
    public static double PANEL_C =  0.015501136306;
    public static double PANEL_D = -0.302168750944;
    public static double PANEL_MIN = 0.22;
    public static double PANEL_MAX = 0.8;

    public static double GATE_OPEN = 0.52;
    public static double GATE_CLOSE = 0.18;
    public static double BLOCK_OPEN = 0.31;
    public static double BLOCK_CLOSE = 0.50;

    public static double L_SHOVEL_UP = 0.13;
    public static double L_SHOVEL_DOWN = 0.95;
    public static double R_SHOVEL_UP = 0.87;
    public static double R_SHOVEL_DOWN = 0.05;
}
