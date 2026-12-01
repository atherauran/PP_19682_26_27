package org.firstinspires.ftc.teamcode.subsystems;

import static org.firstinspires.ftc.teamcode.constants.FieldPose.HALF_FIELD_IN;

import com.bylazar.configurables.annotations.Configurable;

import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
import org.firstinspires.ftc.robotcore.external.navigation.Pose2D;

/** 使用 Pedro 场地坐标按联盟和 teleOpY 中线选择 BIOBUZZ 靶点。 */
@Configurable
public final class TargetSelector {
    public static double RED_X = 58.0, RED_LEFT_Y = 86.75, RED_RIGHT_Y = 54.75;
    public static double BLUE_X = 84.0, BLUE_LEFT_Y = 54.0, BLUE_RIGHT_Y = 88.0;
    public static double MID = HALF_FIELD_IN;

    private TargetSelector() {}

    public static boolean isLeftTarget(double robotYIn, boolean red) {
        // 红方左靶在高 Y 半场，蓝方左靶在低 Y 半场。
        boolean highY = robotYIn > MID;
        return red ? highY : !highY;
    }

    public static Pose2D getTarget(double robotYIn, boolean red) {
        boolean left = isLeftTarget(robotYIn, red);
        double fieldX;
        double fieldY;
        if (red) {
            fieldX = RED_X;
            fieldY = left ? RED_LEFT_Y : RED_RIGHT_Y;
        } else {
            fieldX = BLUE_X;
            fieldY = left ? BLUE_LEFT_Y : BLUE_RIGHT_Y;
        }
        return new Pose2D(DistanceUnit.INCH, fieldX, fieldY, AngleUnit.RADIANS, 0.0);
    }
}
