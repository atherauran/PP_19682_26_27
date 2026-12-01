package org.firstinspires.ftc.teamcode.constants;

import com.bylazar.configurables.annotations.Configurable;

import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
import org.firstinspires.ftc.robotcore.external.navigation.Pose2D;

/** 场地尺寸、手动摆位和自动留下的位姿，统一使用 Pedro 坐标。 */
@Configurable
public final class FieldPose {
    public static final double FIELD_SIZE_IN = 141.5;
    public static final double HALF_FIELD_IN = FIELD_SIZE_IN / 2.0;

    // 可在 Panels 修改。teleOpX/teleOpY 是英寸，teleOpH 是车头的实际角度，单位为度。
    public static volatile double teleOpX = 70.05;
    public static volatile double teleOpY = 9.0;
    public static volatile double teleOpH = 90.0;

    // 一份 Pose2D 同时保存这一帧的 teleOpX、teleOpY、teleOpH。null 表示手动用默认摆位。
    private static Pose2D autoPose;

    private FieldPose() {}

    public static Pose2D configuredStart() {
        return new Pose2D(DistanceUnit.INCH, teleOpX, teleOpY, AngleUnit.DEGREES, teleOpH);
    }

    public static synchronized void saveAutoPose(Pose2D pose) {
        autoPose = pose;
    }

    /** START 时取走本次自动的最新位姿，后续单独练习会回到默认摆位。 */
    public static Pose2D takeTeleOpStart() {
        Pose2D start = takeAutoPose();
        return start == null ? configuredStart() : start;
    }

    /** 取走自动末位。没有自动末位时返回 null。 */
    public static synchronized Pose2D takeAutoPose() {
        Pose2D start = autoPose;
        autoPose = null;
        return start;
    }
}
