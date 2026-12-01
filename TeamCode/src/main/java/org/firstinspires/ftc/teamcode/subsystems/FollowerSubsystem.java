package org.firstinspires.ftc.teamcode.subsystems;

import static org.firstinspires.ftc.teamcode.constants.FieldPose.HALF_FIELD_IN;

import com.arcrobotics.ftclib.command.SubsystemBase;
import com.bylazar.telemetry.TelemetryManager;
import com.pedropathing.follower.Follower;
import com.pedropathing.geometry.Pose;
import com.pedropathing.paths.Path;
import com.pedropathing.paths.PathBuilder;
import com.pedropathing.paths.PathChain;
import com.qualcomm.robotcore.hardware.HardwareMap;

import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
import org.firstinspires.ftc.robotcore.external.navigation.Pose2D;
import org.firstinspires.ftc.teamcode.constants.FieldPose;
import org.firstinspires.ftc.teamcode.pedroPathing.Constants;

public class FollowerSubsystem extends SubsystemBase {
    private static FollowerSubsystem instance;
    private TelemetryManager telemetry;
    public  Follower follower;

    public FollowerSubsystem(HardwareMap hardwareMap, TelemetryManager telemetry){
        follower = Constants.createFollower(hardwareMap);
        this.telemetry = telemetry;
        register();
    }

    public static synchronized FollowerSubsystem getInstance(HardwareMap hardwareMap, TelemetryManager telemetry){
        instance = new FollowerSubsystem(hardwareMap, telemetry);
        return instance;
    }

    @Override
    public void periodic() {
        follower.update();
        telemetry.addData("x", follower.getPose().getX());
        telemetry.addData("y", follower.getPose().getY());
        telemetry.addData("heading", Math.toDegrees(follower.getPose().getHeading()));
    }

    public void saveAutoPose() {
        Pose current = follower.getPose();
        double x = current.getX();
        double y = current.getY();
        double heading = current.getHeading();
        if (!Double.isFinite(x) || !Double.isFinite(y) || !Double.isFinite(heading)) return;

        FieldPose.saveAutoPose(new Pose2D(DistanceUnit.INCH, x, y, AngleUnit.RADIANS, heading));

        // 接续给手动的是 Pedro 坐标。下面三行换算成 FTC 坐标供遥测显示。
        telemetry.addData("FTC teleOpX (in)", HALF_FIELD_IN - y);
        telemetry.addData("FTC teleOpY (in)", x - HALF_FIELD_IN);
        telemetry.addData("FTC teleOpH (deg)", AngleUnit.DEGREES.normalize(Math.toDegrees(heading) + 90));
    }

    public void followPath(Path path, boolean holdEnd){
        follower.followPath(path, holdEnd);
    }

    public void followPath(PathChain path, boolean holdEnd){
        follower.followPath(path, holdEnd);
    }

    public void setStartingPose(Pose a){
        follower.setStartingPose(a.copy());
    }

    public Pose getPose(){
        return follower.getPose();
    }

    public boolean isRobotStuck(){
        return follower.isRobotStuck();
    }

    public boolean isBusy(){
        return follower.isBusy();
    }

    public double getCurrentTValue(){
        return follower.getCurrentTValue();
    }

    public PathBuilder pathBuilder(){
        return follower.pathBuilder();
    }

    public void breakFollowing(){ follower.breakFollowing(); }

    public boolean getatParametricEnd(){
        return follower.atParametricEnd();
    }
}
