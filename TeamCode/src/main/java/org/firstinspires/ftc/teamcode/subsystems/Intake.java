package org.firstinspires.ftc.teamcode.subsystems;

import static org.firstinspires.ftc.teamcode.constants.robotConfigs.*;
import static org.firstinspires.ftc.teamcode.constants.robotConstants.*;

import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.Servo;

public class Intake {
    private DcMotorEx intake;
    private Servo Gate, Block_Gate, leftShovel, rightShovel;

    public void init(HardwareMap hardwareMap) {
        intake = hardwareMap.get(DcMotorEx.class, INTAKE);
        Gate = hardwareMap.get(Servo.class, GATE);
        Block_Gate = hardwareMap.get(Servo.class, BLOCK_GATE);
        intake.setDirection(DcMotorEx.Direction.FORWARD);

        leftShovel = hardwareMap.get(Servo.class, LEFT_FLOWER_GATE);
        rightShovel = hardwareMap.get(Servo.class, RIGHT_FLOWER_GATE);
    }

    public void intakeIn() {
        intake.setPower(1);
    }

    public void intakeIn(double power) {
        intake.setPower(power);
    }

    public void intakeFire(double power) {
        intake.setPower(power);
    }

    public void intakeInSlow() {
        intake.setPower(0.35);
    }

    public void intakeOut() {
        intake.setPower(-1);
    }

    public void intakeOut(double power) {
        intake.setPower(-power);
    }

    public void intakeStop() {
        intake.setPower(0);
    }

    public void gateOpen() {
        Gate.setPosition(GATE_OPEN);
        Block_Gate.setPosition(BLOCK_OPEN);
    }

    public void gateClose() {
        Gate.setPosition(GATE_CLOSE);
        Block_Gate.setPosition(BLOCK_CLOSE);
    }

    // 双铲舵机一起下放。
    public void shovelDown() {
        leftShovel.setPosition(L_SHOVEL_DOWN);
        rightShovel.setPosition(R_SHOVEL_DOWN);
    }

    // 双铲舵机一起抬起。
    public void shovelUp() {
        leftShovel.setPosition(L_SHOVEL_UP);
        rightShovel.setPosition(R_SHOVEL_UP);
    }
}
