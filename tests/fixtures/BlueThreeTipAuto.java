package org.firstinspires.ftc.teamcode.autonomous;

import com.bylazar.telemetry.PanelsTelemetry;
import com.bylazar.telemetry.TelemetryManager;
import com.pedropathing.follower.Follower;
import com.pedropathing.math.Pose;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.teamcode.pedro.Constants;
import org.firstinspires.ftc.teamcode.subsystems.FlowerServo;
import org.firstinspires.ftc.teamcode.subsystems.Gate;
import org.firstinspires.ftc.teamcode.subsystems.Hood;
import org.firstinspires.ftc.teamcode.subsystems.Intake;
import org.firstinspires.ftc.teamcode.subsystems.Shooter;
import org.firstinspires.ftc.teamcode.subsystems.Transfer;


@Autonomous(name = "Blue Three Tip Auto")
public class BlueThreeTipAuto extends OpMode {

    private Follower follower;
    private Pose startPose = new Pose(88.6, 135.4, Math.toRadians(90));
    private BlueThreeTipAutoPaths paths = new BlueThreeTipAutoPaths();
    private int pathState = 0;
    private TelemetryManager telemetryM;
    private Shooter shooter;
    private Intake intake;
    private Hood hood;
    private Gate gate;
    private FlowerServo flowerServo;
    private Transfer transfer;
    private ElapsedTime timer = new ElapsedTime();
    private double shootRPM = 3200;
    private double idleRPM = 1500;
    private double wigglePower = 0.08;
    private double wiggleTime = 0.1;
    private double shootTime = 2.5;
    private double turnHeading = 180;

    @Override
    public void init() {
        follower = Constants.create(hardwareMap);
        follower.setPose(startPose);
        telemetryM = PanelsTelemetry.INSTANCE.getTelemetry();
        shooter = new Shooter(hardwareMap, telemetryM);
        shooter.setTargetRPM(idleRPM);
        intake = new Intake(hardwareMap, telemetryM);
        hood = new Hood(hardwareMap, telemetryM);
        gate = new Gate(hardwareMap, telemetryM);
        transfer = new Transfer(hardwareMap, telemetryM);
        flowerServo = new FlowerServo(hardwareMap, telemetryM);
        gate.closed();
        hood.high();
        flowerServo.up();
        shooter.setPIDF(50, 17.3);
        shooter.setBangGap(150);
    }

    @Override
    public void loop() {
        follower.update();
        shooter.periodic();
        switch (pathState) {
            case 0:
                shooter.start();
                follower.follow(paths.path1());
                pathState = 1;
                break;

            case 1:
                if (!follower.isBusy()) {
                    follower.follow(paths.path2());
                    timer.reset();
                    pathState = 2;
                }
                break;

            case 2:
                if (!follower.isBusy() || timer.seconds() > 3.0) {
                    follower.follow(paths.path3());
                    intake.start();
                    transfer.start();
                    shooter.setTargetRPM(shootRPM);
                    timer.reset();
                    pathState = 3;
                }
                break;

            case 3:
                if (!follower.isBusy() || timer.seconds() > 2.0) {
                    follower.follow(paths.path3Shoot());
                    pathState = 4;
                }
                break;

            case 4:
                if (!follower.isBusy()) {
                    intake.start();
                    transfer.start();
                    gate.open();
                    timer.reset();
                    pathState = 5;
                }
                break;

            case 5:
                if (timer.seconds() > shootTime) {
                    gate.closed();
                    shooter.setTargetRPM(idleRPM);
                    follower.hold(follower.pose().withHeading(Math.toRadians(turnHeading)));
                    timer.reset();
                    pathState = 6;
                }
                break;

            case 6:
                if (Math.abs(AngleUnit.normalizeDegrees(Math.toDegrees(follower.pose().heading()) - turnHeading)) < 5 || timer.seconds() > 1.5) {
                    follower.follow(paths.path4());
                    timer.reset();
                    pathState = 7;
                }
                break;

            case 7:
                if (!follower.isBusy() || timer.seconds() > 3.0) {
                    follower.follow(paths.path5());
                    pathState = 8;
                }
                break;

            case 8:
                if (!follower.isBusy()) {
                    intake.stop();
                    transfer.stop();
                    follower.follow(paths.path6());
                    shooter.setTargetRPM(shootRPM);
                    pathState = 9;
                }
                break;

            case 9:
                if (!follower.isBusy()) {
                    intake.start();
                    transfer.start();
                    gate.open();
                    timer.reset();
                    pathState = 10;
                }
                break;

            case 10:
                if (timer.seconds() > shootTime) {
                    gate.closed();
                    shooter.setTargetRPM(idleRPM);
                    follower.follow(paths.path7Flower());
                    flowerServo.down();
                    timer.reset();
                    pathState = 11;
                }
                break;

            case 11:
                if (!follower.isBusy() || timer.seconds() > 2.5) {
                    timer.reset();
                    pathState = 12;
                }
                break;

            case 12:
                if (timer.seconds() <= 1.0) {
                    if ((int) (timer.seconds() / wiggleTime) % 2 == 0) {
                        follower.manual(0, 0, wigglePower);
                    } else {
                        follower.manual(0, 0, -wigglePower);
                    }
                } else {
                    intake.stop();
                    transfer.stop();
                    follower.follow(paths.path8());
                    shooter.setTargetRPM(shootRPM);
                    timer.reset();
                    pathState = 13;
                }
                break;

            case 13:
                if (timer.seconds() > 0.5) {
                    flowerServo.up();
                }
                if (!follower.isBusy() && timer.seconds() > 0.5) {
                    intake.start();
                    transfer.start();
                    gate.open();
                    timer.reset();
                    pathState = 14;
                }
                break;

            case 14:
                if (timer.seconds() > shootTime) {
                    gate.closed();
                    follower.follow(paths.path9());
                    pathState = 15;
                }
                break;

            case 15:
                if (!follower.isBusy()) {
                    intake.start();
                    transfer.start();
                    gate.open();
                    timer.reset();
                    pathState = 16;
                }
                break;

            case 16:
                if (timer.seconds() > shootTime) {
                    gate.closed();
                    shooter.setTargetRPM(idleRPM);
                    follower.follow(paths.path10());
                    flowerServo.down();
                    pathState = 17;
                }
                break;

            case 17:
                if (!follower.isBusy()) {
                    follower.follow(paths.path11Flower());
                    timer.reset();
                    pathState = 18;
                }
                break;

            case 18:
                if (!follower.isBusy() || timer.seconds() > 2.5) {
                    timer.reset();
                    pathState = 19;
                }
                break;

            case 19:
                if (timer.seconds() <= 1.0) {
                    if ((int) (timer.seconds() / wiggleTime) % 2 == 0) {
                        follower.manual(0, 0, wigglePower);
                    } else {
                        follower.manual(0, 0, -wigglePower);
                    }
                } else {
                    intake.stop();
                    transfer.stop();
                    follower.follow(paths.path12());
                    shooter.setTargetRPM(shootRPM);
                    timer.reset();
                    pathState = 20;
                }
                break;

            case 20:
                if (timer.seconds() > 0.5) {
                    flowerServo.up();
                }
                if (!follower.isBusy() && timer.seconds() > 0.5) {
                    intake.start();
                    transfer.start();
                    gate.open();
                    timer.reset();
                    pathState = 21;
                }
                break;

            case 21:
                if (timer.seconds() > shootTime) {
                    intake.stop();
                    transfer.stop();
                    shooter.stop();
                    gate.closed();
                    follower.follow(paths.path13());
                    pathState = 22;
                }
                break;

        }

        telemetryM.addData("Path State", pathState);
        telemetryM.addData("Y", follower.pose().y());
        telemetryM.addData("X", follower.pose().x());
        telemetryM.update(telemetry);
    }
}
