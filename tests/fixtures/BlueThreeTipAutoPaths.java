package org.firstinspires.ftc.teamcode.autonomous;
import static com.pedropathing.api.Paths.*;
import com.pedropathing.api.Paths;

import com.pedropathing.api.PoseFactory;
import com.pedropathing.math.Pose;
import com.pedropathing.paths.Path;
import com.pedropathing.paths.interpolator.Interpolator;
import org.firstinspires.ftc.teamcode.pedro.Constants;

public class BlueThreeTipAutoPaths {

    private final PoseFactory poseFactory = PoseFactory.degrees();
    private final double fastSpeed = 65.0;
    private final double intakeSpeed = 30.0;
    private final double flowerSpeed = 30.0;

    private final Pose start = poseFactory.of(88.6, 135.4, 90);
    private final Pose point1 = poseFactory.of(88.6, 120, 90);
    private final Pose point2 = poseFactory.of(136.6, 120.6, 90);
    private final Pose point3 = poseFactory.of(136.8, 136.9, 90);
    private final Pose point3Shoot = poseFactory.of(128, 128, 45);
    private final Pose point4Control = poseFactory.of(112, 133.8, 180);
    private final Pose point4 = poseFactory.of(85, 133.8, 180);
    private final Pose point5 = poseFactory.of(84.8, 76.7, 180);
    private final Pose point6Control = poseFactory.of(84.8, 17.2, 180);
    private final Pose point6 = poseFactory.of(97.5, 17.2, 285);
    private final Pose point7Flower = poseFactory.of(97.6, 11.2, 270);
    private final Pose point8 = poseFactory.of(97.5, 17.2, 285);
    private final Pose point9Control = poseFactory.of(128.3, 32.8, 90);
    private final Pose point9 = poseFactory.of(121.3, 124.9, 45);
    private final Pose point10 = poseFactory.of(121.7, 96.9, 0);
    private final Pose point11Flower = poseFactory.of(133.4, 97.1, 0);
    private final Pose point12Control = poseFactory.of(99.7, 91.2, 0);
    private final Pose point12 = poseFactory.of(121.5, 125.9, 45);
    private final Pose point13 = poseFactory.of(131, 47, 45);

    public Path path1() {
        return Paths.line(start, point1).constant(point1).with(Constants.foresightConfig.maxPathSpeed.at(fastSpeed));
    }

    public Path path2() {
        return Paths.line(point1, point2).constant(point2).with(Constants.foresightConfig.maxPathSpeed.at(fastSpeed));
    }

    public Path path3() {
        return Paths.line(point2, point3).constant(point3).with(Constants.foresightConfig.maxPathSpeed.at(intakeSpeed));
    }

    public Path path3Shoot() {
        return Paths.line(point3, point3Shoot).linear(point3, point3Shoot).with(Constants.foresightConfig.maxPathSpeed.at(intakeSpeed));
    }

    public Path path4() {
        return Paths.curve(point3Shoot, point4Control, point4).constant(point4).with(Constants.foresightConfig.maxPathSpeed.at(intakeSpeed));
    }

    public Path path5() {
        return Paths.line(point4, point5).constant(point5).with(Constants.foresightConfig.maxPathSpeed.at(fastSpeed));
    }

    public Path path6() {
        return Paths.curve(point5, point6Control, point6).heading(Interpolator.piecewise().until(0.35, Interpolator.constant(point5)).until(1, Interpolator.linear(point5, point6))).with(Constants.foresightConfig.maxPathSpeed.at(fastSpeed));
    }

    public Path path7Flower() {
        return Paths.line(point6, point7Flower).constant(point7Flower).with(Constants.foresightConfig.maxPathSpeed.at(flowerSpeed));
    }

    public Path path8() {
        return Paths.line(point7Flower, point8).linear(point7Flower, point8).with(Constants.foresightConfig.maxPathSpeed.at(fastSpeed));
    }

    public Path path9() {
        return Paths.curve(point8, point9Control, point9).heading(Interpolator.piecewise().until(0.2, Interpolator.linear(point8, point9Control)).until(1, Interpolator.linear(point9Control, point9))).with(Constants.foresightConfig.maxPathSpeed.at(fastSpeed));
    }

    public Path path10() {
        return Paths.line(point9, point10).constant(point10).with(Constants.foresightConfig.maxPathSpeed.at(fastSpeed));
    }

    public Path path11Flower() {
        return Paths.line(point10, point11Flower).constant(point11Flower).with(Constants.foresightConfig.maxPathSpeed.at(flowerSpeed));
    }

    public Path path12() {
        return Paths.curve(point11Flower, point12Control, point12).linear(point11Flower, point12).with(Constants.foresightConfig.maxPathSpeed.at(fastSpeed));
    }

    public Path path13() {
        return Paths.line(point12, point13).constant(point13).with(Constants.foresightConfig.maxPathSpeed.at(fastSpeed));
    }
}
