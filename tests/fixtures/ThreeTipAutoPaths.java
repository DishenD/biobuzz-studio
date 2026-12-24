package org.firstinspires.ftc.teamcode.autonomous;
import static com.pedropathing.api.Paths.*;
import com.pedropathing.api.Paths;

import com.pedropathing.api.PoseFactory;
import com.pedropathing.math.Pose;
import com.pedropathing.paths.Path;
import com.pedropathing.paths.interpolator.Interpolator;
import org.firstinspires.ftc.teamcode.pedro.Constants;

public class ThreeTipAutoPaths {

    private final PoseFactory poseFactory = PoseFactory.degrees();
    private final double fastSpeed = 65.0;
    private final double intakeSpeed = 30.0;
    private final double flowerSpeed = 30.0;

    private final Pose start = poseFactory.of(55.4, 8.6, 270);
    private final Pose point1 = poseFactory.of(55.4, 24, 270);
    private final Pose point2 = poseFactory.of(7.4, 23.4, 270);
    private final Pose point3 = poseFactory.of(7.2, 7.1, 270);
    private final Pose point3Shoot = poseFactory.of(16, 16, 225);
    private final Pose point4Control = poseFactory.of(32, 10.2, 0);
    private final Pose point4 = poseFactory.of(59, 10.2, 0);
    private final Pose point5 = poseFactory.of(59.2, 67.3, 0);
    private final Pose point6Control = poseFactory.of(59.2, 126.8, 0);
    private final Pose point6 = poseFactory.of(46.5, 126.8, 105);
    private final Pose point7Flower = poseFactory.of(46.4, 132.8, 90);
    private final Pose point8 = poseFactory.of(46.5, 126.8, 105);
    private final Pose point9Control = poseFactory.of(15.7, 111.2, 270);
    private final Pose point9 = poseFactory.of(22.7, 19.1, 225);
    private final Pose point10 = poseFactory.of(22.3, 47.1, 180);
    private final Pose point11Flower = poseFactory.of(10.6, 46.9, 180);
    private final Pose point12Control = poseFactory.of(44.3, 52.8, 180);
    private final Pose point12 = poseFactory.of(22.5, 18.1, 225);
    private final Pose point13 = poseFactory.of(13, 97, 225);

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
