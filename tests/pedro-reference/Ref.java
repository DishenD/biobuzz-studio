// Runs the REAL com.pedropathing:core:3.0.1 jar and records what it outputs, so the TypeScript port can be checked against it.
import com.pedropathing.algorithm.*; import com.pedropathing.api.Paths; import com.pedropathing.controllers.Controller; import com.pedropathing.drivetrain.*; import com.pedropathing.localization.MotionState; import com.pedropathing.math.*; import com.pedropathing.paths.*; import com.pedropathing.paths.interpolator.Interpolator; import java.util.*;
public class Ref {
  static class D implements Drivetrain {
    double[] w(DrivePowers p) { double f = p.forward(), s = p.strafe(), t = p.turn(); return new double[]{f - s - t, f + s + t, f + s - t, f - s + t}; }
    public double maxScaling(DrivePowers c, DrivePowers d) { double l = 1; double[] a = w(c), b = w(d); for (int i = 0; i < 4; i++) { if (Math.abs(b[i]) < 1e-9) continue; double t1 = (1 - a[i]) / b[i], t2 = (-1 - a[i]) / b[i]; if (t1 >= 0 && t1 < l) l = t1; if (t2 >= 0 && t2 < l) l = t2; } return Math.max(0, Math.min(1, l)); }
    public void drive(DrivePowers p, boolean m) {} public void stop() {} public void stop(boolean b) {} public Map<String, Object> debug() { return new HashMap<>(); }
    public double interpolateVelocity(double x, double y, double t) { return 1.0 / (Math.abs(Math.cos(t)) / x + Math.abs(Math.sin(t)) / y); }
  }
  static ForesightConfig cfg(int v) { return new ForesightConfig(c -> {
    c.forwardTranslational.set(Controller.piecewise(Controller.proportional(0.1685284839288914)).put(2.5, Controller.proportional(0.45613172393241036)));
    c.strafeTranslational.set(Controller.piecewise(Controller.proportional(0.23983797570763796)).put(2.5, Controller.proportional(0.6491348333148451)));
    c.coast.set(Controller.proportionalFeedforward(0.013946250871510668)); c.brake.set(Controller.proportionalFeedforward(0.011854313240784068)); c.headingFeedback.set(Controller.proportional(6.696369875781155));
    c.headingBrakeCoefficients.set(Vector2D.cartesian(0.07083744561529191, 0.004634755560512017)); c.linearBrakeCoefficients.set(Matrix.diag(0.14455711142524671, 0.10534322764899048)); c.quadraticBrakeCoefficients.set(Matrix.diag(8.44095155824085E-4, 0.0011522514157036611));
    c.maxAchievableForwardVelocity.set(74.64282609860831); c.maxAchievableStrafeVelocity.set(59.22447050927069); c.naturalForwardDeceleration.set(32.303266290221046); c.naturalStrafeDeceleration.set(61.95187301515776); c.holdPointTranslationalScaling.set(0.3); c.holdPointHeadingScaling.set(0.25);
    if (v == 0) c.maxPathSpeed.set(30.0); if (v == 1) c.maxPathSpeed.set(0.4); if (v == 2) { c.cosineScale.set(true); c.maxDecelerationScale.set(0.8); c.maxAccelerationConstraint.set(80.0); } if (v == 3) c.maxVelocityConstraint.set(25.0); }); }
  public static void main(String[] a) {
    Random r = new Random(7); StringBuilder o = new StringBuilder("["); D d = new D();
    for (int n = 0; n < 800; n++) {
      int v = n % 4, kind = r.nextInt(3), hk = r.nextInt(5); boolean two = r.nextInt(4) == 0; double[] p = new double[10]; for (int i = 0; i < 10; i++) p[i] = 5 + 134 * r.nextDouble();
      double h0 = 360 * r.nextDouble(), h1 = 360 * r.nextDouble();
      Vector2D A = Vector2D.cartesian(p[0], p[1]), B = Vector2D.cartesian(p[2], p[3]), C = Vector2D.cartesian(p[4], p[5]), E = Vector2D.cartesian(p[6], p[7]), F = Vector2D.cartesian(p[8], p[9]);
      Path q = kind == 0 ? Paths.line(A, B) : kind == 1 ? Paths.curve(A, C, B) : Paths.curve(A, C, E, B); double H0 = Math.toRadians(h0), H1 = Math.toRadians(h1);
      q = hk == 0 ? q.constant(H0) : hk == 1 ? q.linear(H0, H1) : hk == 2 ? q.tangent() : hk == 3 ? q.reverseTangent() : q.heading(Interpolator.piecewise().until(0.35, Interpolator.constant(H0)).until(1, Interpolator.linear(H0, H1)));
      if (two) q = Paths.path(q, Paths.line(B, F).constant(H1));
      PathTracker tr = new PathTracker(q); Foresight f = new Foresight(cfg(v)); f.reset(); double t = r.nextDouble(); Pose on = q.get(t); double spread = r.nextInt(3) == 0 ? 8 : 1.5;
      double x = on.x() + spread * r.nextGaussian(), y = on.y() + spread * r.nextGaussian(), h = on.heading() + 0.25 * r.nextGaussian(), vx = 30 * r.nextGaussian(), vy = 30 * r.nextGaussian(), w = 1.5 * r.nextGaussian();
      MotionState s = MotionState.ofVelocity(new Pose(x, y, h), new Velocity(vx, vy, w)); DrivePowers P = f.calculatePath(d, tr, s, 0.02); DrivePowers R = f.calculateHold(d, new Pose(p[0], p[1], H0), MotionState.ofVelocity(new Pose(p[0] + 0.3 * vx / 10, p[1] + 0.3 * vy / 10, H0 + w / 5), new Velocity(vx, vy, w)), n % 2 == 0, 0.02);
      if (n > 0) o.append(","); o.append(String.format(Locale.US, "{\"v\":%d,\"kind\":%d,\"hk\":%d,\"two\":%b,\"p\":%s,\"h0\":%.17g,\"h1\":%.17g,\"s\":[%.17g,%.17g,%.17g,%.17g,%.17g,%.17g],\"len\":%.17g,\"idx\":%d,\"path\":[%.17g,%.17g,%.17g],\"hold\":[%.17g,%.17g,%.17g]}\n", v, kind, hk, two, Arrays.toString(p), h0, h1, x, y, h, vx, vy, w, q.curve.length(), tr.currentIndex(), P.forward(), P.strafe(), P.turn(), R.forward(), R.strafe(), R.turn()));
    } System.out.println(o.append("]")); } }
