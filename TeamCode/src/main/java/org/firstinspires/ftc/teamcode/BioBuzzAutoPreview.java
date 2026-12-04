package org.firstinspires.ftc.teamcode;

import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.util.ElapsedTime;
import com.qualcomm.robotcore.util.Range;

import java.util.ArrayList;
import java.util.List;

/**
 * ======================================================================================
 *            BIOBUZZ AUTO PREVIEW  -  plays the scoring auto's plan on Panels
 * ======================================================================================
 * NO MOTORS, SERVOS, SENSORS OR CAMERA ARE USED. This OpMode never touches the hardware, so the
 * robot can sit on a table. It only replays the route from BioBuzzScoreAuto (same poses, same
 * time checks) as a moving robot on the Panels FIELD view (http://192.168.43.1:8001).
 *
 * Timing is an ESTIMATE: drive time = distance / DRIVE_SPEED + a little acceleration time, and
 * the flywheel spin-up is a fixed guess. Use it to check the route and the 29 s budget, not to
 * tune the robot.
 *
 * CONTROLS (gamepad 1):
 *   B = RED / BLUE (any time)     A = play / pause     X = restart
 *   D-pad up / down = playback speed 1x, 2x, 4x
 * It restarts by itself 2 s after the plan ends.
 * ======================================================================================
 */
@TeleOp(name = "BioBuzz Auto PREVIEW (no motors)", group = "Test")
public class BioBuzzAutoPreview extends OpMode {

    // Estimates. Change these to match how fast your robot really drives.
    private static final double DRIVE_SPEED_IN_PER_SEC = 35.0;
    private static final double DRIVE_EXTRA_SECONDS = 0.4;     // acceleration / settling
    private static final double SPINUP_SECONDS = 1.5;          // first flywheel spin-up
    private static final double REVOLLEY_SPINUP_SECONDS = 0.3; // flywheels already spinning
    private static final double TURRET_LIMIT_DEG = 90.0;
    private static final double FIELD_CENTER = 72.0;
    private static final double END_PAUSE_SECONDS = 2.0;

    private static class Seg {
        double t0, t1;
        String label;
        double fx, fy, tx, ty;   // from / to (RED frame already mirrored for the alliance)
        boolean moving;
        boolean shooting;
    }

    private final List<Seg> segs = new ArrayList<>();
    private final ElapsedTime clock = new ElapsedTime();
    private boolean red = true;
    private boolean playing = true;
    private boolean prevA, prevB, prevX, prevUp, prevDown;
    private double speed = 1.0;
    private double simTime = 0.0;
    private double endPauseLeft = 0.0;
    private double lastClock = 0.0;

    @Override
    public void init() {
        PanelsView.init();
        rebuild();
    }

    @Override
    public void init_loop() {
        handleButtons();
        telemetry.addLine("PREVIEW only: no motors move. Press PLAY to start the replay.");
        telemetry.addData("Alliance (B to switch)", red ? "RED" : "BLUE");
        telemetry.addData("Panels field view", PanelsView.status());
        drawAt(0.0);
        telemetry.update();
    }

    @Override
    public void start() {
        simTime = 0.0;
        clock.reset();
        lastClock = 0.0;
    }

    @Override
    public void loop() {
        handleButtons();
        double now = clock.seconds();
        double dt = now - lastClock;
        lastClock = now;

        double total = BioBuzzScoreAuto.AUTO_TOTAL_SECONDS;
        if (playing) {
            if (simTime >= total) {
                endPauseLeft -= dt;
                if (endPauseLeft <= 0) simTime = 0.0;
            } else {
                simTime = Math.min(total, simTime + dt * speed);
                if (simTime >= total) endPauseLeft = END_PAUSE_SECONDS;
            }
        }
        drawAt(simTime);
        telemetry.update();
    }

    private void handleButtons() {
        if (gamepad1.b && !prevB) { red = !red; rebuild(); simTime = 0.0; }
        if (gamepad1.a && !prevA) playing = !playing;
        if (gamepad1.x && !prevX) { simTime = 0.0; endPauseLeft = 0.0; }
        if (gamepad1.dpad_up && !prevUp) speed = Math.min(4.0, speed * 2.0);
        if (gamepad1.dpad_down && !prevDown) speed = Math.max(1.0, speed / 2.0);
        prevA = gamepad1.a;
        prevB = gamepad1.b;
        prevX = gamepad1.x;
        prevUp = gamepad1.dpad_up;
        prevDown = gamepad1.dpad_down;
    }

    // ----------------------------------------------------------------------------------
    // The same sequence and time checks as BioBuzzScoreAuto (shooter on).
    // ----------------------------------------------------------------------------------
    private void rebuild() {
        segs.clear();
        double total = BioBuzzScoreAuto.AUTO_TOTAL_SECONDS;
        double[] start = mirror(BioBuzzScoreAuto.RED_START);
        double[] cur = start;
        double t = 0.0;
        int pickupIndex = 0;

        t = add(t, SPINUP_SECONDS, "Preload: spin up", cur, cur, false, false);
        t = add(t, BioBuzzScoreAuto.FEED_SECONDS, "Preload: shooting the 4 preloads", cur, cur, false, true);

        while (true) {
            double reserve = BioBuzzScoreAuto.CYCLE_RESERVE_SECONDS
                    + (BioBuzzScoreAuto.PARK_ENABLED ? BioBuzzScoreAuto.PARK_RESERVE_SECONDS : 0.0);
            double left = total - t;
            if (pickupIndex < BioBuzzScoreAuto.RED_PICKUPS.length && left >= reserve) {
                double[] pick = mirror(BioBuzzScoreAuto.RED_PICKUPS[pickupIndex]);
                t = add(t, driveSeconds(cur, pick), "Driving to pickup " + (pickupIndex + 1) + " (intake on)",
                        cur, pick, true, false);
                cur = pick;
                t = add(t, BioBuzzScoreAuto.COLLECT_SECONDS, "Collecting pollen", cur, cur, false, false);
                pickupIndex++;
                t = add(t, REVOLLEY_SPINUP_SECONDS, "Waiting for flywheels", cur, cur, false, false);
                t = add(t, BioBuzzScoreAuto.FEED_SECONDS, "Feeding and shooting", cur, cur, false, true);
            } else if (BioBuzzScoreAuto.PARK_ENABLED && left >= 1.5) {
                double[] park = mirror(BioBuzzScoreAuto.RED_PARK);
                t = add(t, driveSeconds(cur, park), "Driving to park", cur, park, true, false);
                cur = park;
                add(t, Math.max(0.0, total - t), "Parked", cur, cur, false, false);
                break;
            } else {
                add(t, Math.max(0.0, total - t),
                        pickupIndex < BioBuzzScoreAuto.RED_PICKUPS.length
                                ? "Done (not enough time for another cycle)" : "Done (all pickups used)",
                        cur, cur, false, false);
                break;
            }
        }
    }

    private double add(double t, double dur, String label, double[] from, double[] to,
                       boolean moving, boolean shooting) {
        Seg s = new Seg();
        s.t0 = t;
        s.t1 = t + dur;
        s.label = label;
        s.fx = from[0]; s.fy = from[1];
        s.tx = to[0]; s.ty = to[1];
        s.moving = moving;
        s.shooting = shooting;
        segs.add(s);
        return t + dur;
    }

    private double driveSeconds(double[] a, double[] b) {
        double d = Math.hypot(b[0] - a[0], b[1] - a[1]);
        return Math.max(0.5, d / DRIVE_SPEED_IN_PER_SEC + DRIVE_EXTRA_SECONDS);
    }

    /** {x, y, headingDeg}; BLUE is RED rotated 180 degrees about the hive at (72, 72). */
    private double[] mirror(double[] p) {
        if (red) return new double[]{p[0], p[1], p[2]};
        return new double[]{2 * FIELD_CENTER - p[0], 2 * FIELD_CENTER - p[1], p[2] + 180.0};
    }

    // ----------------------------------------------------------------------------------
    // Drawing
    // ----------------------------------------------------------------------------------
    private void drawAt(double t) {
        Seg seg = segs.get(segs.size() - 1);
        for (Seg s : segs) {
            if (t >= s.t0 && t <= s.t1) { seg = s; break; }
        }
        double f = seg.t1 > seg.t0 ? Range.clip((t - seg.t0) / (seg.t1 - seg.t0), 0.0, 1.0) : 1.0;
        if (!seg.moving) f = 0.0;
        double x = seg.fx + (seg.tx - seg.fx) * f;
        double y = seg.fy + (seg.ty - seg.fy) * f;
        double[] startPose = mirror(BioBuzzScoreAuto.RED_START);
        double headingDeg = startPose[2];

        double toHive = Math.toDegrees(Math.atan2(FIELD_CENTER - y, FIELD_CENTER - x));
        double turret = wrapDeg(headingDeg - toHive);
        boolean limited = Math.abs(turret) > TURRET_LIMIT_DEG;
        double aimWorldRad = Math.toRadians(headingDeg - Range.clip(turret, -TURRET_LIMIT_DEG, TURRET_LIMIT_DEG));

        int n = BioBuzzScoreAuto.RED_PICKUPS.length + 2;
        double[][] marks = new double[n][3];
        marks[0] = new double[]{startPose[0], startPose[1], 0};
        for (int i = 0; i < BioBuzzScoreAuto.RED_PICKUPS.length; i++) {
            double[] p = mirror(BioBuzzScoreAuto.RED_PICKUPS[i]);
            marks[1 + i] = new double[]{p[0], p[1], 1};
        }
        double[] park = mirror(BioBuzzScoreAuto.RED_PARK);
        marks[n - 1] = new double[]{park[0], park[1], 2};
        PanelsView.draw(x, y, Math.toRadians(headingDeg), aimWorldRad, marks);

        telemetry.addData("Alliance", red ? "RED" : "BLUE");
        telemetry.addData("Plan time", "%.1f / %.0f s  (%s, %.0fx)",
                t, BioBuzzScoreAuto.AUTO_TOTAL_SECONDS, playing ? "playing" : "paused", speed);
        telemetry.addData("Stage", seg.label);
        telemetry.addData("Position", "x %.1f, y %.1f", x, y);
        telemetry.addData("Turret aim", "%.0f deg%s", Range.clip(turret, -TURRET_LIMIT_DEG, TURRET_LIMIT_DEG),
                limited ? "  (AT LIMIT: hive is outside +/-90)" : "");
        telemetry.addData("Panels field view", PanelsView.status());
        telemetry.addLine("A play/pause | X restart | B alliance | D-pad up/down speed");
    }

    private static double wrapDeg(double deg) {
        while (deg > 180.0) deg -= 360.0;
        while (deg <= -180.0) deg += 360.0;
        return deg;
    }
}
