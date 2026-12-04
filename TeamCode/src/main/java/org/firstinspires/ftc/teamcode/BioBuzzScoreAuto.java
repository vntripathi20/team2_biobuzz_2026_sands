package org.firstinspires.ftc.teamcode;

import static com.pedropathing.api.Paths.line;

import com.pedropathing.api.PoseFactory;
import com.pedropathing.follower.Follower;
import com.pedropathing.ivy.Scheduler;
import com.pedropathing.math.Pose;
import com.pedropathing.paths.Path;
import com.qualcomm.hardware.gobilda.GoBildaPinpointDriver;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.util.ElapsedTime;
import com.qualcomm.robotcore.util.Range;

import org.firstinspires.ftc.teamcode.pedro.Constants;

/**
 * ======================================================================================
 *                    BIOBUZZ SCORING AUTONOMOUS  (maximum HIVE TIPS)
 * ======================================================================================
 * WHY THIS ORDER (from the BIOBUZZ manual):
 *   - A HIVE TIP is 20 pts in AUTO. LEAVE is 3 and PARK is 5. Tips are what matters.
 *   - Each robot starts with 4 preloaded POLLEN, and the hive's upward cell already holds
 *     3 NECTAR, so the fastest tip is to shoot the PRELOADS FIRST, before driving anywhere.
 *   - The robot may only control 4 elements at once, so it shoots a full load, collects the
 *     next load, and shoots again. The turret can aim from wherever the robot stops, so it
 *     shoots from the pickup spot instead of driving back (saves the trip each cycle).
 *   - Driving to the pickup takes the robot off the wall, which is the LEAVE (3 pts).
 *   - The flywheels stay spinning the whole auto, so there is no spin-up wait between volleys.
 *
 * SEQUENCE:
 *   1. Spin up flywheels, aim the turret at the hive from the START pose, feed the preloads.
 *   2. For each pickup in the list: drive there with the intake on, collect, shoot in place.
 *      A new pickup only starts if there is enough time left for the whole cycle.
 *   3. If PARK_ENABLED and time remains: drive to the LOADING ZONE and park.
 *
 * RUN "BioBuzz Score Auto RED" or "BioBuzz Score Auto BLUE".
 *
 * INIT CONTROLS (gamepad 1):   B = shooter on/off (off = drive only, no shooting)
 *
 * START: against your alliance wall, centered on Y = 72, facing into the field, turret straight
 * ahead, holding the 4 preloads. RED is the x = 0 side, BLUE the x = 144 side.
 *
 * Nothing here has been run on the robot. Things you MUST check on the field are marked TODO.
 * ======================================================================================
 */
public abstract class BioBuzzScoreAuto extends OpMode {

    protected BioBuzzScoreAuto(boolean redAlliance) {
        this.redAlliance = redAlliance;
    }

    // ----------------------------------------------------------------------------------
    // 1. FIELD POSES (inches, degrees). RED values; BLUE is RED rotated 180 deg about the
    //    field center (72, 72), where the hive is.
    // ----------------------------------------------------------------------------------
    private static final double[] RED_START = {9.0, 72.0, 0.0};

    /**
     * Where to pick up more pollen, in order. Each is {x, y, heading}. The robot shoots from
     * the pickup spot after collecting. The first entry is the old "pickup" spot from the other
     * team's repo.
     * TODO: put the robot where its intake touches the GARDEN pollen, read the pose in Pedro's
     * Localization Test (or this auto's telemetry), and type it here. To add a FLOWER or
     * more spots, add more rows (they run in order, as long as time allows).
     */
    private static final double[][] RED_PICKUPS = {
            {24.0, 48.0, 0.0},
    };

    // Park in the LOADING ZONE (5 pts). TODO: measure its location, then set PARK_ENABLED = true.
    private static final boolean PARK_ENABLED = false;
    private static final double[] RED_PARK = {9.0, 72.0, 0.0};   // placeholder = start

    private static final double FIELD_CENTER_X = 72.0;
    private static final double FIELD_CENTER_Y = 72.0;
    private static final double INCHES_TO_METERS = 0.0254;

    // ----------------------------------------------------------------------------------
    // 2. SETTINGS - tune on the field.
    // ----------------------------------------------------------------------------------
    // How long each volley feeds pollen into the shooter. TODO: time how long 4 balls take.
    private static final double FEED_SECONDS = 3.0;
    private static final double FEED_POWER = 1.0;
    private static final boolean FEED_OUTER_TOO = true;
    private static final double INTAKE_POWER = 0.8;
    private static final double COLLECT_SECONDS = 1.5;       // pause at the pickup, intake on
    private static final double SPINUP_TIMEOUT_SECONDS = 2.5;  // shoot anyway after this
    // Seconds that must still be left to START a pickup cycle (drive + collect + feed).
    private static final double CYCLE_RESERVE_SECONDS = 8.0;
    // Extra seconds kept for the park drive when parking is on.
    private static final double PARK_RESERVE_SECONDS = 4.0;
    private static final double PATH_START_GRACE_SECONDS = 0.5;
    private static final double PATH_TIMEOUT_SECONDS = 10.0;
    private static final double AUTO_TOTAL_SECONDS = 29.0;    // stop everything before 30 s

    // Shooter. Table: distance to the hive in METERS -> RPM. Same placeholder numbers as the
    // TeleOp; TODO: replace both with measured values. Here the distance comes from the robot
    // pose (flat distance to field center), not the camera.
    private static final double SHOOTER_TICKS_PER_REV = 28.0;
    private static final double SHOOTER_RPM_TOLERANCE = 100.0;
    private static final double[][] SHOOTER_TABLE = {
            {1.0, 2800.0},
            {1.5, 3200.0},
            {2.0, 3600.0},
            {2.5, 4000.0},
            {3.0, 4400.0},
    };

    // --- Turret (Axon Max servos, positional) - keep in sync with BioBuzzTeleOp ---
    private static final String TURRET_SERVO_RIGHT_NAME = "servo5B";
    private static final String TURRET_SERVO_LEFT_NAME = "servo0B";
    private static final boolean USE_LEFT_TURRET_SERVO = false;   // set true once verified
    private static final boolean LEFT_SERVO_OPPOSITE = true;
    private static final boolean TURRET_REVERSED = false;
    private static final double TURRET_GEAR_RATIO = 1.0;          // TODO: same as TeleOp
    private static final double SERVO_RANGE_DEG = 355.0;          // TODO: same as TeleOp
    private static final double TURRET_MIN_DEG = -90.0;
    private static final double TURRET_MAX_DEG = 90.0;
    private static final double TURRET_AIM_OFFSET_DEG = 0.0;      // TODO: shooter vs turret zero

    // --- Hardware names and directions (match BioBuzzTeleOp) ---
    private static final String INNER_SHOOTER_NAME = "motor0B";
    private static final String OUTER_SHOOTER_NAME = "motor1B";
    private static final String INNER_INTAKE_NAME = "motor2B";
    private static final String OUTER_INTAKE_NAME = "motor3B";
    private static final DcMotorSimple.Direction INNER_SHOOTER_DIR = DcMotorSimple.Direction.REVERSE;
    private static final DcMotorSimple.Direction OUTER_SHOOTER_DIR = DcMotorSimple.Direction.FORWARD;
    private static final boolean USE_OUTER_SHOOTER = true;   // same as the TeleOp
    private static final DcMotorSimple.Direction INNER_INTAKE_DIR = DcMotorSimple.Direction.FORWARD;
    private static final DcMotorSimple.Direction OUTER_INTAKE_DIR = DcMotorSimple.Direction.FORWARD;

    // ----------------------------------------------------------------------------------
    // 3. STATE
    // ----------------------------------------------------------------------------------
    private static final int IDLE = 0;
    private static final int PRELOAD_SPINUP = 1;
    private static final int PRELOAD_FEED = 2;
    private static final int DRIVE_TO_PICKUP = 3;
    private static final int COLLECT = 4;
    private static final int SPIN_UP = 5;
    private static final int FEED = 6;
    private static final int DRIVE_TO_PARK = 7;
    private static final int COMPLETE = 8;
    private static final int ABORTED = 9;

    private final PoseFactory poses = PoseFactory.degrees();
    private Follower follower;
    private DcMotorEx innerShooter, outerShooter;
    private DcMotor innerIntake, outerIntake;
    private Servo turretRight, turretLeft;
    private DcMotor[] driveMotors;
    private GoBildaPinpointDriver pinpointCheck;

    private final boolean redAlliance;
    private boolean shooterEnabled = true;
    private boolean prevB;
    private boolean pathActive = false;
    private int stage = IDLE;
    private int pickupIndex = 0;     // which pickup is next / current
    private int volleys = 0;         // how many shooting volleys were finished
    private String status = "Ready";
    private double targetRpm = 0.0;
    private final ElapsedTime phaseTimer = new ElapsedTime();
    private final ElapsedTime pathTimer = new ElapsedTime();
    private final ElapsedTime autoTimer = new ElapsedTime();

    // ----------------------------------------------------------------------------------
    // 4. OPMODE
    // ----------------------------------------------------------------------------------
    @Override
    public void init() {
        Scheduler.reset();
        initMechanisms();
        follower = Constants.create(hardwareMap);
        pinpointCheck = hardwareMap.tryGet(GoBildaPinpointDriver.class, "odo");
        driveMotors = new DcMotor[] {
                hardwareMap.get(DcMotor.class, "motor0"), hardwareMap.get(DcMotor.class, "motor1"),
                hardwareMap.get(DcMotor.class, "motor2"), hardwareMap.get(DcMotor.class, "motor3")};
        follower.setPose(startPose());
        follower.update();
        setTurretAngle(0.0);   // the turret must physically be straight ahead at INIT
        PanelsView.init();
    }

    @Override
    public void init_loop() {
        if (gamepad1.b && !prevB) shooterEnabled = !shooterEnabled;
        prevB = gamepad1.b;

        follower.setPose(startPose());
        follower.update();
        if (pinpointCheck != null) {
            pinpointCheck.update();
            telemetry.addData("Pinpoint status", pinpointCheck.getDeviceStatus());
        } else {
            telemetry.addData("Pinpoint status", "NOT FOUND under the name odo");
        }
        telemetry.addData("Pose now", "x %.1f, y %.1f, heading %.1f deg",
                follower.pose().x(), follower.pose().y(), Math.toDegrees(follower.pose().heading()));
        telemetry.addData("Alliance", redAlliance ? "RED" : "BLUE");
        telemetry.addData("Start", poseText(startPose()));
        for (int i = 0; i < RED_PICKUPS.length; i++) {
            telemetry.addData("Pickup " + (i + 1), poseText(pickupPose(i)));
        }
        telemetry.addData("Park", PARK_ENABLED ? poseText(parkPose()) : "OFF (location not set)");
        telemetry.addData("Shooter", shooterEnabled ? "ON (B to turn off)" : "OFF - drive only (B to turn on)");
        telemetry.addData("Left turret servo", USE_LEFT_TURRET_SERVO ? "ON" : "off (right only)");
        telemetry.addData("Turret servo", turretRight != null ? "found" : "NOT FOUND (servo5B)");
        telemetry.addData("Panels field view", PanelsView.status());
        drawField(follower.pose());
        telemetry.addLine("Against your wall, centered on Y=72, facing in, holding 4 preloads.");
        telemetry.addLine("Turret straight ahead. Pose above should match Start.");
        telemetry.update();
    }

    @Override
    public void start() {
        Scheduler.reset();
        follower.setPose(startPose());
        follower.update();
        autoTimer.reset();
        if (shooterEnabled) {
            stage = PRELOAD_SPINUP;
            status = "Spinning up to shoot the preloads";
            phaseTimer.reset();
        } else {
            beginNextCycleOrFinish();
        }
    }

    @Override
    public void loop() {
        follower.update();
        Pose pose = follower.pose();
        if (!finite(pose.x()) || !finite(pose.y()) || !finite(pose.heading())) {
            abort("LOCALIZER INVALID - stopped (check the Pinpoint)");
        } else {
            Scheduler.execute();
        }
        boolean pathRunning = pathActive
                && (pathTimer.seconds() < PATH_START_GRACE_SECONDS || follower.isBusy());

        if (isPathStage() && pathRunning && pathTimer.seconds() >= PATH_TIMEOUT_SECONDS) {
            abort("PATH TIMEOUT - stopped");
            pathRunning = false;
        }
        if (autoTimer.seconds() >= AUTO_TOTAL_SECONDS && stage != COMPLETE && stage != ABORTED) {
            abort("AUTO TIMEOUT - stopped before the end of auto");
            pathRunning = false;
        }

        updateState(pathRunning);
        applyOutputs();

        telemetry.addData("Alliance / status", "%s / %s", redAlliance ? "RED" : "BLUE", status);
        telemetry.addData("Stage", stageName());
        telemetry.addData("Volleys done / pickups used", "%d / %d", volleys, pickupIndex);
        telemetry.addData("Pose", "x %.1f, y %.1f, heading %.1f deg",
                pose.x(), pose.y(), Math.toDegrees(pose.heading()));
        telemetry.addData("Elapsed / left", "%.1f s / %.1f s", autoTimer.seconds(), timeLeft());
        telemetry.addData("Target / inner / outer RPM", "%.0f / %.0f / %.0f",
                targetRpm, rpmOf(innerShooter), rpmOf(outerShooter));
        telemetry.addData("Turret aim", "%.1f deg", turretAimDeg(aimPose()));
        telemetry.addData("Path running / follower busy", "%s / %s", pathRunning, follower.isBusy());
        telemetry.addData("Drive power FL/FR/BL/BR", "%.2f / %.2f / %.2f / %.2f",
                driveMotors[0].getPower(), driveMotors[1].getPower(),
                driveMotors[2].getPower(), driveMotors[3].getPower());
        telemetry.addData("Distance to path end", "%.1f in", follower.distanceToEndpoint());
        telemetry.addData("Panels field view", PanelsView.status());
        drawField(pose);
        telemetry.update();
    }

    @Override
    public void stop() {
        Scheduler.reset();
        stopMechanisms();
        if (follower != null) follower.stop();
    }

    // ----------------------------------------------------------------------------------
    // 5. STATE MACHINE
    // ----------------------------------------------------------------------------------
    private void updateState(boolean pathRunning) {
        if (stage == PRELOAD_SPINUP
                && (shooterAtSpeed() || phaseTimer.seconds() >= SPINUP_TIMEOUT_SECONDS)) {
            stage = PRELOAD_FEED;
            phaseTimer.reset();
            status = "Shooting the 4 preloads";
        } else if (stage == PRELOAD_FEED && phaseTimer.seconds() >= FEED_SECONDS) {
            volleys++;
            beginNextCycleOrFinish();
        } else if (stage == DRIVE_TO_PICKUP && !pathRunning) {
            pathActive = false;
            stage = COLLECT;
            phaseTimer.reset();
            status = "Collecting pollen";
        } else if (stage == COLLECT && phaseTimer.seconds() >= COLLECT_SECONDS) {
            pickupIndex++;   // this pickup is done
            if (shooterEnabled) {
                stage = SPIN_UP;
                phaseTimer.reset();
                status = "Shooting from the pickup spot";
            } else {
                beginNextCycleOrFinish();
            }
        } else if (stage == SPIN_UP
                && (shooterAtSpeed() || phaseTimer.seconds() >= SPINUP_TIMEOUT_SECONDS)) {
            stage = FEED;
            phaseTimer.reset();
            status = "Feeding and shooting";
        } else if (stage == FEED && phaseTimer.seconds() >= FEED_SECONDS) {
            volleys++;
            beginNextCycleOrFinish();
        } else if (stage == DRIVE_TO_PARK && !pathRunning) {
            pathActive = false;
            complete("Parked");
        }
    }

    /** After a volley: start another pickup if there is time, else park if possible, else stop. */
    private void beginNextCycleOrFinish() {
        double reserve = CYCLE_RESERVE_SECONDS + (PARK_ENABLED ? PARK_RESERVE_SECONDS : 0.0);
        if (pickupIndex < RED_PICKUPS.length && timeLeft() >= reserve) {
            stage = DRIVE_TO_PICKUP;
            status = "Driving to pickup " + (pickupIndex + 1) + " (intake on)";
            schedulePath(pickupPose(pickupIndex));
        } else if (PARK_ENABLED && timeLeft() >= 1.5) {
            stage = DRIVE_TO_PARK;
            status = "Driving to park";
            schedulePath(parkPose());
        } else {
            complete(pickupIndex < RED_PICKUPS.length
                    ? "Done (not enough time for another cycle)" : "Done (all pickups used)");
        }
    }

    /** Sends the robot, the key points and the turret aim line to the Panels field view. */
    private void drawField(Pose pose) {
        int n = RED_PICKUPS.length + 2;
        double[][] marks = new double[n][3];
        Pose start = startPose();
        marks[0] = new double[]{start.x(), start.y(), 0};
        for (int i = 0; i < RED_PICKUPS.length; i++) {
            Pose p = pickupPose(i);
            marks[1 + i] = new double[]{p.x(), p.y(), 1};
        }
        Pose park = parkPose();
        marks[n - 1] = new double[]{park.x(), park.y(), 2};
        double aimWorld = Math.atan2(FIELD_CENTER_Y - pose.y(), FIELD_CENTER_X - pose.x());
        PanelsView.draw(pose.x(), pose.y(), pose.heading(), aimWorld, marks);
    }

    private double timeLeft() {
        return AUTO_TOTAL_SECONDS - autoTimer.seconds();
    }

    /** Sets what the intake, shooter and turret should be doing in the current stage. */
    private void applyOutputs() {
        double inner = 0.0;
        double outer = 0.0;
        boolean spin = false;

        switch (stage) {
            case PRELOAD_SPINUP:
                spin = true;
                break;
            case PRELOAD_FEED:
            case FEED:
                spin = true;
                inner = FEED_POWER;
                outer = FEED_OUTER_TOO ? INTAKE_POWER : 0.0;
                break;
            case SPIN_UP:
                spin = true;
                break;
            case DRIVE_TO_PICKUP:
            case COLLECT:
                spin = shooterEnabled;   // keep the flywheels up so the next volley is instant
                inner = INTAKE_POWER;
                outer = INTAKE_POWER;
                break;
            case DRIVE_TO_PARK:
                spin = false;
                break;
            default:
                break;
        }

        Pose aim = aimPose();
        targetRpm = rpmForDistance(distanceToHiveMeters(aim));
        setShooterRpm(spin ? targetRpm : 0.0);
        innerIntake.setPower(inner);
        outerIntake.setPower(outer);
        if (stage != COMPLETE && stage != ABORTED) {
            setTurretAngle(turretAimDeg(aim));
        }
    }

    /**
     * The pose used for aiming. During the preload volley the robot has not moved, and the
     * known START pose is more trustworthy than odometry, so use it. After that, use the
     * live pose.
     */
    private Pose aimPose() {
        if (stage == IDLE || stage == PRELOAD_SPINUP || stage == PRELOAD_FEED) return startPose();
        return follower.pose();
    }

    // ----------------------------------------------------------------------------------
    // 6. PATHS
    // ----------------------------------------------------------------------------------
    private void schedulePath(Pose to) {
        Pose from = follower.pose();
        Path path = line(from, to).linear(from, to);
        follower.follow(path);
        pathActive = true;
        pathTimer.reset();
    }

    private boolean isPathStage() {
        return stage == DRIVE_TO_PICKUP || stage == DRIVE_TO_PARK;
    }

    private Pose startPose() { return fieldPose(RED_START); }
    private Pose pickupPose(int i) { return fieldPose(RED_PICKUPS[i]); }
    private Pose parkPose() { return fieldPose(RED_PARK); }

    /** RED as given; BLUE is the same point rotated 180 degrees about the field center. */
    private Pose fieldPose(double[] red) {
        if (!redAlliance) {
            return poses.of(2 * FIELD_CENTER_X - red[0], 2 * FIELD_CENTER_Y - red[1], red[2] + 180.0);
        }
        return poses.of(red[0], red[1], red[2]);
    }

    // ----------------------------------------------------------------------------------
    // 7. AIMING AND SHOOTER SPEED FROM THE ROBOT'S POSE
    // ----------------------------------------------------------------------------------
    private double distanceToHiveMeters(Pose pose) {
        double dx = FIELD_CENTER_X - pose.x();
        double dy = FIELD_CENTER_Y - pose.y();
        return Math.sqrt(dx * dx + dy * dy) * INCHES_TO_METERS;
    }

    /** Turret angle (degrees clockwise from straight ahead) that points at the hive. */
    private double turretAimDeg(Pose pose) {
        double toHiveDeg = Math.toDegrees(Math.atan2(FIELD_CENTER_Y - pose.y(), FIELD_CENTER_X - pose.x()));
        double headingDeg = Math.toDegrees(pose.heading());
        double clockwise = wrapDeg(headingDeg - toHiveDeg) + TURRET_AIM_OFFSET_DEG;
        return Range.clip(clockwise, TURRET_MIN_DEG, TURRET_MAX_DEG);
    }

    private void setTurretAngle(double turretDeg) {
        double clipped = Range.clip(turretDeg, TURRET_MIN_DEG, TURRET_MAX_DEG);
        double sign = TURRET_REVERSED ? -1.0 : 1.0;
        double pos = Range.clip(0.5 + sign * clipped * TURRET_GEAR_RATIO / SERVO_RANGE_DEG, 0.0, 1.0);
        if (turretRight != null) turretRight.setPosition(pos);
        if (turretLeft != null) turretLeft.setPosition(LEFT_SERVO_OPPOSITE ? 1.0 - pos : pos);
    }

    /** Linear interpolation through SHOOTER_TABLE, clamped at both ends. */
    private double rpmForDistance(double meters) {
        if (meters <= SHOOTER_TABLE[0][0]) return SHOOTER_TABLE[0][1];
        int last = SHOOTER_TABLE.length - 1;
        if (meters >= SHOOTER_TABLE[last][0]) return SHOOTER_TABLE[last][1];
        for (int i = 0; i < last; i++) {
            double d0 = SHOOTER_TABLE[i][0], d1 = SHOOTER_TABLE[i + 1][0];
            if (meters <= d1) {
                double t = (meters - d0) / (d1 - d0);
                return SHOOTER_TABLE[i][1] + t * (SHOOTER_TABLE[i + 1][1] - SHOOTER_TABLE[i][1]);
            }
        }
        return SHOOTER_TABLE[last][1];
    }

    private static double wrapDeg(double deg) {
        while (deg > 180.0) deg -= 360.0;
        while (deg <= -180.0) deg += 360.0;
        return deg;
    }

    // ----------------------------------------------------------------------------------
    // 8. MECHANISMS
    // ----------------------------------------------------------------------------------
    private void initMechanisms() {
        innerShooter = hardwareMap.get(DcMotorEx.class, INNER_SHOOTER_NAME);
        outerShooter = hardwareMap.get(DcMotorEx.class, OUTER_SHOOTER_NAME);
        innerShooter.setDirection(INNER_SHOOTER_DIR);
        outerShooter.setDirection(OUTER_SHOOTER_DIR);
        for (DcMotorEx m : new DcMotorEx[]{innerShooter, outerShooter}) {
            m.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
            m.setMode(DcMotor.RunMode.RUN_USING_ENCODER);   // needed for setVelocity()
            m.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);
        }

        innerIntake = hardwareMap.get(DcMotor.class, INNER_INTAKE_NAME);
        outerIntake = hardwareMap.get(DcMotor.class, OUTER_INTAKE_NAME);
        innerIntake.setDirection(INNER_INTAKE_DIR);
        outerIntake.setDirection(OUTER_INTAKE_DIR);
        for (DcMotor m : new DcMotor[]{innerIntake, outerIntake}) {
            m.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
            m.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        }

        turretRight = hardwareMap.tryGet(Servo.class, TURRET_SERVO_RIGHT_NAME);
        turretLeft = USE_LEFT_TURRET_SERVO
                ? hardwareMap.tryGet(Servo.class, TURRET_SERVO_LEFT_NAME) : null;
    }

    private void setShooterRpm(double rpm) {
        double ticksPerSecond = rpm * SHOOTER_TICKS_PER_REV / 60.0;
        innerShooter.setVelocity(ticksPerSecond);
        if (USE_OUTER_SHOOTER) outerShooter.setVelocity(ticksPerSecond);
    }

    private double rpmOf(DcMotorEx motor) {
        return Math.abs(motor.getVelocity()) * 60.0 / SHOOTER_TICKS_PER_REV;
    }

    private boolean shooterAtSpeed() {
        return Math.abs(rpmOf(innerShooter) - targetRpm) < SHOOTER_RPM_TOLERANCE
                && (!USE_OUTER_SHOOTER
                || Math.abs(rpmOf(outerShooter) - targetRpm) < SHOOTER_RPM_TOLERANCE);
    }

    private void stopMechanisms() {
        if (innerShooter != null) setShooterRpm(0.0);
        if (innerIntake != null) innerIntake.setPower(0.0);
        if (outerIntake != null) outerIntake.setPower(0.0);
    }

    // ----------------------------------------------------------------------------------
    // 9. FINISHING
    // ----------------------------------------------------------------------------------
    private void abort(String reason) {
        if (stage == ABORTED) return;
        Scheduler.reset();
        pathActive = false;
        follower.stop();
        stage = ABORTED;
        status = reason;
        stopMechanisms();
    }

    private void complete(String message) {
        stage = COMPLETE;
        status = message;
        stopMechanisms();
        follower.stop();
    }

    private String stageName() {
        switch (stage) {
            case PRELOAD_SPINUP: return "Preload: spin up";
            case PRELOAD_FEED: return "Preload: shoot";
            case DRIVE_TO_PICKUP: return "Drive to pickup";
            case COLLECT: return "Collect";
            case SPIN_UP: return "Wait for flywheels";
            case FEED: return "Feed and shoot";
            case DRIVE_TO_PARK: return "Drive to park";
            case COMPLETE: return "Complete";
            case ABORTED: return "Aborted";
            default: return "Idle";
        }
    }

    private String poseText(Pose pose) {
        return String.format("(%.1f, %.1f, %.0f deg)", pose.x(), pose.y(), Math.toDegrees(pose.heading()));
    }

    private boolean finite(double value) {
        return !Double.isNaN(value) && !Double.isInfinite(value);
    }
}
