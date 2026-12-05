package org.firstinspires.ftc.teamcode;

import static com.qualcomm.robotcore.hardware.DcMotor.ZeroPowerBehavior.BRAKE;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.hardware.CRServo;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.PIDFCoefficients;
import com.qualcomm.robotcore.util.ElapsedTime;
import com.qualcomm.robotcore.util.Range;

/*
 * ============================  BIOBUZZ AUTONOMOUS (shared base)  ============================
 * Pick "BioBuzz Auto BLUE" or "BioBuzz Auto RED". No menu, nothing to set.
 *
 *   1. Launcher spins up the moment you press START.
 *   2. Robot turns in place, sweeping left/right, until it sees your alliance's hive AprilTags
 *      (if it loses them for more than ~2 s it starts sweeping again).
 *   3. It turns until the tags are dead center in the camera (same aim as teleop auto-aim).
 *   4. Once centered it fires whenever the launcher is at speed (1250 ticks/s StarterBot preset by default).
 *      If the tags jiggle off-center (the hive tips and moves), it stops feeding, re-centers,
 *      and keeps going.
 *   5. At 20.5 s, stop feeding, clear the starting wall, turn toward the alliance LOADING ZONE,
 *      and drive along that wall. Each alliance has its own Hive-side start and mirrored park turn.
 *
 * Select the matching RED or BLUE opmode and place the robot at the matching wall start,
 * directly in front of its HIVE and aimed at the tags. The field pose is an estimate seeded into
 * encoder odometry; it is not corrected by an absolute localization sensor.
 */
public abstract class BioBuzzAutoBase extends LinearOpMode {

    protected abstract BioBuzzConfig.Alliance getAlliance();
    protected abstract AutoPlan getAutoPlan();

    /** Field coordinates: origin at field center, +X right, +Y away from the audience;
     * headings are degrees counter-clockwise from +X. */
    protected static final class AutoPlan {
        public final double startX, startY, startHeadingDeg;
        public final double shootX, shootY, shootHeadingDeg;
        public final double loadingX, loadingY, loadingHeadingDeg;

        protected AutoPlan(double startX, double startY, double startHeadingDeg,
                           double shootX, double shootY, double shootHeadingDeg,
                           double loadingX, double loadingY, double loadingHeadingDeg) {
            this.startX = startX;
            this.startY = startY;
            this.startHeadingDeg = startHeadingDeg;
            this.shootX = shootX;
            this.shootY = shootY;
            this.shootHeadingDeg = shootHeadingDeg;
            this.loadingX = loadingX;
            this.loadingY = loadingY;
            this.loadingHeadingDeg = loadingHeadingDeg;
        }
    }

    // Only used here, so they are not in BioBuzzConfig.
    private static final double STOP_AT_SEC = 29.5;       // AUTO is 30 s
    private static final double SCAN_POWER = 0.18;        // turn speed while searching
    private static final double SCAN_SWEEP_SEC = 0.9;     // switch sweep direction this often
    private static final double CENTERED_HOLD_SEC = 0.25; // centered this long before feeding
    private static final double AUTO_DRIVE_POWER = 0.38;
    private static final double PARK_TURN_KP = 0.012;
    private static final double PARK_TURN_MIN = 0.12;
    private static final double PARK_TURN_MAX = 0.30;
    private static final double PARK_HEADING_TOLERANCE_DEG = 3.0;

    private DcMotor leftDrive, rightDrive, intake;
    private DcMotorEx launcher;
    private CRServo leftIntakeServo, rightIntakeServo, windmillServo;
    private BioBuzzOdometry odometry;
    private BioBuzzCameraTilt cameraTilt;
    private BioBuzzVision vision;

    @Override
    public void runOpMode() {
        initHardware();
        AutoPlan plan = getAutoPlan();
        odometry = new BioBuzzOdometry(leftDrive, rightDrive);
        odometry.resetEncodersAndPose(plan.startX, plan.startY, plan.startHeadingDeg);
        vision = new BioBuzzVision(hardwareMap, getAlliance());
        cameraTilt = new BioBuzzCameraTilt(hardwareMap, vision, odometry);

        // INIT: just show whether the camera sees the hive from where you placed the robot.
        while (!isStarted() && !isStopRequested()) {
            vision.update();
            odometry.update();
            cameraTilt.update();
            telemetry.addData("AUTO", "%s alliance (hive tags %d-%d)", getAlliance().label,
                    getAlliance().firstTagId, getAlliance().lastTagId);
            telemetry.addData("Camera", vision.isOk() ? "OK" : "NOT AVAILABLE: " + vision.getError());
            telemetry.addData("Odometry field guess", "x %.1f, y %.1f in, heading %.1f deg",
                    odometry.getXIn(), odometry.getYIn(), odometry.getHeadingDeg());
            telemetry.addData("Start pose", "(%.1f, %.1f, %.0f)", plan.startX, plan.startY, plan.startHeadingDeg);
            telemetry.addData("Shoot pose", "(%.1f, %.1f, %.0f)", plan.shootX, plan.shootY, plan.shootHeadingDeg);
            telemetry.addData("Loading pose", "(%.1f, %.1f, %.0f)", plan.loadingX, plan.loadingY, plan.loadingHeadingDeg);
            telemetry.addData("Hive tags visible", vision.tagFresh()
                    ? String.format("YES (%d)  %.0f in, bearing %.1f deg", vision.getTagsSeen(), vision.getRangeIn(), vision.getBearingDeg())
                    : "no");
            telemetry.update();
            sleep(20);
        }
        if (isStopRequested()) {
            vision.close();
            return;
        }

        ElapsedTime clock = new ElapsedTime();
        ElapsedTime centeredTimer = new ElapsedTime();
        ElapsedTime readyTimer = new ElapsedTime();
        boolean wasCentered = false;
        boolean readyRunning = false;
        int target = BioBuzzConfig.LAUNCHER_DEFAULT_VELOCITY;
        boolean feeding = false;
        String status = "SEARCHING";

        try {
            launcher.setVelocity(target);

            // Navigate from the alliance-specific wall start to its editable firing pose.
            status = "MOVING TO SHOOT POSE";
            if (!moveToPose(plan.shootX, plan.shootY, plan.shootHeadingDeg,
                    BioBuzzConfig.AUTO_PARK_START_SEC - 1.0, clock)) {
                status = "SHOOT POSE NOT REACHED - HOLDING POSITION";
            }

            while (opModeIsActive() && clock.seconds() < STOP_AT_SEC) {
                vision.update();
                odometry.update();
                cameraTilt.update();

                // Reserve the final 9 s for the wall-parallel loading-zone approach. Encoder
                // odometry returns the robot to its starting heading if vision has lost the Hive.
                if (clock.seconds() >= BioBuzzConfig.AUTO_PARK_START_SEC) {
                    status = "PARKING";
                    turn(0);
                    setIntake(0);
                    windmillServo.setPower(0);
                    launcher.setVelocity(0);
                    boolean parked = moveToPose(plan.loadingX, plan.loadingY, plan.loadingHeadingDeg,
                            STOP_AT_SEC, clock);
                    status = parked ? "LOADING ZONE POSE REACHED" : "LOADING ROUTE INCOMPLETE - STOPPED SAFELY";
                    telemetry.addData("Status", status);
                    telemetry.addData("Odometry", "x %.1f, y %.1f in, heading %.1f deg",
                            odometry.getXIn(), odometry.getYIn(), odometry.getHeadingDeg());
                    telemetry.update();
                    break;
                }

                // ---------- TURN: search, then center on the tags ----------
                boolean centered = false;
                if (vision.tagFresh()) {
                    double error = vision.getBearingDeg() - BioBuzzConfig.BEARING_OFFSET_DEG;
                    if (Math.abs(error) <= BioBuzzConfig.AIM_DEADBAND_DEG) {
                        centered = true;
                        turn(0);
                        status = "CENTERED";
                    } else {
                        double p = Range.clip(Math.abs(error) * BioBuzzConfig.AIM_KP,
                                BioBuzzConfig.AIM_MIN_POWER, BioBuzzConfig.AIM_MAX_POWER);
                        turn(BioBuzzConfig.TURN_SIGN * Math.signum(error) * p);
                        status = "TURNING TO TAGS";
                    }
                } else if (!vision.isOk()) {
                    // Camera failed to start: nothing to aim with, so don't spin around for 30 s.
                    turn(0);
                    status = "CAMERA NOT AVAILABLE";
                } else if (!vision.hasRange()) {
                    // No tags seen (or lost for more than ~2 s): sweep left/right until we find them.
                    double dir = (((int) (clock.seconds() / SCAN_SWEEP_SEC)) % 2 == 0) ? 1.0 : -1.0;
                    turn(dir * SCAN_POWER);
                    status = "SEARCHING";
                } else {
                    // Tags dropped out for a moment: hold still instead of spinning blindly.
                    turn(0);
                    status = "TAGS LOST - WAITING";
                }

                if (centered) {
                    if (!wasCentered) {
                        centeredTimer.reset();
                        wasCentered = true;
                    }
                } else {
                    wasCentered = false;
                }
                boolean aimedForShot = centered && centeredTimer.seconds() >= CENTERED_HOLD_SEC;

                // ---------- LAUNCHER: official StarterBot target, frozen while feeding ----------
                launcher.setVelocity(target);
                int margin = Math.max(BioBuzzConfig.LAUNCHER_MIN_READY_MARGIN,
                        (int) (target * BioBuzzConfig.LAUNCHER_READY_MARGIN_FRACTION));

                boolean atSpeed = launcher.getVelocity() > target - margin;
                if (atSpeed) {
                    if (!readyRunning) {
                        readyTimer.reset();
                        readyRunning = true;
                    }
                } else {
                    readyRunning = false;
                }
                boolean launcherReady = atSpeed && readyTimer.seconds() >= BioBuzzConfig.READY_STABLE_SEC;

                // ---------- FEED: only when centered AND launcher at speed ----------
                feeding = aimedForShot && launcherReady;
                if (feeding) {
                    windmillServo.setPower(1);
                    setIntake(BioBuzzConfig.INTAKE_FEED_POWER);
                    status = "FIRING";
                } else {
                    windmillServo.setPower(0);
                    setIntake(0);
                }

                telemetry.addData("Status", status);
                telemetry.addData("Time", "%.1f s", clock.seconds());
                telemetry.addData("Hive tags", vision.tagFresh()
                        ? String.format("%d seen, %.0f in, %.1f deg", vision.getTagsSeen(), vision.getRangeIn(), vision.getBearingDeg())
                        : "not visible");
                telemetry.addData("Launcher", "%.0f / %d ticks/s", launcher.getVelocity(), target);
                telemetry.addData("Camera tilt", !cameraTilt.isAvailable() ? "not configured"
                        : String.format("%.3f  Hive position %s  elev %.1f deg",
                        cameraTilt.getPosition(), cameraTilt.hasTargetPosition() ? "tracked" : "not yet acquired",
                        vision.getElevationDeg()));
                telemetry.addData("Odometry (relative)", "x %.1f, y %.1f in, heading %.1f deg",
                        odometry.getXIn(), odometry.getYIn(), odometry.getHeadingDeg());
                telemetry.update();
            }
        } finally {
            turn(0);
            setIntake(0);
            windmillServo.setPower(0);
            launcher.setVelocity(0);
            vision.close();
        }
    }

    private void initHardware() {
        leftDrive = BioBuzzHardware.get(hardwareMap, DcMotor.class, BioBuzzConfig.LEFT_DRIVE_NAME, "leftDrive");
        rightDrive = BioBuzzHardware.get(hardwareMap, DcMotor.class, BioBuzzConfig.RIGHT_DRIVE_NAME, "rightDrive");
        intake = hardwareMap.get(DcMotor.class, BioBuzzConfig.INTAKE_NAME);
        launcher = hardwareMap.get(DcMotorEx.class, BioBuzzConfig.LAUNCHER_NAME);
        windmillServo = hardwareMap.get(CRServo.class, BioBuzzConfig.WINDMILL_NAME);
        leftIntakeServo = BioBuzzHardware.get(hardwareMap, CRServo.class,
                BioBuzzConfig.LEFT_INTAKE_SERVO_NAME, "leftIntakeServo");
        rightIntakeServo = BioBuzzHardware.get(hardwareMap, CRServo.class,
                BioBuzzConfig.RIGHT_INTAKE_SERVO_NAME, "rightIntakeServo");

        // Same directions as teleop
        leftDrive.setDirection(DcMotor.Direction.FORWARD);
        rightDrive.setDirection(DcMotor.Direction.REVERSE);
        intake.setDirection(DcMotor.Direction.FORWARD);
        rightIntakeServo.setDirection(DcMotorSimple.Direction.REVERSE);
        windmillServo.setDirection(DcMotorSimple.Direction.REVERSE);

        leftDrive.setZeroPowerBehavior(BRAKE);
        rightDrive.setZeroPowerBehavior(BRAKE);
        intake.setZeroPowerBehavior(BRAKE);

        launcher.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        launcher.setPIDFCoefficients(DcMotor.RunMode.RUN_USING_ENCODER,
                new PIDFCoefficients(BioBuzzConfig.LAUNCHER_P, BioBuzzConfig.LAUNCHER_I,
                        BioBuzzConfig.LAUNCHER_D, BioBuzzConfig.LAUNCHER_F));

        turn(0);
        setIntake(0);
        windmillServo.setPower(0);
    }

    /** Turn in place. Positive = clockwise (same convention as teleop). */
    private void turn(double rotate) {
        leftDrive.setPower(rotate);
        rightDrive.setPower(-rotate);
    }

    private void setIntake(double p) {
        intake.setPower(p);
        leftIntakeServo.setPower(p);
        rightIntakeServo.setPower(p);
    }

    /** Tank-turn to a field bearing, drive straight with heading correction, then face the requested heading. */
    private boolean moveToPose(double x, double y, double finalHeadingDeg,
                               double deadlineSec, ElapsedTime clock) {
        if (x < -60 || x > 60 || y < -60 || y > 60) return false; // keep a 12 in perimeter margin
        odometry.update();
        double dx = x - odometry.getXIn();
        double dy = y - odometry.getYIn();
        double distance = Math.hypot(dx, dy);
        if (distance > 1.0) {
            double travelHeading = Math.toDegrees(Math.atan2(dy, dx));
            if (!tankTurnTo(travelHeading, deadlineSec, clock)) return false;
            if (!driveStraight(distance, travelHeading, deadlineSec, clock)) return false;
        }
        return tankTurnTo(finalHeadingDeg, deadlineSec, clock);
    }

    private boolean driveStraight(double distanceIn, double headingDeg, double deadlineSec, ElapsedTime clock) {
        double startX = odometry.getXIn();
        double startY = odometry.getYIn();
        double heading = Math.toRadians(headingDeg);
        while (opModeIsActive() && clock.seconds() < deadlineSec && clock.seconds() < STOP_AT_SEC - 0.15) {
            odometry.update();
            double progress = (odometry.getXIn() - startX) * Math.cos(heading)
                    + (odometry.getYIn() - startY) * Math.sin(heading);
            double remaining = distanceIn - progress;
            if (remaining <= 1.0) { tankTurn(0); return true; }
            double error = normalizeDegrees(headingDeg - odometry.getHeadingDeg());
            double correction = Range.clip(-error * 0.012, -0.18, 0.18);
            drive(AUTO_DRIVE_POWER, correction);
            telemetry.addData("Drive to pose", "%.1f / %.1f in; heading error %.1f deg", progress, distanceIn, error);
            telemetry.update();
            sleep(10);
        }
        tankTurn(0);
        return false;
    }

    private boolean tankTurnTo(double targetHeadingDeg, double deadlineSec, ElapsedTime clock) {
        while (opModeIsActive() && clock.seconds() < deadlineSec && clock.seconds() < STOP_AT_SEC - 0.15) {
            odometry.update();
            double error = normalizeDegrees(targetHeadingDeg - odometry.getHeadingDeg());
            if (Math.abs(error) <= PARK_HEADING_TOLERANCE_DEG) {
                tankTurn(0);
                return true;
            }
            double power = Range.clip(Math.abs(error) * PARK_TURN_KP, PARK_TURN_MIN, PARK_TURN_MAX);
            tankTurn(-Math.signum(error) * power); // negative motor command is a left/CCW turn
            telemetry.addData("Tank turn", "heading %.1f / %.1f deg", odometry.getHeadingDeg(), targetHeadingDeg);
            telemetry.update();
            sleep(10);
        }
        tankTurn(0);
        return false;
    }

    /** Tank steering: equal/opposite motor commands rotate in place. */
    private void tankTurn(double rotate) { turn(rotate); }

    private void drive(double forward, double rotate) {
        double left = forward + rotate;
        double right = forward - rotate;
        double scale = Math.max(1.0, Math.max(Math.abs(left), Math.abs(right)));
        leftDrive.setPower(left / scale);
        rightDrive.setPower(right / scale);
    }

    private static double normalizeDegrees(double angle) {
        while (angle > 180) angle -= 360;
        while (angle < -180) angle += 360;
        return angle;
    }
}
