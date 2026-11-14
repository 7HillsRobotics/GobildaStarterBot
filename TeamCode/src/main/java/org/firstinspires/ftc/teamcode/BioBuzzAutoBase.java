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
 *   4. Once centered it fires whenever the launcher is at speed (speed set from tag distance).
 *      If the tags jiggle off-center (the hive tips and moves), it stops feeding, re-centers,
 *      and keeps going.
 *   5. Everything shuts off just before the 30 s AUTO ends.
 *
 * The robot never drives forward/back in auto, only turns, so it stays where it was placed.
 * Aim gains, tag IDs, and the launcher speed math are shared with teleop (BioBuzzConfig.java).
 */
public abstract class BioBuzzAutoBase extends LinearOpMode {

    protected abstract BioBuzzConfig.Alliance getAlliance();

    // Only used here, so they are not in BioBuzzConfig.
    private static final double STOP_AT_SEC = 29.5;       // AUTO is 30 s
    private static final double SCAN_POWER = 0.18;        // turn speed while searching
    private static final double SCAN_SWEEP_SEC = 0.9;     // switch sweep direction this often
    private static final double CENTERED_HOLD_SEC = 0.25; // centered this long before feeding

    private DcMotor leftDrive, rightDrive, intake;
    private DcMotorEx launcher;
    private CRServo leftIntakeServo, rightIntakeServo, windmillServo;
    private BioBuzzVision vision;

    @Override
    public void runOpMode() {
        initHardware();
        vision = new BioBuzzVision(hardwareMap, getAlliance());

        // INIT: just show whether the camera sees the hive from where you placed the robot.
        while (!isStarted() && !isStopRequested()) {
            vision.update();
            telemetry.addData("AUTO", "%s alliance (hive tags %d-%d)", getAlliance().label,
                    getAlliance().firstTagId, getAlliance().lastTagId);
            telemetry.addData("Camera", vision.isOk() ? "OK" : "NOT AVAILABLE: " + vision.getError());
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

            while (opModeIsActive() && clock.seconds() < STOP_AT_SEC) {
                vision.update();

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

                // ---------- LAUNCHER: speed from distance, frozen while feeding ----------
                if (!feeding && vision.hasRange()) {
                    target = Range.clip((int) Math.round(BioBuzzConfig.velocityForDistance(vision.getRangeIn())),
                            BioBuzzConfig.LAUNCHER_MIN_ALLOWED, BioBuzzConfig.LAUNCHER_MAX_ALLOWED);
                }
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
        leftDrive = hardwareMap.get(DcMotor.class, BioBuzzConfig.LEFT_DRIVE_NAME);
        rightDrive = hardwareMap.get(DcMotor.class, BioBuzzConfig.RIGHT_DRIVE_NAME);
        intake = hardwareMap.get(DcMotor.class, BioBuzzConfig.INTAKE_NAME);
        launcher = hardwareMap.get(DcMotorEx.class, BioBuzzConfig.LAUNCHER_NAME);
        windmillServo = hardwareMap.get(CRServo.class, BioBuzzConfig.WINDMILL_NAME);
        leftIntakeServo = hardwareMap.get(CRServo.class, BioBuzzConfig.LEFT_INTAKE_SERVO_NAME);
        rightIntakeServo = hardwareMap.get(CRServo.class, BioBuzzConfig.RIGHT_INTAKE_SERVO_NAME);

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
}
