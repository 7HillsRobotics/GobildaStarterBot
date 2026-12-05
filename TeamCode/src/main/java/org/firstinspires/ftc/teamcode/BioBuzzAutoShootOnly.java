package org.firstinspires.ftc.teamcode;

import static com.qualcomm.robotcore.hardware.DcMotor.ZeroPowerBehavior.BRAKE;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.hardware.CRServo;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.PIDFCoefficients;
import com.qualcomm.robotcore.util.ElapsedTime;
import com.qualcomm.robotcore.util.Range;

import java.util.Locale;

/**
 * ============================  BioBuzzAutoShootOnly  ============================
 * Basic shooting-only autonomous mode.
 *
 * Sequence:
 *   1. Driver can pick Alliance in Init loop (Gamepad 1: D-pad Up = BLUE, D-pad Down = RED).
 *   2. Upon START, spins up the launcher flywheel to target speed.
 *   3. If camera sees alliance Hive AprilTags, auto-aims to center on the Hive.
 *   4. Once the launcher wheel reaches speed (and aligned if vision is active),
 *      engages the windmill servo & intake to feed balls into the shooter.
 *   5. Shuts off all motors automatically at 29.5 seconds.
 */
@Autonomous(name = "BioBuzz Auto Shoot Only", group = "StarterBot")
public class BioBuzzAutoShootOnly extends LinearOpMode {

    private static final double STOP_AT_SEC = 29.5;
    private static final double CENTERED_HOLD_SEC = 0.20;

    private DcMotor leftDrive, rightDrive, intake;
    private DcMotorEx launcher;
    private CRServo leftIntakeServo, rightIntakeServo, windmillServo;
    private BioBuzzVision vision;
    private BioBuzzConfig.Alliance alliance = BioBuzzConfig.Alliance.BLUE;

    @Override
    public void runOpMode() {
        initHardware();

        // INIT LOOP: Select alliance and check camera
        while (!isStarted() && !isStopRequested()) {
            if (gamepad1.dpad_up) alliance = BioBuzzConfig.Alliance.BLUE;
            if (gamepad1.dpad_down) alliance = BioBuzzConfig.Alliance.RED;

            if (vision == null || vision.getAlliance() != alliance) {
                if (vision != null) vision.close();
                vision = new BioBuzzVision(hardwareMap, alliance);
            }

            vision.update();

            telemetry.addLine("=== BioBuzz Auto Shoot Only ===");
            telemetry.addData("Alliance [D-pad Up/Down]", "%s (hive tags %d-%d)",
                    alliance.label, alliance.firstTagId, alliance.lastTagId);
            telemetry.addData("Camera", vision.isOk() ? "OK" : "NOT AVAILABLE (" + vision.getError() + ")");
            telemetry.addData("Hive tags visible", vision.tagFresh()
                    ? String.format(Locale.US, "YES (%d)  %.0f in, bearing %.1f deg",
                    vision.getTagsSeen(), vision.getRangeIn(), vision.getBearingDeg())
                    : "NO");
            telemetry.addData("Launcher Target Speed", "%d ticks/s", BioBuzzConfig.LAUNCHER_DEFAULT_VELOCITY);
            telemetry.update();
            sleep(20);
        }

        if (isStopRequested()) {
            if (vision != null) vision.close();
            return;
        }

        ElapsedTime clock = new ElapsedTime();
        ElapsedTime readyTimer = new ElapsedTime();
        ElapsedTime centeredTimer = new ElapsedTime();
        boolean readyRunning = false;
        boolean wasCentered = false;

        int targetVelocity = BioBuzzConfig.LAUNCHER_DEFAULT_VELOCITY;
        int margin = Math.max(BioBuzzConfig.LAUNCHER_MIN_READY_MARGIN,
                (int) (targetVelocity * BioBuzzConfig.LAUNCHER_READY_MARGIN_FRACTION));
        int minReadyVelocity = targetVelocity - margin;

        try {
            // Spin up launcher flywheel immediately
            launcher.setVelocity(targetVelocity);

            while (opModeIsActive() && clock.seconds() < STOP_AT_SEC) {
                if (vision != null) vision.update();

                // 1. Auto-aim if vision tags are visible
                boolean centered;
                if (vision != null && vision.isOk() && vision.tagFresh()) {
                    double error = vision.getBearingDeg() - BioBuzzConfig.BEARING_OFFSET_DEG;
                    if (Math.abs(error) <= BioBuzzConfig.AIM_DEADBAND_DEG) {
                        centered = true;
                        stopDrive();
                    } else {
                        centered = false;
                        double p = Range.clip(Math.abs(error) * BioBuzzConfig.AIM_KP,
                                BioBuzzConfig.AIM_MIN_POWER, BioBuzzConfig.AIM_MAX_POWER);
                        turn(BioBuzzConfig.TURN_SIGN * Math.signum(error) * p);
                    }
                } else {
                    centered = true;
                    stopDrive();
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

                // 2. Check if launcher flywheel is up to speed
                double currentVel = launcher.getVelocity();
                boolean atSpeed = currentVel >= minReadyVelocity;
                if (atSpeed) {
                    if (!readyRunning) {
                        readyTimer.reset();
                        readyRunning = true;
                    }
                } else {
                    readyRunning = false;
                }
                boolean launcherReady = atSpeed && readyTimer.seconds() >= BioBuzzConfig.READY_STABLE_SEC;

                // 3. Feed & shoot when launcher is ready and robot is aimed
                boolean feeding = launcherReady && aimedForShot;
                if (feeding) {
                    windmillServo.setPower(1.0);
                    setIntakePower(BioBuzzConfig.INTAKE_FEED_POWER);
                } else {
                    windmillServo.setPower(0.0);
                    setIntakePower(0.0);
                }

                // Telemetry feedback
                telemetry.addData("Status", feeding ? "FIRING!" : (launcherReady ? "READY - ALIGNING" : "SPINNING UP WHEEL"));
                telemetry.addData("Time", "%.1f / %.1f s", clock.seconds(), STOP_AT_SEC);
                telemetry.addData("Launcher Velocity", "%.0f / %d ticks/s (min %d)",
                        currentVel, targetVelocity, minReadyVelocity);
                telemetry.addData("Launcher Ready", launcherReady ? "YES" : "NO");
                telemetry.addData("Target Aimed", centered ? "YES" : "NO");
                telemetry.update();
            }
        } finally {
            stopDrive();
            setIntakePower(0);
            windmillServo.setPower(0);
            launcher.setVelocity(0);
            if (vision != null) vision.close();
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

        stopDrive();
        setIntakePower(0);
        windmillServo.setPower(0);
    }

    private void stopDrive() {
        leftDrive.setPower(0);
        rightDrive.setPower(0);
    }

    private void turn(double rotate) {
        leftDrive.setPower(rotate);
        rightDrive.setPower(-rotate);
    }

    private void setIntakePower(double p) {
        intake.setPower(p);
        leftIntakeServo.setPower(p);
        rightIntakeServo.setPower(p);
    }
}
