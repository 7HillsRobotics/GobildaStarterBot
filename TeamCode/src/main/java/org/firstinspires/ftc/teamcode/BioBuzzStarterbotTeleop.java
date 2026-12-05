/*   MIT License
 *   Copyright (c) [2026] [Base 10 Assets, LLC]
 *
 *   Permission is hereby granted, free of charge, to any person obtaining a copy
 *   of this software and associated documentation files (the "Software"), to deal
 *   in the Software without restriction, including without limitation the rights
 *   to use, copy, modify, merge, publish, distribute, sublicense, and/or sell
 *   copies of the Software, and to permit persons to whom the Software is
 *   furnished to do so, subject to the following conditions:

 *   The above copyright notice and this permission notice shall be included in all
 *   copies or substantial portions of the Software.

 *   THE SOFTWARE IS PROVIDED "AS IS", WITHOUT WARRANTY OF ANY KIND, EXPRESS OR
 *   IMPLIED, INCLUDING BUT NOT LIMITED TO THE WARRANTIES OF MERCHANTABILITY,
 *   FITNESS FOR A PARTICULAR PURPOSE AND NONINFRINGEMENT. IN NO EVENT SHALL THE
 *   AUTHORS OR COPYRIGHT HOLDERS BE LIABLE FOR ANY CLAIM, DAMAGES OR OTHER
 *   LIABILITY, WHETHER IN AN ACTION OF CONTRACT, TORT OR OTHERWISE, ARISING FROM,
 *   OUT OF OR IN CONNECTION WITH THE SOFTWARE OR THE USE OR OTHER DEALINGS IN THE
 *   SOFTWARE.
 */

package org.firstinspires.ftc.teamcode;

import static com.qualcomm.robotcore.hardware.DcMotor.ZeroPowerBehavior.BRAKE;

import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.hardware.CRServo;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.PIDFCoefficients;
import com.qualcomm.robotcore.util.ElapsedTime;
import com.qualcomm.robotcore.util.Range;

/*
 * ============================  TWO-DRIVER TELEOP (shared base)  ============================
 * Pick "BioBuzz Teleop BLUE" or "BioBuzz Teleop RED" on the Driver Station; both extend this class.
 * All tunable numbers are in BioBuzzConfig.java.
 *
 * DRIVER 1 (gamepad1) - DRIVES
 *   Left stick Y ......... forward / back
 *   Right stick X ........ turn
 *   Left bumper (hold) ... precision mode (40% speed)
 *   Right bumper (hold) .. AUTO-AIM: robot turns itself to face YOUR alliance's hive tags.
 *                          You keep driving forward/back; the robot handles the turning.
 *                          Controller rumbles when you are lined up.
 *
 * DRIVER 2 (gamepad2) - INTERNALS
 *   Right trigger ........ intake in            Left trigger ... intake reverse (unjam)
 *   A .................... toggle continuous intake
 *   Right bumper (hold) .. spin up launcher; windmill auto-feeds as soon as launcher is ready
 *   Left bumper (hold) ... (with right bumper) FORCE feed even if launcher is not "ready"
 *   X .................... toggle AUTO speed preset / MANUAL speed
 *   D-pad Up / Down ...... AUTO mode: trim preset +/- one step; MANUAL mode: raise/lower speed
 *   Y .................... reset trim / manual speed to default
 *   Controller rumbles when launcher is ready to fire.
 */
public abstract class BioBuzzStarterbotTeleop extends OpMode {

    /** Which alliance's hive tags to aim at. */
    protected abstract BioBuzzConfig.Alliance getAlliance();

    // ---------------- Hardware ----------------
    private DcMotor leftDrive = null;
    private DcMotor rightDrive = null;
    private DcMotorEx launcher = null;
    private DcMotor intake = null;
    private CRServo leftIntakeServo = null;
    private CRServo rightIntakeServo = null;
    private CRServo windmillServo = null;
    private BioBuzzOdometry odometry;
    private BioBuzzCameraTilt cameraTilt;

    // ---------------- Vision ----------------
    private BioBuzzVision vision = null;

    // ---------------- Launcher state ----------------
    private int launcherTargetVelocity = BioBuzzConfig.LAUNCHER_DEFAULT_VELOCITY;
    private int launcherMinVelocity;
    private boolean autoSpeedEnabled = true;
    private int speedTrim = 0;                                                  // used in AUTO mode
    private int manualVelocity = BioBuzzConfig.LAUNCHER_DEFAULT_VELOCITY;       // used in MANUAL mode
    private boolean launcherReady = false;
    private boolean feeding = false;
    private final ElapsedTime readyTimer = new ElapsedTime();
    private boolean readyTimerRunning = false;
    private boolean wasReady = false;

    // ---------------- Edge detection ----------------
    private boolean prevDpadUp = false, prevDpadDown = false;
    private boolean prevA2 = false, prevX2 = false, prevY2 = false;

    // ---------------- Intake / drive state ----------------
    private boolean autoIntakeEnabled = false;
    private double intakePower;
    private double leftPower;
    private double rightPower;
    private boolean aimWasAligned = false;

    @Override
    public void init() {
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

        leftDrive.setZeroPowerBehavior(BRAKE);
        rightDrive.setZeroPowerBehavior(BRAKE);
        intake.setZeroPowerBehavior(BRAKE);
        odometry = new BioBuzzOdometry(leftDrive, rightDrive);

        launcher.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        launcher.setPIDFCoefficients(DcMotor.RunMode.RUN_USING_ENCODER,
                new PIDFCoefficients(BioBuzzConfig.LAUNCHER_P, BioBuzzConfig.LAUNCHER_I,
                        BioBuzzConfig.LAUNCHER_D, BioBuzzConfig.LAUNCHER_F));

        leftIntakeServo.setPower(0);
        rightIntakeServo.setPower(0);
        windmillServo.setPower(0);
        rightIntakeServo.setDirection(DcMotorSimple.Direction.REVERSE);
        windmillServo.setDirection(DcMotorSimple.Direction.REVERSE);

        vision = new BioBuzzVision(hardwareMap, getAlliance());
        cameraTilt = new BioBuzzCameraTilt(hardwareMap, vision, odometry);
        if (!vision.isOk()) {
            // Robot still drives and shoots (manual speed) if the camera is unplugged/misnamed.
            autoSpeedEnabled = false;
            telemetry.addData("CAMERA", "FAILED: " + vision.getError());
        }

        launcherMinVelocity = launcherTargetVelocity - readyMargin(launcherTargetVelocity);
        telemetry.addData("Status", "Initialized");
    }

    @Override
    public void init_loop() {
        vision.update();
        odometry.update();
        cameraTilt.update();

        telemetry.addData("ALLIANCE", "%s  (hive tags %d-%d)", getAlliance().label,
                getAlliance().firstTagId, getAlliance().lastTagId);
        telemetry.addData("Camera", vision.isOk() ? "OK" : "NOT AVAILABLE");
        telemetry.addData("Hive tags visible", vision.tagFresh()
                ? String.format("YES (%d)  %.0f in, bearing %.1f deg", vision.getTagsSeen(), vision.getRangeIn(), vision.getBearingDeg())
                : "no");
        telemetry.update();
    }

    @Override
    public void start() {
        readyTimer.reset();
    }

    @Override
    public void loop() {
        vision.update();
        odometry.update();
        cameraTilt.update();

        // ======================= DRIVER 1: DRIVE =======================
        double driveScale = gamepad1.left_bumper ? BioBuzzConfig.SLOW_MODE_SCALE : 1.0;
        double forward = shape(-gamepad1.left_stick_y) * driveScale;
        double rotate = shape(gamepad1.right_stick_x) * driveScale;

        boolean aiming = gamepad1.right_bumper;
        boolean aligned = false;
        if (aiming && vision.tagFresh()) {
            double error = vision.getBearingDeg() - BioBuzzConfig.BEARING_OFFSET_DEG;
            if (Math.abs(error) <= BioBuzzConfig.AIM_DEADBAND_DEG) {
                aligned = true;
                rotate = 0;
            } else {
                double p = Range.clip(Math.abs(error) * BioBuzzConfig.AIM_KP,
                        BioBuzzConfig.AIM_MIN_POWER, BioBuzzConfig.AIM_MAX_POWER);
                rotate = BioBuzzConfig.TURN_SIGN * Math.signum(error) * p;
            }
        }
        arcadeDrive(forward, rotate);

        // Buzz driver 1 the moment we lock on
        if (aligned && !aimWasAligned) gamepad1.rumble(250);
        aimWasAligned = aligned;

        // ======================= DRIVER 2: INTERNALS =======================
        handleSpeedControls();
        updateLauncherTarget();

        if (gamepad2.a && !prevA2) autoIntakeEnabled = !autoIntakeEnabled;
        prevA2 = gamepad2.a;

        if (Math.abs(gamepad2.right_trigger) > 0.1 || Math.abs(gamepad2.left_trigger) > 0.1) {
            intakePower = gamepad2.right_trigger - gamepad2.left_trigger;
        } else if (autoIntakeEnabled) {
            intakePower = 1.0;
        } else {
            intakePower = 0.0;
        }

        launch(); // may boost intakePower while feeding

        intake.setPower(intakePower);
        leftIntakeServo.setPower(intakePower);
        rightIntakeServo.setPower(intakePower);

        // Buzz driver 2 when ready to fire
        if (launcherReady && !wasReady) gamepad2.rumble(200);
        wasReady = launcherReady;

        // ======================= TELEMETRY =======================
        telemetry.addData("ALLIANCE", getAlliance().label);
        telemetry.addData("Drive", "%s%s", gamepad1.left_bumper ? "SLOW " : "FULL ",
                aiming ? (aligned ? "| AIM: LOCKED" : (vision.tagFresh() ? "| AIM: turning" : "| AIM: NO TAG")) : "");
        telemetry.addData("Hive tags", vision.tagFresh()
                ? String.format("%d seen, %.0f in, %.1f deg", vision.getTagsSeen(), vision.getRangeIn(), vision.getBearingDeg())
                : (vision.everHadRange() ? String.format("lost (last %.0f in)", vision.getRangeIn()) : "not seen"));
        telemetry.addData("Speed mode", autoSpeedEnabled
                ? String.format("AUTO StarterBot preset (trim %+d)", speedTrim)
                : "MANUAL");
        telemetry.addData("Launcher", "%.0f / %d ticks/s (%.0f RPM)", launcher.getVelocity(),
                launcherTargetVelocity, launcherTargetVelocity
                        / BioBuzzConfig.LAUNCHER_TICKS_PER_WHEEL_REV * 60.0);
        telemetry.addData("Camera tilt", !cameraTilt.isAvailable() ? "not configured"
                : String.format("%.3f  Hive position %s  elevation %.1f deg",
                cameraTilt.getPosition(), cameraTilt.hasTargetPosition() ? "tracked" : "not yet acquired",
                vision.getElevationDeg()));
        telemetry.addData("Launcher Status", gamepad2.right_bumper ? (feeding ? "FEEDING" : (launcherReady ? "READY" : "SPINNING UP")) : "IDLE");
        telemetry.addData("Intake", "%s  power %.2f", autoIntakeEnabled ? "AUTO-ON" : "manual", intakePower);
        telemetry.update();
    }

    @Override
    public void stop() {
        if (leftDrive != null) leftDrive.setPower(0);
        if (rightDrive != null) rightDrive.setPower(0);
        if (intake != null) intake.setPower(0);
        if (launcher != null) launcher.setVelocity(0);
        if (leftIntakeServo != null) leftIntakeServo.setPower(0);
        if (rightIntakeServo != null) rightIntakeServo.setPower(0);
        if (windmillServo != null) windmillServo.setPower(0);
        if (vision != null) vision.close();
    }


    // ============================== DRIVE ==============================

    /** Gentle stick curve: fine control near center, full power at the edge. */
    private double shape(double x) {
        double b = BioBuzzConfig.STICK_LINEAR_BLEND;
        return b * x + (1.0 - b) * x * x * x;
    }

    private void arcadeDrive(double forward, double rotate) {
        leftPower = forward + rotate;
        rightPower = forward - rotate;

        double max = Math.max(Math.abs(leftPower), Math.abs(rightPower));
        if (max > 1.0) {
            leftPower /= max;
            rightPower /= max;
        }

        leftDrive.setPower(leftPower);
        rightDrive.setPower(rightPower);
    }

    // ============================== LAUNCHER ==============================

    private static int readyMargin(int target) {
        return Math.max(BioBuzzConfig.LAUNCHER_MIN_READY_MARGIN,
                (int) (target * BioBuzzConfig.LAUNCHER_READY_MARGIN_FRACTION));
    }

    private void handleSpeedControls() {
        // X: toggle AUTO / MANUAL speed (AUTO only possible with a working camera)
        if (gamepad2.x && !prevX2 && vision.isOk()) autoSpeedEnabled = !autoSpeedEnabled;
        prevX2 = gamepad2.x;

        // Y: reset
        if (gamepad2.y && !prevY2) {
            speedTrim = 0;
            manualVelocity = BioBuzzConfig.LAUNCHER_DEFAULT_VELOCITY;
        }
        prevY2 = gamepad2.y;

        int delta = 0;
        if (gamepad2.dpad_up && !prevDpadUp) delta += BioBuzzConfig.LAUNCHER_VELOCITY_STEP;
        if (gamepad2.dpad_down && !prevDpadDown) delta -= BioBuzzConfig.LAUNCHER_VELOCITY_STEP;
        prevDpadUp = gamepad2.dpad_up;
        prevDpadDown = gamepad2.dpad_down;

        if (delta != 0) {
            if (autoSpeedEnabled) speedTrim += delta;
            else manualVelocity += delta;
        }
        manualVelocity = Range.clip(manualVelocity, BioBuzzConfig.LAUNCHER_MIN_ALLOWED, BioBuzzConfig.LAUNCHER_MAX_ALLOWED);
        speedTrim = Range.clip(speedTrim, -400, 400);
    }

    private void updateLauncherTarget() {
        // Freeze the target while feeding so a shaky distance reading can't change speed mid-shot.
        if (!feeding) {
            int target = autoSpeedEnabled
                    ? BioBuzzConfig.LAUNCHER_DEFAULT_VELOCITY + speedTrim
                    : manualVelocity;
            launcherTargetVelocity = Range.clip(target, BioBuzzConfig.LAUNCHER_MIN_ALLOWED, BioBuzzConfig.LAUNCHER_MAX_ALLOWED);
        }
        launcherMinVelocity = launcherTargetVelocity - readyMargin(launcherTargetVelocity);
    }

    private void launch() {
        boolean spin = gamepad2.right_bumper;
        launcher.setVelocity(spin ? launcherTargetVelocity : 0);

        boolean atSpeed = spin && launcher.getVelocity() > launcherMinVelocity;
        if (atSpeed) {
            if (!readyTimerRunning) {
                readyTimer.reset();
                readyTimerRunning = true;
            }
        } else {
            readyTimerRunning = false;
        }
        launcherReady = atSpeed && readyTimer.seconds() >= BioBuzzConfig.READY_STABLE_SEC;

        boolean force = spin && gamepad2.left_bumper;
        feeding = launcherReady || force;

        if (feeding) {
            windmillServo.setPower(0.33);
            intakePower = Math.max(intakePower, BioBuzzConfig.INTAKE_FEED_POWER);
        } else {
            windmillServo.setPower(0);
        }
    }
}
