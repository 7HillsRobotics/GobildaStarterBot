package org.firstinspires.ftc.teamcode;

import static com.qualcomm.robotcore.hardware.DcMotor.ZeroPowerBehavior.BRAKE;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.util.ElapsedTime;

/*
 * ============================  BioBuzzAutoMin  (minimum-risk auto)  ============================
 * Works for BOTH alliances. No camera, no shooting, nothing that can go wrong except driving.
 *
 * From the BIOBUZZ manual (section 10.5.4):
 *   LEAVE (3 pts) = the robot is no longer contacting the perimeter wall at the END of AUTO.
 *   PARK  (5 pts) = the robot is at least partially in the LOADING ZONE at the END of AUTO.
 *   Robots start touching the perimeter wall and may NOT start in the LOADING ZONE.
 *
 * So the points are judged where the robot ENDS, not on the way. This auto drives OUT away from the
 * wall, optionally comes part-way BACK, and stops. With the defaults it ends OUT_INCHES - BACK_INCHES
 * (= 30 in) off the wall = LEAVE, 3 points. It does NOT drive into the LOADING ZONE (that needs to know
 * where your start spot is relative to the zone; see BACK_INCHES below).
 *
 * INIT (gamepad1): D-pad Up   = drive FORWARD to get off the wall (robot's BACK is against the wall)
 *                  D-pad Down = drive BACKWARD to get off the wall (robot's FRONT is against the wall)
 * The Driver Station shows the chosen direction. Check it before you press START.
 *
 * SAFETY: if the drive encoders don't move in the first 0.4 s, it stops instead of driving blind.
 *         Everything is off by 29.5 s.
 */
@Autonomous(name = "BioBuzz Auto MIN (Leave only)", group = "StarterBot")
public class BioBuzzAutoMin extends LinearOpMode {

    // ---- The only numbers that matter ----
    /** How far to drive away from the wall, inches. */
    private static final double OUT_INCHES = 30.0;
    /** How far to drive back toward the wall afterwards, inches. MUST stay smaller than OUT_INCHES or the
     *  robot ends up touching the wall again and loses LEAVE. 0 = don't come back (safest). */
    private static final double BACK_INCHES = 0.0;
    private static final double DRIVE_POWER = 0.4;

    // ---- Drive geometry: tune to the actual Starterbot drivetrain in BioBuzzConfig. ----
    private static final double TICKS_PER_INCH = BioBuzzConfig.DRIVE_ENCODER_TICKS_PER_WHEEL_REV
            / (Math.PI * BioBuzzConfig.DRIVE_WHEEL_DIAMETER_IN);

    private static final double STRAIGHT_KP = 0.002;   // keeps it driving straight using left/right encoders
    private static final double STOP_AT_SEC = 29.5;
    private static final double ENCODER_CHECK_SEC = 0.4;
    private static final double MAX_DRIVE_SEC = 4.0;   // per leg, if the target distance is never reached

    private DcMotor leftDrive, rightDrive;
    private final ElapsedTime clock = new ElapsedTime();
    private boolean driveForwardToLeave = true;

    @Override
    public void runOpMode() {
        leftDrive = BioBuzzHardware.get(hardwareMap, DcMotor.class, BioBuzzConfig.LEFT_DRIVE_NAME, "leftDrive");
        rightDrive = BioBuzzHardware.get(hardwareMap, DcMotor.class, BioBuzzConfig.RIGHT_DRIVE_NAME, "rightDrive");
        leftDrive.setDirection(DcMotor.Direction.FORWARD);
        rightDrive.setDirection(DcMotor.Direction.REVERSE);   // same as teleop
        leftDrive.setZeroPowerBehavior(BRAKE);
        rightDrive.setZeroPowerBehavior(BRAKE);
        stopDrive();

        while (!isStarted() && !isStopRequested()) {
            if (gamepad1.dpad_up) driveForwardToLeave = true;
            if (gamepad1.dpad_down) driveForwardToLeave = false;
            telemetry.addLine("BioBuzzAutoMin: drive off the wall, no shooting");
            telemetry.addData("Direction [D-pad]", driveForwardToLeave
                    ? "FORWARD  (robot's BACK is against the wall)"
                    : "BACKWARD (robot's FRONT is against the wall)");
            telemetry.addData("Plan", "out %.0f in, back %.0f in = ends %.0f in off the wall",
                    OUT_INCHES, BACK_INCHES, OUT_INCHES - BACK_INCHES);
            telemetry.update();
            sleep(20);
        }
        if (isStopRequested()) return;

        clock.reset();
        boolean success;
        try {
            double dir = driveForwardToLeave ? 1.0 : -1.0;
            success = driveStraight(dir * OUT_INCHES, "OUT");
            if (success && BACK_INCHES > 0 && opModeIsActive()) {
                sleep(300);
                success = driveStraight(-dir * Math.min(BACK_INCHES, OUT_INCHES - 6.0), "BACK");
            }
        } finally {
            stopDrive();
        }
        telemetry.addData("Status", success ? "LEAVE ROUTE COMPLETE" : "ABORTED - STOPPED SAFELY");
        telemetry.update();
    }

    /** Drive straight with encoders. Negative inches = backward. Returns false if it had to abort. */
    private boolean driveStraight(double inches, String label) {
        leftDrive.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
        rightDrive.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
        leftDrive.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        rightDrive.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);

        double targetTicks = Math.abs(inches) * TICKS_PER_INCH;
        double dir = Math.signum(inches);
        ElapsedTime leg = new ElapsedTime();

        while (opModeIsActive() && clock.seconds() < STOP_AT_SEC && leg.seconds() < MAX_DRIVE_SEC) {
            double l = leftDrive.getCurrentPosition();
            double r = rightDrive.getCurrentPosition();
            double traveled = (Math.abs(l) + Math.abs(r)) / 2.0;

            if (leg.seconds() > ENCODER_CHECK_SEC && traveled < 5) {
                stopDrive();
                telemetry.addData("Status", "ENCODERS NOT READING - STOPPED (%s)", label);
                telemetry.update();
                return false;
            }

            double remaining = targetTicks - traveled;
            if (remaining <= 0) break;

            // Ease off over the last 6 inches so it stops where we want.
            double slowZone = 6.0 * TICKS_PER_INCH;
            double speed = (remaining < slowZone) ? Math.max(0.15, DRIVE_POWER * remaining / slowZone) : DRIVE_POWER;

            // If the left side has gone farther than the right, trim it back (sign flips going backward).
            double drift = (Math.abs(l) - Math.abs(r)) * STRAIGHT_KP;
            double forward = dir * speed;
            double rotate = -dir * drift;
            double left = forward + rotate;
            double right = forward - rotate;
            double max = Math.max(Math.abs(left), Math.abs(right));
            if (max > 1.0) {
                left /= max;
                right /= max;
            }
            leftDrive.setPower(left);
            rightDrive.setPower(right);

            telemetry.addData("Status", "%s: %.1f / %.1f in", label, traveled / TICKS_PER_INCH, Math.abs(inches));
            telemetry.update();
        }
        stopDrive();
        double finalTravel = (Math.abs(leftDrive.getCurrentPosition())
                + Math.abs(rightDrive.getCurrentPosition())) / 2.0;
        return finalTravel >= targetTicks - 5.0;
    }

    private void stopDrive() {
        leftDrive.setPower(0);
        rightDrive.setPower(0);
    }
}
