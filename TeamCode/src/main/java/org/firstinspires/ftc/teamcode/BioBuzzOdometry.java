package org.firstinspires.ftc.teamcode;

import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.util.Range;

/**
 * Differential-drive dead-reckoning from the Starterbot's left and right drive encoders.
 * Coordinates use the field convention supplied by the selected auto plan: +X right from the
 * audience, +Y away from the audience, and positive heading turns counter-clockwise.
 *
 * This is not field localization: the route seeds an estimated field pose and wheel slip / encoder
 * scale errors accumulate from there. AprilTags are used for Hive aiming, not pose correction.
 */
public final class BioBuzzOdometry {
    private final DcMotor left;
    private final DcMotor right;
    private final double ticksPerInch;
    private final double trackWidthIn;

    private int lastLeft;
    private int lastRight;
    private double xIn;
    private double yIn;
    private double headingRad;

    public BioBuzzOdometry(DcMotor left, DcMotor right) {
        this.left = left;
        this.right = right;
        double wheelCircumference = Math.PI * BioBuzzConfig.DRIVE_WHEEL_DIAMETER_IN;
        this.ticksPerInch = BioBuzzConfig.DRIVE_ENCODER_TICKS_PER_WHEEL_REV / wheelCircumference;
        this.trackWidthIn = BioBuzzConfig.DRIVE_TRACK_WIDTH_IN;
        resetEncodersAndPose(0, 0, 0);
    }

    public void resetEncodersAndPose(double xIn, double yIn, double headingDeg) {
        left.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
        right.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
        left.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        right.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        this.xIn = xIn;
        this.yIn = yIn;
        this.headingRad = Math.toRadians(headingDeg);
        this.lastLeft = left.getCurrentPosition();
        this.lastRight = right.getCurrentPosition();
    }

    public void update() {
        int leftNow = left.getCurrentPosition();
        int rightNow = right.getCurrentPosition();
        double dLeft = (leftNow - lastLeft) / ticksPerInch;
        double dRight = (rightNow - lastRight) / ticksPerInch;
        lastLeft = leftNow;
        lastRight = rightNow;

        double dHeading = (dRight - dLeft) / trackWidthIn;
        double dCenter = (dLeft + dRight) / 2.0;
        double midHeading = headingRad + dHeading / 2.0;
        xIn += dCenter * Math.cos(midHeading);
        yIn += dCenter * Math.sin(midHeading);
        headingRad = normalize(headingRad + dHeading);
    }

    public double getXIn() { return xIn; }
    public double getYIn() { return yIn; }
    public double getHeadingDeg() { return Math.toDegrees(headingRad); }

    /** Bearing in degrees from the robot's forward axis to a target in this same coordinate frame. */
    public double bearingToDeg(double targetXIn, double targetYIn) {
        double worldBearing = Math.atan2(targetYIn - yIn, targetXIn - xIn);
        return Math.toDegrees(normalize(worldBearing - headingRad));
    }

    public double distanceToIn(double targetXIn, double targetYIn) {
        return Math.hypot(targetXIn - xIn, targetYIn - yIn);
    }

    public static double clipFieldCoordinate(double coordinateIn) {
        return Range.clip(coordinateIn, -72.0, 72.0);
    }

    private static double normalize(double angleRad) {
        while (angleRad > Math.PI) angleRad -= 2.0 * Math.PI;
        while (angleRad < -Math.PI) angleRad += 2.0 * Math.PI;
        return angleRad;
    }
}
