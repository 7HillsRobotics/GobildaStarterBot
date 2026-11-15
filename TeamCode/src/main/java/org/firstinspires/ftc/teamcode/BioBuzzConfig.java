package org.firstinspires.ftc.teamcode;

/**
 * ===========================  EVERY TUNABLE VALUE LIVES HERE  ===========================
 *
 * Items marked  [VERIFY]  came from the BIOBUZZ Competition Manual or are assumptions about
 *                         your robot: confirm them once.
 * Items marked  [TUNE]    must be measured on the real robot / real field. Defaults are only
 *                         starting guesses.
 *
 * Both teleop and autonomous read from this file, so you only change numbers in one place.
 */
public final class BioBuzzConfig {
    private BioBuzzConfig() {}

    // ==================================================================================
    //  ALLIANCES / APRILTAGS   (BIOBUZZ manual section 9.9)
    // ==================================================================================
    // Each HIVE has two CELLS, and each CELL carries a cluster of FOUR tags (36h11 family):
    //   Red  CELLS: 30-33 (side opposite audience), 34-37 (audience side)
    //   Blue CELLS: 38-41 (audience side),          42-45 (side opposite audience)
    // The tags are on the CELLS, and the HIVE pivots, so the tags MOVE when the hive tips.
    // We aim at the average of every one of OUR alliance's tags the camera can see.
    public enum Alliance {
        BLUE("BLUE", 38, 45),   // [VERIFY]
        RED("RED", 30, 37);     // [VERIFY]

        public final String label;
        public final int firstTagId;
        public final int lastTagId;

        Alliance(String label, int firstTagId, int lastTagId) {
            this.label = label;
            this.firstTagId = firstTagId;
            this.lastTagId = lastTagId;
        }

        public boolean ownsTag(int id) {
            return id >= firstTagId && id <= lastTagId;
        }
    }

    /** Side length of the black AprilTag square, inches (manual: 3.25 in). [VERIFY] */
    public static final double TAG_SIZE_IN = 3.25;

    // ==================================================================================
    //  HARDWARE NAMES   (must match the Robot Configuration on the Control Hub)  [VERIFY]
    // ==================================================================================
    public static final String LEFT_DRIVE_NAME = "leftDrive";
    public static final String RIGHT_DRIVE_NAME = "rightDrive";
    public static final String INTAKE_NAME = "intake";
    public static final String LAUNCHER_NAME = "launcher";
    public static final String WINDMILL_NAME = "windmill";
    public static final String LEFT_INTAKE_SERVO_NAME = "leftIntakeServo";
    public static final String RIGHT_INTAKE_SERVO_NAME = "rightIntakeServo";
    public static final String CAMERA_NAME = "Webcam 1";

    // ==================================================================================
    //  CAMERA   [TUNE]
    // ==================================================================================
    public static final int CAMERA_WIDTH = 640;
    public static final int CAMERA_HEIGHT = 480;
    /** Manual exposure cuts motion blur while driving. Set false if the image gets too dark. */
    public static final boolean USE_MANUAL_EXPOSURE = true;
    public static final int EXPOSURE_MS = 6;
    public static final int CAMERA_GAIN = 250;
    /** Degrees. Add if the launcher points slightly left/right of the camera. Positive = aim point is to the left. */
    public static final double BEARING_OFFSET_DEG = 0.0;
    /** true = the camera is mounted upside down (rotated 180 degrees). The code then un-mirrors left/right
     *  for aiming and flips the Driver Station preview upright. Set false if you remount it right side up. */
    public static final boolean CAMERA_UPSIDE_DOWN = true;

    // ==================================================================================
    //  AUTO-AIM (used in teleop while driver 1 holds right bumper, and in autonomous)  [TUNE]
    // ==================================================================================
    public static final double AIM_DEADBAND_DEG = 2.0;   // "locked on" if within this
    public static final double AIM_KP = 0.018;           // turn power per degree of error
    public static final double AIM_MIN_POWER = 0.10;     // enough to overcome skid-steer friction
    public static final double AIM_MAX_POWER = 0.45;
    /** -1: positive bearing (tag to the left) turns the robot left. Flip to +1 if it turns the wrong way. */
    public static final double TURN_SIGN = -1.0;

    public static final double TAG_FRESH_SEC = 0.25;     // how old a sighting can be and still be used for aiming
    public static final double RANGE_MEMORY_SEC = 2.0;   // keep using the last distance this long after losing the tags
    public static final double RANGE_FILTER = 0.35;      // 0..1, higher = reacts faster to range changes

    // ==================================================================================
    //  LAUNCHER   [TUNE]
    // ==================================================================================
    // Launcher speed is CALCULATED from projectile physics (see velocityForDistance below), not
    // looked up from a table. The ONLY numbers it needs are these five. MEASURE THEM on your robot/field:
    /** Angle of the ball's path leaving the launcher, degrees above horizontal.  [MEASURE] */
    public static final double LAUNCH_ANGLE_DEG = 45.0;
    /** Height of the ball when it leaves the launcher, inches above the floor tiles.  [MEASURE] */
    public static final double LAUNCH_HEIGHT_IN = 12.0;
    /** Height of the CENTER of the upward-facing CELL opening above the floor tiles, inches.
     *  The manual gives the opening size (20 x 14 in) and the pivot axis (43.95 in) but NOT the opening
     *  height; get it from the field CAD or measure a real field.  [MEASURE] */
    public static final double TARGET_HEIGHT_IN = 36.0;
    /** Diameter of the launcher flywheel, inches (96 mm = 3.78 in).  [MEASURE] */
    public static final double LAUNCH_WHEEL_DIAMETER_IN = 96.0 / 25.4;
    /** Ball exit speed divided by flywheel surface speed. A single wheel squeezing a ball against a fixed
     *  hood is ideally 0.5; real launchers usually land between 0.4 and 0.7. THIS IS THE ONE KNOB YOU CALIBRATE:
     *  if shots land short, lower it; if they fly long, raise it.  [CALIBRATE] */
    public static final double WHEEL_TO_BALL_EFFICIENCY = 0.5;

    private static final double GRAVITY_IN_PER_S2 = 386.09;
    private static final double LAUNCHER_TICKS_PER_REV = 28.0;   // motor encoder, direct drive to the wheel

    public static final int LAUNCHER_DEFAULT_VELOCITY = 1250;
    public static final int LAUNCHER_VELOCITY_STEP = 25;
    public static final double LAUNCHER_READY_MARGIN_FRACTION = 0.04;
    public static final int LAUNCHER_MIN_READY_MARGIN = 5;
    public static final int LAUNCHER_MIN_ALLOWED = 50;
    public static final int LAUNCHER_MAX_ALLOWED = 2800;   // 6000 RPM * 28 ticks / 60 sec
    public static final double READY_STABLE_SEC = 0.10;    // must hold speed this long before feeding
    public static final double LAUNCHER_P = 40, LAUNCHER_I = 0, LAUNCHER_D = 0, LAUNCHER_F = 12.5;
    public static final double INTAKE_FEED_POWER = 0.8;    // intake power while feeding the launcher

    /**
     * Launcher velocity (encoder ticks/sec) needed to put the ball into the CELL from a given distance.
     *
     * Projectile motion, ball leaves at speed v and angle a from height h0 and must be at height H
     * after traveling horizontal distance d:
     *
     *     H = h0 + d*tan(a) - g*d^2 / (2 * v^2 * cos^2(a))
     *
     * Solving for v:
     *
     *     v = sqrt( g*d^2 / (2 * cos^2(a) * (h0 + d*tan(a) - H)) )
     *
     * Then ball speed -> flywheel surface speed (divide by efficiency) -> wheel rev/s -> encoder ticks/s.
     *
     * "inches" is the camera's straight-line distance to the tags, used as the horizontal distance
     * (the small height difference is ignored; the efficiency calibration absorbs the rest).
     *
     * If the launch angle can't reach the target from that close (d*tan(a) <= H - h0), no speed works at this
     * fixed angle, so this returns the default speed; back up a little.
     */
    public static double velocityForDistance(double inches) {
        double a = Math.toRadians(LAUNCH_ANGLE_DEG);
        double rise = inches * Math.tan(a) - (TARGET_HEIGHT_IN - LAUNCH_HEIGHT_IN);
        if (rise <= 0) return LAUNCHER_DEFAULT_VELOCITY;

        double cos = Math.cos(a);
        double ballSpeed = Math.sqrt(GRAVITY_IN_PER_S2 * inches * inches / (2.0 * cos * cos * rise)); // in/s
        double surfaceSpeed = ballSpeed / WHEEL_TO_BALL_EFFICIENCY;
        double revPerSec = surfaceSpeed / (Math.PI * LAUNCH_WHEEL_DIAMETER_IN);
        return revPerSec * LAUNCHER_TICKS_PER_REV;
    }

    /** Closest shooting distance (inches) this launch angle can reach the target from. */
    public static double minShootDistanceIn() {
        return (TARGET_HEIGHT_IN - LAUNCH_HEIGHT_IN) / Math.tan(Math.toRadians(LAUNCH_ANGLE_DEG));
    }

    // ==================================================================================
    //  TELEOP DRIVE FEEL   [TUNE]
    // ==================================================================================
    public static final double SLOW_MODE_SCALE = 0.4;
    public static final double STICK_LINEAR_BLEND = 0.6;   // 0.6*x + 0.4*x^3 stick curve
}
