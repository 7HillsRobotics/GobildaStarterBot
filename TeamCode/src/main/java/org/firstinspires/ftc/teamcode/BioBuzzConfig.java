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
    public static final String LEFT_DRIVE_NAME = "left_drive";
    public static final String RIGHT_DRIVE_NAME = "right_drive";
    public static final String INTAKE_NAME = "intake";
    public static final String LAUNCHER_NAME = "launcher";
    public static final String WINDMILL_NAME = "windmill";
    public static final String LEFT_INTAKE_SERVO_NAME = "left_intake_servo";
    public static final String RIGHT_INTAKE_SERVO_NAME = "right_intake_servo";
    public static final String CAMERA_NAME = "Webcam 1";
    /** Optional positional servo for vertical camera tilt; must match the Control Hub config. */
    public static final String CAMERA_TILT_SERVO_NAME = "cameraServo";

    /** Manual Fig. 9-10: upward CELL opening is 53.5-65.6 in above the tiles. */
    public static final double TARGET_HEIGHT_IN = (53.5 + 65.6) / 2.0;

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
    /** Camera lens height above the field tiles. This is separate from the ball exit height. */
    public static final double CAMERA_HEIGHT_IN = 17.0; // [MEASURED BY TEAM]
    /**
     * The Hive tag is on the cell's 12 in deep bottom face. Its estimated height is the opening
     * midpoint minus cell depth. At 60 in from the tag and a 17 in lens height, this maps to ~27 deg.
     */
    public static final double CAMERA_AIM_TARGET_HEIGHT_IN = TARGET_HEIGHT_IN - 12.0;
    public static final double CAMERA_TILT_REFERENCE_RANGE_IN = 60.0;
    /** Standard positional-servo estimate; update if the linkage gives a different angle range. */
    public static final double CAMERA_TILT_SERVO_DEG_PER_POSITION = 180.0;
    /** Camera pitch when the servo is centered; assumes the mount is level at position 0.50. */
    public static final double CAMERA_TILT_NEUTRAL_PITCH_DEG = 0.0;
    public static final double CAMERA_TILT_HOME = 0.50
            + Math.toDegrees(Math.atan2(CAMERA_AIM_TARGET_HEIGHT_IN - CAMERA_HEIGHT_IN,
            CAMERA_TILT_REFERENCE_RANGE_IN)) / CAMERA_TILT_SERVO_DEG_PER_POSITION;
    public static final double CAMERA_TILT_KP = 0.004; // servo position change per degree
    public static final double CAMERA_TILT_SIGN = 1.0; // reverse if it moves away from target
    public static final double CAMERA_TILT_MIN = 0.30;
    public static final double CAMERA_TILT_MAX = 0.95;
    public static final double CAMERA_TILT_DEADBAND_DEG = 1.5;

    // goBILDA 2026-27 StarterBot base: 5203 19.2:1 drive motors, 96 mm wheels, 402 mm track width.
    // These are from the official example code; chain tension, wear, and wheel scrub still add error.
    public static final double DRIVE_ENCODER_TICKS_PER_WHEEL_REV = 537.7; // [VERIFY gearbox]
    public static final double DRIVE_WHEEL_DIAMETER_IN = 96.0 / 25.4; // [VERIFY wheel]
    public static final double DRIVE_TRACK_WIDTH_IN = 402.0 / 25.4;
    /** Park after shooting: clear the wall, turn toward the alliance loading zone, travel alongside it. */
    public static final double AUTO_PARK_START_SEC = 20.5;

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
    // Official goBILDA StarterBot example uses a 28-tick motor encoder and 1250 ticks/s target.
    // This is the best supported starting speed for the stock launcher; actual shot consistency is field-dependent.
    public static final double LAUNCHER_TICKS_PER_WHEEL_REV = 28.0;
    public static final int LAUNCHER_DEFAULT_VELOCITY = 1250;
    public static final int LAUNCHER_VELOCITY_STEP = 25;
    public static final double LAUNCHER_READY_MARGIN_FRACTION = 0.04;
    public static final int LAUNCHER_MIN_READY_MARGIN = 5;
    public static final int LAUNCHER_MIN_ALLOWED = 50;
    public static final int LAUNCHER_MAX_ALLOWED = 2800;   // 6000 RPM * 28 ticks / 60 sec
    public static final double READY_STABLE_SEC = 0.10;    // must hold speed this long before feeding
    public static final double LAUNCHER_P = 40, LAUNCHER_I = 0, LAUNCHER_D = 0, LAUNCHER_F = 12.5;
    public static final double INTAKE_FEED_POWER = 0.8;    // intake power while feeding the launcher

    // ==================================================================================
    //  TELEOP DRIVE FEEL   [TUNE]
    // ==================================================================================
    public static final double SLOW_MODE_SCALE = 0.4;
    public static final double STICK_LINEAR_BLEND = 0.6;   // 0.6*x + 0.4*x^3 stick curve
}
