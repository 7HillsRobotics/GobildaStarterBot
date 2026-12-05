package org.firstinspires.ftc.teamcode;

import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.util.Range;

/** Keeps the Hive in the camera's vertical view using tag feedback and encoder odometry. */
public final class BioBuzzCameraTilt {
    private final BioBuzzVision vision;
    private final BioBuzzOdometry odometry;
    private final Servo servo;

    private double position = BioBuzzConfig.CAMERA_TILT_HOME;
    private double targetXIn;
    private double targetYIn;
    private boolean hasTargetPosition;

    public BioBuzzCameraTilt(HardwareMap hardwareMap, BioBuzzVision vision, BioBuzzOdometry odometry) {
        this.vision = vision;
        this.odometry = odometry;
        Servo found = null;
        try {
            found = hardwareMap.get(Servo.class, BioBuzzConfig.CAMERA_TILT_SERVO_NAME);
            found.setPosition(position);
        } catch (Exception ignored) {
            // Keep robot operation available if the optional servo name is not yet configured.
        }
        servo = found;
    }

    public void update() {
        if (servo == null) return;

        if (vision.tagFresh() && vision.getHorizontalRangeIn(getPitchDegrees()) > 0) {
            // Odometry uses the alliance auto plan's field coordinate frame.
            double absoluteBearing = Math.toRadians(odometry.getHeadingDeg() + vision.getBearingDeg());
            double distance = vision.getHorizontalRangeIn(getPitchDegrees());
            targetXIn = odometry.getXIn() + distance * Math.cos(absoluteBearing);
            targetYIn = odometry.getYIn() + distance * Math.sin(absoluteBearing);
            hasTargetPosition = true;

            // Closed-loop visual trim cancels servo-linkage and camera-mount angle errors.
            double elevationError = vision.getElevationDeg();
            if (Math.abs(elevationError) > BioBuzzConfig.CAMERA_TILT_DEADBAND_DEG) {
                position += BioBuzzConfig.CAMERA_TILT_SIGN
                        * BioBuzzConfig.CAMERA_TILT_KP * elevationError;
            }
        } else if (hasTargetPosition) {
            // Predict vertical angle from the Hive's last observed field position as the robot moves.
            double distance = Math.max(1.0, odometry.distanceToIn(targetXIn, targetYIn));
            double targetRise = BioBuzzConfig.CAMERA_AIM_TARGET_HEIGHT_IN - BioBuzzConfig.CAMERA_HEIGHT_IN;
            double desiredPitch = Math.toDegrees(Math.atan2(targetRise, distance));
            double referencePitch = Math.toDegrees(Math.atan2(targetRise,
                    BioBuzzConfig.CAMERA_TILT_REFERENCE_RANGE_IN));
            position = BioBuzzConfig.CAMERA_TILT_HOME
                    + BioBuzzConfig.CAMERA_TILT_SIGN
                    * (desiredPitch - referencePitch) / BioBuzzConfig.CAMERA_TILT_SERVO_DEG_PER_POSITION;
        }

        position = Range.clip(position, BioBuzzConfig.CAMERA_TILT_MIN, BioBuzzConfig.CAMERA_TILT_MAX);
        servo.setPosition(position);
    }

    public boolean isAvailable() { return servo != null; }
    public boolean hasTargetPosition() { return hasTargetPosition; }
    public double getPosition() { return position; }
    public double getPitchDegrees() {
        return BioBuzzConfig.CAMERA_TILT_NEUTRAL_PITCH_DEG
                + BioBuzzConfig.CAMERA_TILT_SIGN * (position - 0.50)
                * BioBuzzConfig.CAMERA_TILT_SERVO_DEG_PER_POSITION;
    }
}
