
package org.firstinspires.ftc.teamcode;

import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.robotcore.external.hardware.camera.WebcamName;
import org.firstinspires.ftc.robotcore.external.hardware.camera.controls.ExposureControl;
import org.firstinspires.ftc.robotcore.external.hardware.camera.controls.GainControl;
import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;

import org.firstinspires.ftc.vision.VisionPortal;
import org.firstinspires.ftc.vision.apriltag.AprilTagDetection;
import org.firstinspires.ftc.vision.apriltag.AprilTagSingleDetection;
import org.firstinspires.ftc.vision.apriltag.AprilTagClusterDetection;
import org.firstinspires.ftc.vision.apriltag.AprilTagGameDatabase;
import org.firstinspires.ftc.vision.apriltag.AprilTagProcessor;

import java.util.List;
import java.util.Locale;
import java.util.concurrent.TimeUnit;

/**
 * Camera and AprilTag helper shared by TeleOp and Autonomous.
 *
 * FTC SDK 12.0.0 BIOBUZZ implementation.
 *
 * Uses the official BIOBUZZ AprilTag library, including
 * its four predefined AprilTag clusters.
 *
 * Call update() every loop.
 */
public class BioBuzzVision {

    private VisionPortal portal;
    private AprilTagProcessor processor;

    private final BioBuzzConfig.Alliance alliance;

    private boolean ok = false;
    private String error = "";
    private boolean exposureSet = false;

    private final ElapsedTime sinceTagSeen = new ElapsedTime();
    private final ElapsedTime sinceRangeSeen = new ElapsedTime();

    private boolean everSawTag = false;
    private boolean rangeValid = false;

    private double bearingDeg = 0;
    private double elevationDeg = 0;
    private boolean elevationValid = false;
    private double rangeIn = 0;

    private int tagsSeen = 0;

    public BioBuzzVision(
            HardwareMap hardwareMap,
            BioBuzzConfig.Alliance alliance) {

        this.alliance = alliance;

        try {

            AprilTagProcessor.Builder tagBuilder =
                    new AprilTagProcessor.Builder()
                            .setTagLibrary(
                                    AprilTagGameDatabase.getBioBuzzTagLibrary()
                            )
                            .setOutputUnits(
                                    DistanceUnit.INCH,
                                    AngleUnit.DEGREES
                            );

            if (BioBuzzConfig.CAMERA_UPSIDE_DOWN) {

                tagBuilder.setDrawTagOutline(false)
                        .setDrawAxes(false)
                        .setDrawCubeProjection(false)
                        .setDrawTagID(false);
            }

            processor = tagBuilder.build();

            processor.setDecimation(2);

            VisionPortal.Builder portalBuilder =
                    new VisionPortal.Builder()
                            .setCamera(
                                    hardwareMap.get(
                                            WebcamName.class,
                                            BioBuzzConfig.CAMERA_NAME
                                    )
                            )
                            .setCameraResolution(
                                    new android.util.Size(
                                            BioBuzzConfig.CAMERA_WIDTH,
                                            BioBuzzConfig.CAMERA_HEIGHT
                                    )
                            )
                            .addProcessor(processor);

            if (BioBuzzConfig.CAMERA_UPSIDE_DOWN) {

                portalBuilder.addProcessor(
                        new BioBuzzFlipProcessor()
                );
            }

            portal = portalBuilder.build();

            ok = true;

        } catch (Exception e) {

            ok = false;
            error = String.valueOf(e.getMessage());
        }
    }

    public boolean isOk() {
        return ok;
    }

    public String getError() {
        return error;
    }

    public BioBuzzConfig.Alliance getAlliance() {
        return alliance;
    }

    /**
     * Latest averaged bearing to our alliance's HIVE.
     * Positive = left.
     */
    public double getBearingDeg() {
        return bearingDeg;
    }

    /** Positive means the target is above the camera's current optical center. */
    public double getElevationDeg() {
        return elevationDeg;
    }

    /**
     * Filtered camera-to-HIVE distance in inches.
     */
    public double getRangeIn() {
        return rangeIn;
    }

    /** FTC range is direct 3-D camera-to-tag distance; convert the full world ray to field-horizontal range. */
    public double getHorizontalRangeIn(double cameraPitchDeg) {
        return Math.max(0.0, rangeIn * Math.cos(Math.toRadians(cameraPitchDeg + elevationDeg)));
    }

    public int getTagsSeen() {
        return tagsSeen;
    }

    /**
     * True if we saw our alliance's HIVE recently.
     */
    public boolean tagFresh() {
        return ok
                && everSawTag
                && sinceTagSeen.seconds()
                < BioBuzzConfig.TAG_FRESH_SEC;
    }

    /**
     * True if we have a recent-enough range reading.
     */
    public boolean hasRange() {
        return ok
                && rangeValid
                && sinceRangeSeen.seconds()
                < BioBuzzConfig.RANGE_MEMORY_SEC;
    }

    public boolean everHadRange() {
        return rangeValid;
    }

    /**
     * Process current camera detections.
     *
     * SDK 12 returns both single-tag and cluster detections.
     * BIOBUZZ uses clusters, so we primarily process
     * AprilTagClusterDetection objects.
     */
    public void update() {

        if (!ok) return;

        applyManualExposureOnce();

        List<AprilTagDetection> detections =
                processor.getDetections();

        double bearingSum = 0;
        double elevationSum = 0;
        double rangeSum = 0;

        int n = 0;

        String allianceName =
                alliance.name().toUpperCase(Locale.US);

        String alliancePrefix =
                allianceName.startsWith("RED")
                        ? "RED"
                        : "BLUE";

        for (AprilTagDetection detection : detections) {

            if (detection.ftcPose == null) {
                continue;
            }

            /*
             * BIOBUZZ cluster detection.
             */
            if (detection instanceof AprilTagClusterDetection) {

                AprilTagClusterDetection cluster =
                        (AprilTagClusterDetection) detection;

                if (cluster.metadata == null || cluster.metadata.name == null) continue;
                String clusterName = cluster.metadata.name.toUpperCase(Locale.US);

                // Only target our alliance's HIVE.
                if (!clusterName.startsWith(alliancePrefix)) {
                    continue;
                }

                // Cluster roll is reported in the raw camera frame. Add back the camera's 180-degree
                // physical mounting rotation before deciding whether the scored cell is upright.
                double roll = detection.ftcPose.roll
                        + (BioBuzzConfig.CAMERA_UPSIDE_DOWN ? 180.0 : 0.0);
                while (roll > 180) roll -= 360;
                while (roll < -180) roll += 360;
                if (Math.abs(roll) >= 90) {
                    continue;
                }

                bearingSum += detection.ftcPose.bearing;
                elevationSum += detection.ftcPose.elevation;
                rangeSum += detection.ftcPose.range;

                n++;
            }

            /*
             * Individual AprilTags.
             * Kept for compatibility with non-cluster tags.
             */
            else if (detection instanceof AprilTagSingleDetection) {

                AprilTagSingleDetection single =
                        (AprilTagSingleDetection) detection;

                if (alliance.ownsTag(single.id)) {

                    bearingSum += detection.ftcPose.bearing;
                    elevationSum += detection.ftcPose.elevation;
                    rangeSum += detection.ftcPose.range;

                    n++;
                }
            }
        }

        tagsSeen = n;

        if (n > 0) {

            double avgBearing = bearingSum / n;

            // Correct bearing when camera is upside down.
            bearingDeg =
                    BioBuzzConfig.CAMERA_UPSIDE_DOWN
                            ? -avgBearing
                            : avgBearing;

            double avgElevation = elevationSum / n;
            avgElevation = BioBuzzConfig.CAMERA_UPSIDE_DOWN ? -avgElevation : avgElevation;
            elevationDeg = elevationValid
                    ? elevationDeg + 0.25 * (avgElevation - elevationDeg)
                    : avgElevation;
            elevationValid = true;

            double r = rangeSum / n;

            // Smooth range measurements.
            rangeIn = rangeValid
                    ? rangeIn + BioBuzzConfig.RANGE_FILTER
                                * (r - rangeIn)
                    : r;

            rangeValid = true;
            everSawTag = true;

            sinceTagSeen.reset();
            sinceRangeSeen.reset();
        }
    }

    /**
     * Apply manual camera exposure once the camera streams.
     */
    private void applyManualExposureOnce() {

        if (exposureSet
                || !BioBuzzConfig.USE_MANUAL_EXPOSURE) {
            return;
        }

        if (portal.getCameraState()
                != VisionPortal.CameraState.STREAMING) {
            return;
        }

        exposureSet = true;

        try {

            ExposureControl exposure =
                    portal.getCameraControl(
                            ExposureControl.class
                    );

            if (exposure.getMode()
                    != ExposureControl.Mode.Manual) {

                exposure.setMode(
                        ExposureControl.Mode.Manual
                );
            }

            exposure.setExposure(
                    BioBuzzConfig.EXPOSURE_MS,
                    TimeUnit.MILLISECONDS
            );

            GainControl gain =
                    portal.getCameraControl(
                            GainControl.class
                    );

            gain.setGain(
                    BioBuzzConfig.CAMERA_GAIN
            );

        } catch (Exception ignored) {

            // Some cameras do not support manual exposure.
            // Automatic exposure will remain enabled.
        }
    }

    /**
     * Shut down the camera.
     */
    public void close() {

        if (portal != null) {
            portal.close();
        }
    }
}
