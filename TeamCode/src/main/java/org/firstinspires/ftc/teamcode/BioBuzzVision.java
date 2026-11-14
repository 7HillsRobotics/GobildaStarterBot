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
import org.firstinspires.ftc.vision.apriltag.AprilTagLibrary;
import org.firstinspires.ftc.vision.apriltag.AprilTagProcessor;

import java.util.List;
import java.util.concurrent.TimeUnit;

/**
 * Camera + AprilTag helper shared by teleop and autonomous.
 *
 * Call update() every loop. It averages every tag that belongs to our alliance's HIVE
 * (both cells, up to 8 tags) into one bearing/range, which is steadier than picking one tag.
 * We build the tag library ourselves (30-45, 3.25 in) so pose estimation works even if the SDK's
 * built-in game library does not include this season's tags.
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
    private double rangeIn = 0;      // filtered
    private int tagsSeen = 0;

    public BioBuzzVision(HardwareMap hardwareMap, BioBuzzConfig.Alliance alliance) {
        this.alliance = alliance;
        try {
            AprilTagLibrary.Builder lib = new AprilTagLibrary.Builder();
            for (int id = 30; id <= 45; id++) {
                lib.addTag(id, "HIVE_" + id, BioBuzzConfig.TAG_SIZE_IN, DistanceUnit.INCH);
            }

            processor = new AprilTagProcessor.Builder()
                    .setTagLibrary(lib.build())
                    .setOutputUnits(DistanceUnit.INCH, AngleUnit.DEGREES)
                    .build();
            processor.setDecimation(2); // faster; still fine at field distances with 640x480

            portal = new VisionPortal.Builder()
                    .setCamera(hardwareMap.get(WebcamName.class, BioBuzzConfig.CAMERA_NAME))
                    .setCameraResolution(new android.util.Size(BioBuzzConfig.CAMERA_WIDTH, BioBuzzConfig.CAMERA_HEIGHT))
                    .addProcessor(processor)
                    .build();
            ok = true;
        } catch (Exception e) {
            ok = false;
            error = String.valueOf(e.getMessage());
        }
    }

    public boolean isOk() { return ok; }
    public String getError() { return error; }
    public BioBuzzConfig.Alliance getAlliance() { return alliance; }

    /** Latest averaged bearing to our hive tags (degrees, positive = to the left). */
    public double getBearingDeg() { return bearingDeg; }

    /** Filtered camera-to-tag distance (inches). Only meaningful if hasRange(). */
    public double getRangeIn() { return rangeIn; }

    public int getTagsSeen() { return tagsSeen; }

    /** True if we saw our hive tags within the last TAG_FRESH_SEC. Use this to decide whether to aim. */
    public boolean tagFresh() {
        return ok && everSawTag && sinceTagSeen.seconds() < BioBuzzConfig.TAG_FRESH_SEC;
    }

    /** True if we have a recent-enough distance reading (kept for a while after losing the tags). */
    public boolean hasRange() {
        return ok && rangeValid && sinceRangeSeen.seconds() < BioBuzzConfig.RANGE_MEMORY_SEC;
    }

    /** True if we have EVER measured a distance (even a stale one). */
    public boolean everHadRange() { return rangeValid; }

    public void update() {
        if (!ok) return;

        applyManualExposureOnce();

        List<AprilTagDetection> detections = processor.getDetections();
        double bearingSum = 0, rangeSum = 0;
        int n = 0;
        for (AprilTagDetection d : detections) {
            if (alliance.ownsTag(d.id) && d.ftcPose != null) {
                bearingSum += d.ftcPose.bearing;
                rangeSum += d.ftcPose.range;
                n++;
            }
        }
        tagsSeen = n;
        if (n > 0) {
            bearingDeg = bearingSum / n;
            double r = rangeSum / n;
            rangeIn = rangeValid ? (rangeIn + BioBuzzConfig.RANGE_FILTER * (r - rangeIn)) : r;
            rangeValid = true;
            everSawTag = true;
            sinceTagSeen.reset();
            sinceRangeSeen.reset();
        }
    }

    /** Short exposure = less motion blur. Applied once, as soon as the camera is streaming. */
    private void applyManualExposureOnce() {
        if (exposureSet || !BioBuzzConfig.USE_MANUAL_EXPOSURE) return;
        if (portal.getCameraState() != VisionPortal.CameraState.STREAMING) return;
        exposureSet = true; // only try once
        try {
            ExposureControl exposure = portal.getCameraControl(ExposureControl.class);
            if (exposure.getMode() != ExposureControl.Mode.Manual) {
                exposure.setMode(ExposureControl.Mode.Manual);
            }
            exposure.setExposure(BioBuzzConfig.EXPOSURE_MS, TimeUnit.MILLISECONDS);
            GainControl gain = portal.getCameraControl(GainControl.class);
            gain.setGain(BioBuzzConfig.CAMERA_GAIN);
        } catch (Exception ignored) {
            // Some cameras don't support manual exposure; auto exposure still works.
        }
    }

    public void close() {
        if (portal != null) portal.close();
    }
}
