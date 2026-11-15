package org.firstinspires.ftc.teamcode;

import android.graphics.Canvas;

import org.firstinspires.ftc.robotcore.internal.camera.calibration.CameraCalibration;
import org.firstinspires.ftc.vision.VisionProcessor;
import org.opencv.core.Core;
import org.opencv.core.Mat;

/**
 * Rotates every camera frame 180 degrees, in place. Used only to make the Driver Station preview
 * look upright when the camera is mounted upside down (BioBuzzConfig.CAMERA_UPSIDE_DOWN).
 *
 * It is added to the VisionPortal AFTER the AprilTag processor, so tag detection always runs on the raw
 * image; the aiming code compensates separately by negating the bearing (see BioBuzzVision).
 */
public class BioBuzzFlipProcessor implements VisionProcessor {

    @Override
    public void init(int width, int height, CameraCalibration calibration) {
        // nothing to set up
    }

    @Override
    public Object processFrame(Mat frame, long captureTimeNanos) {
        Core.flip(frame, frame, -1); // -1 = flip both axes = rotate 180 degrees
        return null;
    }

    @Override
    public void onDrawFrame(Canvas canvas, int onscreenWidth, int onscreenHeight,
                            float scaleBmpPxToCanvasPx, float scaleCanvasDensity, Object userContext) {
        // nothing to draw
    }
}
