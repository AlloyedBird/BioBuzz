package org.firstinspires.ftc.teamcode.V1.Robot;

import android.graphics.Color;
import android.graphics.Point;
import android.util.Size;

import com.qualcomm.robotcore.hardware.HardwareMap;

import org.firstinspires.ftc.robotcore.external.hardware.camera.WebcamName;
import org.firstinspires.ftc.vision.VisionPortal;
import org.firstinspires.ftc.vision.apriltag.AprilTagDetection;
import org.firstinspires.ftc.vision.apriltag.AprilTagGameDatabase;
import org.firstinspires.ftc.vision.apriltag.AprilTagProcessor;
import org.firstinspires.ftc.vision.opencv.ColorBlobLocatorProcessor;
import org.firstinspires.ftc.vision.opencv.ColorRange;
import org.firstinspires.ftc.vision.opencv.ImageRegion;

import java.util.List;
import java.util.concurrent.ArrayBlockingQueue;
import java.util.concurrent.BlockingQueue;

public class Vision {
    public static final int POLLEN_WIDTH = 640;

    public final BlockingQueue<List<ColorBlobLocatorProcessor.Blob>> pollenQueue = new ArrayBlockingQueue<>(1);
    public final BlockingQueue<List<ColorBlobLocatorProcessor.Blob>> redNectarQueue = new ArrayBlockingQueue<>(1);
    public final BlockingQueue<List<ColorBlobLocatorProcessor.Blob>> blueNectarQueue = new ArrayBlockingQueue<>(1);
    public final BlockingQueue<List<AprilTagDetection>> tagQueue = new ArrayBlockingQueue<>(1);

    private final WebcamName webcam;
    private VisionPortal portal;
    private ColorBlobLocatorProcessor pollenDetector;
    private ColorBlobLocatorProcessor redNectarDetector;
    private ColorBlobLocatorProcessor blueNectarDetector;
    private AprilTagProcessor tagProcessor;
    private Thread publisher;

    public Vision(HardwareMap hardwareMap) {
        webcam = hardwareMap.get(WebcamName.class, "Webcam 1");
    }

    private ColorBlobLocatorProcessor colorDetector(ColorRange color) {
        return new ColorBlobLocatorProcessor.Builder()
                .setTargetColorRange(color)
                .setContourMode(ColorBlobLocatorProcessor.ContourMode.EXTERNAL_ONLY)
                .setRoi(ImageRegion.asUnityCenterCoordinates(-0.75, 0.75, 0.75, -0.75))
                .setDrawContours(true)
                .setBoxFitColor(0)
                .setCircleFitColor(Color.YELLOW)
                .setBlurSize(5)
                .setDilateSize(15)
                .setErodeSize(15)
                .setMorphOperationType(ColorBlobLocatorProcessor.MorphOperationType.CLOSING)
                .build();
    }

    private VisionPortal.Builder pollenPortalBuilder() {
        pollenDetector = colorDetector(ColorRange.YELLOW);
        return new VisionPortal.Builder()
                .setCamera(webcam)
                .setCameraResolution(new Size(POLLEN_WIDTH, 480))
                .enableLiveView(true)
                .addProcessor(pollenDetector);

    }

    public synchronized void startPollenOnly() {
        stopDetectors();
        portal = pollenPortalBuilder().build();
    }

    public synchronized void startDetectors() {
        stopDetectors();
        redNectarDetector = colorDetector(ColorRange.RED);
        blueNectarDetector = colorDetector(ColorRange.BLUE);
        tagProcessor = new AprilTagProcessor.Builder()
                .setDrawCubeProjection(true)
                .setDrawTagID(true)
                .setDrawAxes(true)
                .setDrawTagOutline(true)
                .setTagFamily(AprilTagProcessor.TagFamily.TAG_36h11)
                .setTagLibrary(AprilTagGameDatabase.getBioBuzzTagLibrary())
                .build();
        portal = pollenPortalBuilder()
                .addProcessors(redNectarDetector, blueNectarDetector, tagProcessor)
                .build();
        publisher = new Thread(this::publishDetections, "Vision detections");
        publisher.start();
    }

    private boolean streaming() {
        return portal != null && portal.getCameraState() == VisionPortal.CameraState.STREAMING;
    }

    public synchronized ColorBlobLocatorProcessor.Blob getLatestPollen() {
        return streaming() ? largestBlob(pollenDetector.getBlobs()) : null;
    }

    private ColorBlobLocatorProcessor.Blob largestBlob(List<ColorBlobLocatorProcessor.Blob> blobs) {
        ColorBlobLocatorProcessor.Blob largest = null;
        int largestArea = 0;
        for (ColorBlobLocatorProcessor.Blob blob : blobs) {
            int area = blob.getContourArea();
            if (area > largestArea) {
                largest = blob;
                largestArea = area;
            }
        }
        return largest;
    }

    public ColorBlobLocatorProcessor.Blob getLargestBlob(
            BlockingQueue<List<ColorBlobLocatorProcessor.Blob>> queue) throws InterruptedException {
        return largestBlob(queue.take());
    }

    public Point getBlobCenter(ColorBlobLocatorProcessor.Blob blob) {
        org.opencv.core.Point center = blob.getBoxFit().center;
        return new Point((int) center.x, (int) center.y);
    }

    public double getBlobSize(ColorBlobLocatorProcessor.Blob blob) {
        return blob.getBoxFit().size.area();
    }

    public synchronized boolean isScorableCell() {
        return tagProcessor != null && streaming() && !tagProcessor.getDetections().isEmpty();
    }

    private static <T> void publishLatest(BlockingQueue<T> queue, T value) {
        queue.poll();
        queue.offer(value);
    }

    private void publishDetections() {
        try {
            while (!Thread.currentThread().isInterrupted()) {
                synchronized (this) {
                    if (Thread.currentThread() != publisher) return;
                    if (streaming()) {
                        publishLatest(pollenQueue, pollenDetector.getBlobs());
                        publishLatest(redNectarQueue, redNectarDetector.getBlobs());
                        publishLatest(blueNectarQueue, blueNectarDetector.getBlobs());
                        publishLatest(tagQueue, tagProcessor.getDetections());
                    }
                }
                Thread.sleep(20);
            }
        } catch (InterruptedException stopped) {
            Thread.currentThread().interrupt();
        }
    }

    public synchronized void stopDetectors() {
        if (publisher != null) {
            publisher.interrupt();
            publisher = null;
        }
        if (portal != null) {
            portal.close();
            portal = null;
        }
        tagProcessor = null;
        pollenQueue.clear();
        redNectarQueue.clear();
        blueNectarQueue.clear();
        tagQueue.clear();
    }
}
