package org.firstinspires.ftc.teamcode;//package org.firstinspires.ftc.teamcode;
//
//import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
//import com.qualcomm.robotcore.eventloop.opmode.OpMode;
//import org.firstinspires.ftc.robotcore.external.hardware.camera.WebcamName;
//import org.firstinspires.ftc.vision.VisionPortal;
//
//@TeleOp(name = "DetectColor", group = "Camera")
//public class DetectColor extends OpMode {
//
//    private VisionPortal portal;
//
//    @Override
//    public void init() {
//        WebcamName webcam = hardwareMap.get(WebcamName.class, "Webcam 1");
//
//        portal = new VisionPortal.Builder()
//                .setCamera(webcam)
//                .enableLiveView(true)
//                .build();
//
//        telemetry.addLine("Camera initialized.");
//    }
//
//    @Override
//    public void loop() {
//        telemetry.addLine("Image streaming...");
//    }
//}
//
/*
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import org.firstinspires.ftc.robotcore.external.hardware.camera.WebcamName;
import org.opencv.core.Core;
import org.opencv.core.Mat;
import org.opencv.core.Point;
import org.opencv.core.Rect;
import org.opencv.core.Scalar;
import org.opencv.imgproc.Imgproc;
import org.openftc.easyopencv.OpenCvCamera;
import org.openftc.easyopencv.OpenCvCameraFactory;
import org.openftc.easyopencv.OpenCvCameraRotation;
import org.openftc.easyopencv.OpenCvPipeline;

@TeleOp(name = "Color Detector - C270")
public class DetectColor extends LinearOpMode {

    OpenCvCamera webcam;
    ColorDetectionPipeline pipeline;

    @Override
    public void runOpMode() {
        // Initialize webcam
        int cameraMonitorViewId = hardwareMap.appContext.getResources()
                .getIdentifier("cameraMonitorViewId", "id",
                        hardwareMap.appContext.getPackageName());

        webcam = OpenCvCameraFactory.getInstance().createWebcam(
                hardwareMap.get(WebcamName.class, "Webcam 1"),
                cameraMonitorViewId);

        // Set up pipeline
        pipeline = new ColorDetectionPipeline();
        webcam.setPipeline(pipeline);

        // Open camera async
        webcam.openCameraDeviceAsync(new OpenCvCamera.AsyncCameraOpenListener() {
            @Override
            public void onOpened() {
                webcam.startStreaming(640, 480, OpenCvCameraRotation.UPRIGHT);
            }

            @Override
            public void onError(int errorCode) {
                telemetry.addData("Error", "Camera failed to open: " + errorCode);
                telemetry.update();
            }
        });

        telemetry.addLine("Waiting for start");
        telemetry.update();

        waitForStart();

        while (opModeIsActive()) {
            // Display detection results
            telemetry.addData("Color Detected", pipeline.getDetectedColor());
            telemetry.addData("Percentage", "%.2f%%", pipeline.getColorPercentage());
            telemetry.addData("Position", pipeline.getColorPosition());
            telemetry.update();

            sleep(50);
        }

        webcam.stopStreaming();
    }

    class ColorDetectionPipeline extends OpenCvPipeline {

        // HSV color ranges for detection (adjust these for your needs)
        // Green color range
        private Scalar lowerGreen = new Scalar(40, 50, 50);
        private Scalar upperGreen = new Scalar(80, 255, 255);

        // Purple color range (split into two ranges like red)
        private Scalar lowerPurple1 = new Scalar(125, 50, 50);
        private Scalar upperPurple1 = new Scalar(150, 255, 255);
        private Scalar lowerPurple2 = new Scalar(140, 50, 50);
        private Scalar upperPurple2 = new Scalar(160, 255, 255);

        private Mat hsvMat = new Mat();
        private Mat maskGreen = new Mat();
        private Mat maskPurple1 = new Mat();
        private Mat maskPurple2 = new Mat();
        private Mat maskPurple = new Mat();

        private String detectedColor = "None";
        private double colorPercentage = 0.0;
        private String position = "None";

        // Region of interest
        private Rect roi = new Rect(new Point(200, 150), new Point(440, 330));

        @Override
        public Mat processFrame(Mat input) {
            // Convert to HSV
            Imgproc.cvtColor(input, hsvMat, Imgproc.COLOR_RGB2HSV);

            // Extract ROI
            Mat roiMat = hsvMat.submat(roi);

            // Create masks for each color
            Core.inRange(roiMat, lowerGreen, upperGreen, maskGreen);

            Core.inRange(roiMat, lowerPurple1, upperPurple1, maskPurple1);
            Core.inRange(roiMat, lowerPurple2, upperPurple2, maskPurple2);
            Core.addWeighted(maskPurple1, 1.0, maskPurple2, 1.0, 0.0, maskPurple);

            // Count non-zero pixels
            double greenPixels = Core.countNonZero(maskGreen);
            double purplePixels = Core.countNonZero(maskPurple);

            double totalPixels = roi.area();

            // Determine dominant color
            double maxPixels = Math.max(greenPixels, purplePixels);

            if (maxPixels > totalPixels * 0.05) { // 5% threshold
                if (maxPixels == greenPixels) {
                    detectedColor = "Green";
                    colorPercentage = (greenPixels / totalPixels) * 100;
                } else {
                    detectedColor = "Purple";
                    colorPercentage = (purplePixels / totalPixels) * 100;
                }

                // Determine position (left, center, right)
                int centerX = roi.x + roi.width / 2;
                if (centerX < input.width() / 3) {
                    position = "Left";
                } else if (centerX < 2 * input.width() / 3) {
                    position = "Center";
                } else {
                    position = "Right";
                }
            } else {
                detectedColor = "None";
                colorPercentage = 0.0;
                position = "None";
            }

            // Draw ROI rectangle on output
            Imgproc.rectangle(input, roi, new Scalar(0, 255, 0), 2);

            // Draw detected color text
            Imgproc.putText(input, detectedColor + " " +
                            String.format("%.1f%%", colorPercentage),
                    new Point(10, 30),
                    Imgproc.FONT_HERSHEY_SIMPLEX,
                    1.0,
                    new Scalar(0, 255, 0),
                    2);

            return input;
        }

        public String getDetectedColor() {
            return detectedColor;
        }

        public double getColorPercentage() {
            return colorPercentage;
        }

        public String getColorPosition() {
            return position;
        }
    }
}*/
//
//import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
//import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
//
//import org.firstinspires.ftc.robotcore.external.hardware.camera.WebcamName;
//import org.opencv.core.Core;
//import org.opencv.core.Mat;
//import org.opencv.core.Point;
//import org.opencv.core.Scalar;
//import org.opencv.imgproc.Imgproc;
//import org.opencv.imgproc.Moments;
//import org.openftc.easyopencv.OpenCvCamera;
//import org.openftc.easyopencv.OpenCvCameraFactory;
//import org.openftc.easyopencv.OpenCvCameraRotation;
//import org.openftc.easyopencv.OpenCvPipeline;
//
//import java.util.ArrayList;
//import java.util.List;
//
//@TeleOp(name = "Color Detector - C270")
//public class DetectColor extends LinearOpMode {
//
//    OpenCvCamera webcam;
//    ColorDetectionPipeline pipeline;
//
//    @Override
//    public void runOpMode() {
//        // Initialize webcam
//        int cameraMonitorViewId = hardwareMap.appContext.getResources()
//                .getIdentifier("cameraMonitorViewId", "id",
//                        hardwareMap.appContext.getPackageName());
//
//        webcam = OpenCvCameraFactory.getInstance().createWebcam(
//                hardwareMap.get(WebcamName.class, "Webcam 1"),
//                cameraMonitorViewId);
//
//        // Set up pipeline
//        pipeline = new ColorDetectionPipeline();
//        webcam.setPipeline(pipeline);
//
//        // Open camera async
//        webcam.openCameraDeviceAsync(new OpenCvCamera.AsyncCameraOpenListener() {
//            @Override
//            public void onOpened() {
//                webcam.startStreaming(640, 480, OpenCvCameraRotation.UPRIGHT);
//            }
//
//            @Override
//            public void onError(int errorCode) {
//                telemetry.addData("Error", "Camera failed to open: " + errorCode);
//                telemetry.update();
//            }
//        });
//
//        telemetry.addLine("Waiting for start");
//        telemetry.update();
//
//        waitForStart();
//
//        while (opModeIsActive()) {
//            // Display detection results
//            telemetry.addData("Color Detected", pipeline.getDetectedColor());
//            telemetry.addData("Percentage", "%.2f%%", pipeline.getColorPercentage());
//            telemetry.addData("Position", pipeline.getColorPosition());
//            telemetry.addData("X Position", pipeline.getCenterX());
//            telemetry.update();
//
//            sleep(50);
//        }
//
//        webcam.stopStreaming();
//    }
//
//    class ColorDetectionPipeline extends OpenCvPipeline {
//
//        // HSV color ranges for detection (adjust these for your needs)
//        // Green color range
//        private Scalar lowerGreen = new Scalar(40, 50, 50);
//        private Scalar upperGreen = new Scalar(80, 255, 255);
//
//        // Purple color range (split into two ranges like red)
//        private Scalar lowerPurple1 = new Scalar(125, 50, 50);
//        private Scalar upperPurple1 = new Scalar(150, 255, 255);
//        private Scalar lowerPurple2 = new Scalar(140, 50, 50);
//        private Scalar upperPurple2 = new Scalar(160, 255, 255);
//
//        private Mat hsvMat = new Mat();
//        private Mat maskGreen = new Mat();
//        private Mat maskPurple1 = new Mat();
//        private Mat maskPurple2 = new Mat();
//        private Mat maskPurple = new Mat();
//        private Mat hierarchy = new Mat();
//
//        private String detectedColor = "None";
//        private double colorPercentage = 0.0;
//        private String position = "None";
//        private int centerX = 0;
//
//        @Override
//        public Mat processFrame(Mat input) {
//            // Convert to HSV
//            Imgproc.cvtColor(input, hsvMat, Imgproc.COLOR_RGB2HSV);
//
//            // Create masks for each color
//            Core.inRange(hsvMat, lowerGreen, upperGreen, maskGreen);
//
//            Core.inRange(hsvMat, lowerPurple1, upperPurple1, maskPurple1);
//            Core.inRange(hsvMat, lowerPurple2, upperPurple2, maskPurple2);
//            Core.addWeighted(maskPurple1, 1.0, maskPurple2, 1.0, 0.0, maskPurple);
//
//            // Count non-zero pixels
//            double greenPixels = Core.countNonZero(maskGreen);
//            double purplePixels = Core.countNonZero(maskPurple);
//
//            double totalPixels = input.rows() * input.cols();
//
//            // Determine dominant color
//            double maxPixels = Math.max(greenPixels, purplePixels);
//
//            if (maxPixels > totalPixels * 0.01) { // 1% threshold
//                Mat dominantMask;
//
//                if (maxPixels == greenPixels) {
//                    detectedColor = "Green";
//                    colorPercentage = (greenPixels / totalPixels) * 100;
//                    dominantMask = maskGreen;
//                } else {
//                    detectedColor = "Purple";
//                    colorPercentage = (purplePixels / totalPixels) * 100;
//                    dominantMask = maskPurple;
//                }
//
//                // Find contours to get the center of the detected color
//                List<org.opencv.core.MatOfPoint> contours = new ArrayList<>();
//                Imgproc.findContours(dominantMask, contours, hierarchy,
//                        Imgproc.RETR_EXTERNAL, Imgproc.CHAIN_APPROX_SIMPLE);
//
//                if (!contours.isEmpty()) {
//                    // Find the largest contour
//                    double maxArea = 0;
//                    int maxIndex = 0;
//                    for (int i = 0; i < contours.size(); i++) {
//                        double area = Imgproc.contourArea(contours.get(i));
//                        if (area > maxArea) {
//                            maxArea = area;
//                            maxIndex = i;
//                        }
//                    }
//
//                    // Calculate the center of the largest contour
//                    Moments moments = Imgproc.moments(contours.get(maxIndex));
//                    if (moments.m00 != 0) {
//                        centerX = (int) (moments.m10 / moments.m00);
//                        int centerY = (int) (moments.m01 / moments.m00);
//
//                        // Determine position (left, center, right)
//                        if (centerX < input.width() / 3) {
//                            position = "Left";
//                        } else if (centerX < 2 * input.width() / 3) {
//                            position = "Center";
//                        } else {
//                            position = "Right";
//                        }
//
//                        // Draw a circle at the center of detected color
//                        Imgproc.circle(input, new Point(centerX, centerY), 10,
//                                new Scalar(255, 0, 0), -1);
//
//                        // Draw the largest contour
//                        Imgproc.drawContours(input, contours, maxIndex,
//                                new Scalar(0, 255, 0), 2);
//                    }
//                }
//            } else {
//                detectedColor = "None";
//                colorPercentage = 0.0;
//                position = "None";
//                centerX = 0;
//            }
//
//            // Draw position zones on the screen
//            Imgproc.line(input, new Point(input.width() / 3, 0),
//                    new Point(input.width() / 3, input.height()),
//                    new Scalar(255, 255, 0), 2);
//            Imgproc.line(input, new Point(2 * input.width() / 3, 0),
//                    new Point(2 * input.width() / 3, input.height()),
//                    new Scalar(255, 255, 0), 2);
//
//            // Draw detected color text
//            Imgproc.putText(input, detectedColor + " " +
//                            String.format("%.1f%%", colorPercentage) + " - " + position,
//                    new Point(10, 30),
//                    Imgproc.FONT_HERSHEY_SIMPLEX,
//                    0.8,
//                    new Scalar(0, 255, 0),
//                    2);
//
//            return input;
//        }
//
//        public String getDetectedColor() {
//            return detectedColor;
//        }
//
//        public double getColorPercentage() {
//            return colorPercentage;
//        }
//
//        public String getColorPosition() {
//            return position;
//        }
//
//        public int getCenterX() {
//            return centerX;
//        }
//    }
//}
