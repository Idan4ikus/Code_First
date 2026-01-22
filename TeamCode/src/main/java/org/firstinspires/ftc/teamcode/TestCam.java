package org.firstinspires.ftc.teamcode;

import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.CRServo;

import org.firstinspires.ftc.robotcore.external.hardware.camera.WebcamName;
import org.opencv.core.Core;
import org.opencv.core.Mat;
import org.opencv.core.Point;
import org.opencv.core.Scalar;
import org.opencv.imgproc.Imgproc;
import org.opencv.imgproc.Moments;
import org.openftc.easyopencv.OpenCvCamera;
import org.openftc.easyopencv.OpenCvCameraFactory;
import org.openftc.easyopencv.OpenCvCameraRotation;
import org.openftc.easyopencv.OpenCvPipeline;

import java.util.ArrayList;
import java.util.List;

@TeleOp(name = "TetsCam", group = "Testing")
public class TestCam extends OpMode {

    private DcMotorEx fl, fr, bl, br;
    private CRServo intake;

    // --- Camera / Vision ---
    private OpenCvCamera webcam;
    private ColorDetectionPipeline pipeline;

    // --- Color search state ---
    private boolean bPressed = false;
    private boolean xPressed = false;

    private boolean searchingForCenterGreen = false;
    private boolean searchingForCenterPurple = false;

    private boolean approachingGreen = false;
    private boolean approachingPurple = false;

    private boolean searchingForColor = false;
    private String targetColor = "None";

    // *** NEW: search config ***
    private static final double SEARCH_TURN_POWER = 0.2;   // כמה מהר לסובב
    private static final double CENTER_TOLERANCE_PIXELS = 40.0; // טולרנס סביב האמצע

    @Override
    public void init() {
        // --- Hardware map ---
        intake = hardwareMap.get(CRServo.class, "intake");

        fl = hardwareMap.get(DcMotorEx.class, "motor");    // FRONT LEFT
        fr = hardwareMap.get(DcMotorEx.class, "motor2");   // FRONT RIGHT
        bl = hardwareMap.get(DcMotorEx.class, "motor3");   // BACK LEFT
        br = hardwareMap.get(DcMotorEx.class, "motor4");   // BACK RIGHT

        // Encoders for smooth power control
        fl.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        fr.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        bl.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        br.setMode(DcMotor.RunMode.RUN_USING_ENCODER);

        // Typical mecanum: left side reversed, right side forward
        fl.setDirection(DcMotorSimple.Direction.REVERSE);
        bl.setDirection(DcMotorSimple.Direction.REVERSE);
        fr.setDirection(DcMotorSimple.Direction.FORWARD);
        br.setDirection(DcMotorSimple.Direction.FORWARD);

        // --- Camera init with OpenCV ---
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

        telemetry.addLine("Initialized — press START");
        telemetry.addLine("Press B to turn right and center on GREEN ball");
        telemetry.addLine("Press X to turn right and center on PURPLE ball");
        telemetry.update();
    }

    @Override
    public void start() {
        intake.setPower(0.0);
    }

    @Override
    public void loop() {
        // --- Button detection with toggle ---
        if (gamepad1.b && !bPressed) {
            bPressed = true;

            searchingForCenterGreen = true;
            searchingForCenterPurple = false;
            approachingGreen = false;
            approachingPurple = false;

            telemetry.addLine("Turning right to find CENTERED GREEN...");
        } else if (!gamepad1.b) {
            bPressed = false;
        }

        if (gamepad1.x && !xPressed) {
            xPressed = true;

            searchingForCenterPurple = true;
            searchingForCenterGreen = false;
            approachingGreen = false;
            approachingPurple = false;

            telemetry.addLine("Turning right to find CENTERED PURPLE...");
        } else if (!gamepad1.x) {
            xPressed = false;
        }

        // --- Color-based auto-spin logic (NEW) ---
        boolean inCenterSearch = searchingForCenterGreen || searchingForCenterPurple;

        if (inCenterSearch) {
            String detectedColor = pipeline.getDetectedColor();
            int centerX = pipeline.getCenterX();

            // המצלמה שלך סטרימינג ב-640x480, אז מרכז ה-X הוא ~320
            int imageCenterX = 640 / 2;

            String wantedColor;
            if (searchingForCenterGreen) {
                wantedColor = "Green";
            } else {
                wantedColor = "Purple";
            }

            boolean correctColor = detectedColor.equals(wantedColor);
            boolean centered = Math.abs(centerX - imageCenterX) <= CENTER_TOLERANCE_PIXELS && centerX != 0;

            if (correctColor && centered) {
                // מצאנו את הצבע והוא במרכז → לעצור
                setDrivePower(0.0, 0.0, 0.0);

                searchingForCenterGreen = false;
                searchingForCenterPurple = false;

                telemetry.addData("Auto-align", "FOUND %s in center, stopping", wantedColor);
            } else {
                // עדיין לא במרכז / לא הצבע הנכון → סיבוב ימינה
                // turn חיובי מסובב ימינה (CW) לפי ההגדרות שלך
                setDrivePower(0.0, 0.0, SEARCH_TURN_POWER);
                telemetry.addData("Auto-align", "Searching for centered %s...", wantedColor);
            }
        } else {
            // --- Normal CRServo control (triggers) ---
            if (searchingForColor) {
                String detectedColor = pipeline.getDetectedColor();

                if (detectedColor.equals(targetColor)) {
                    intake.setPower(0.0);
                    searchingForColor = false;
                    telemetry.addLine("FOUND " + targetColor + "! Stopping intake.");
                } else {
                    intake.setPower(1.0);
                }
            } else {
                if (gamepad1.right_trigger > 0.1) {
                    intake.setPower(1.0);    // forward
                } else if (gamepad1.left_trigger > 0.1) {
                    intake.setPower(-1.0);   // reverse
                } else {
                    intake.setPower(0.0);    // stop
                }
            }

            // --- Manual mecanum drive (only when לא בסריקה) ---
            double fwd    = gamepad1.left_stick_x;
            double strafe = -gamepad1.left_stick_y;
            double turn   = gamepad1.right_stick_x;

            setDrivePower(fwd, strafe, turn);

            telemetry.addData("fwd/strafe/turn", "%.2f / %.2f / %.2f", fwd, strafe, turn);
        }

        // --- Telemetry ---
        telemetry.addData("Searching Green (center)", searchingForCenterGreen ? "YES" : "NO");
        telemetry.addData("Searching Purple (center)", searchingForCenterPurple ? "YES" : "NO");
        telemetry.addData("Color Detected", pipeline.getDetectedColor());
        telemetry.addData("Percentage", "%.2f%%", pipeline.getColorPercentage());
        telemetry.addData("Position", pipeline.getColorPosition());
        telemetry.addData("CenterX", pipeline.getCenterX());
        telemetry.addData("Intake",
                gamepad1.right_trigger > 0.1 ? "FORWARD" :
                        gamepad1.left_trigger > 0.1 ? "REVERSE" : "STOPPED");
        telemetry.update();
    }

    // *** NEW: helper לפאוור של המקנום ***
    private void setDrivePower(double fwd, double strafe, double turn) {
        double pFL = fwd + strafe + turn;
        double pFR = fwd - strafe - turn;
        double pBL = fwd - strafe + turn;
        double pBR = fwd + strafe - turn;

        double max = Math.max(1.0, Math.max(Math.abs(pFL),
                Math.max(Math.abs(pFR), Math.max(Math.abs(pBL), Math.abs(pBR)))));

        pFL = pFL / max;
        pFR = pFR / max;
        pBL = pBL / max;
        pBR = pBR / max;

        fl.setPower(pFL);
        fr.setPower(pFR);
        bl.setPower(pBL);
        br.setPower(pBR);
    }

    @Override
    public void stop() {
        fl.setPower(0);
        fr.setPower(0);
        bl.setPower(0);
        br.setPower(0);
        intake.setPower(0);

        if (webcam != null) {
            webcam.stopStreaming();
        }
    }

    // --- Color Detection Pipeline ---
    class ColorDetectionPipeline extends OpenCvPipeline {

        // HSV color ranges for detection
        private Scalar lowerGreen = new Scalar(40, 50, 50);
        private Scalar upperGreen = new Scalar(80, 255, 255);

        private Scalar lowerPurple1 = new Scalar(125, 50, 50);
        private Scalar upperPurple1 = new Scalar(150, 255, 255);
        private Scalar lowerPurple2 = new Scalar(140, 50, 50);
        private Scalar upperPurple2 = new Scalar(160, 255, 255);

        private Mat hsvMat = new Mat();
        private Mat maskGreen = new Mat();
        private Mat maskPurple1 = new Mat();
        private Mat maskPurple2 = new Mat();
        private Mat maskPurple = new Mat();
        private Mat hierarchy = new Mat();

        private String detectedColor = "None";
        private double colorPercentage = 0.0;
        private String position = "None";
        private int centerX = 0;

        @Override
        public Mat processFrame(Mat input) {
            // Convert to HSV
            Imgproc.cvtColor(input, hsvMat, Imgproc.COLOR_RGB2HSV);

            // Create masks for each color
            Core.inRange(hsvMat, lowerGreen, upperGreen, maskGreen);

            Core.inRange(hsvMat, lowerPurple1, upperPurple1, maskPurple1);
            Core.inRange(hsvMat, lowerPurple2, upperPurple2, maskPurple2);
            Core.addWeighted(maskPurple1, 1.0, maskPurple2, 1.0, 0.0, maskPurple);

            // Count non-zero pixels
            double greenPixels = Core.countNonZero(maskGreen);
            double purplePixels = Core.countNonZero(maskPurple);

            double totalPixels = input.rows() * input.cols();

            // Determine dominant color
            double maxPixels = Math.max(greenPixels, purplePixels);

            if (maxPixels > totalPixels * 0.01) { // 1% threshold
                Mat dominantMask;

                if (maxPixels == greenPixels) {
                    detectedColor = "Green";
                    colorPercentage = (greenPixels / totalPixels) * 100;
                    dominantMask = maskGreen;
                } else {
                    detectedColor = "Purple";
                    colorPercentage = (purplePixels / totalPixels) * 100;
                    dominantMask = maskPurple;
                }

                // Find contours to get the center of the detected color
                List<org.opencv.core.MatOfPoint> contours = new ArrayList<>();
                Imgproc.findContours(dominantMask, contours, hierarchy,
                        Imgproc.RETR_EXTERNAL, Imgproc.CHAIN_APPROX_SIMPLE);

                if (!contours.isEmpty()) {
                    // Find the largest contour
                    double maxArea = 0;
                    int maxIndex = 0;
                    for (int i = 0; i < contours.size(); i++) {
                        double area = Imgproc.contourArea(contours.get(i));
                        if (area > maxArea) {
                            maxArea = area;
                            maxIndex = i;
                        }
                    }

                    // Calculate the center of the largest contour
                    Moments moments = Imgproc.moments(contours.get(maxIndex));
                    if (moments.m00 != 0) {
                        centerX = (int) (moments.m10 / moments.m00);
                        int centerY = (int) (moments.m01 / moments.m00);

                        // Determine position (left, center, right)
                        if (centerX < input.width() / 3) {
                            position = "Left";
                        } else if (centerX < 2 * input.width() / 3) {
                            position = "Center";
                        } else {
                            position = "Right";
                        }

                        // Draw a circle at the center of detected color
                        Imgproc.circle(input, new Point(centerX, centerY), 10,
                                new Scalar(255, 0, 0), -1);

                        // Draw the largest contour
                        Imgproc.drawContours(input, contours, maxIndex,
                                new Scalar(0, 255, 0), 2);
                    }
                }
            } else {
                detectedColor = "None";
                colorPercentage = 0.0;
                position = "None";
                centerX = 0;
            }

            // Draw position zones on the screen
            Imgproc.line(input, new Point(input.width() / 3, 0),
                    new Point(input.width() / 3, input.height()),
                    new Scalar(255, 255, 0), 2);
            Imgproc.line(input, new Point(2 * input.width() / 3, 0),
                    new Point(2 * input.width() / 3, input.height()),
                    new Scalar(255, 255, 0), 2);

            // Draw detected color text
            Imgproc.putText(input, detectedColor + " " +
                            String.format("%.1f%%", colorPercentage) + " - " + position,
                    new Point(10, 30),
                    Imgproc.FONT_HERSHEY_SIMPLEX,
                    0.8,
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

        public int getCenterX() {
            return centerX;
        }
    }
}
