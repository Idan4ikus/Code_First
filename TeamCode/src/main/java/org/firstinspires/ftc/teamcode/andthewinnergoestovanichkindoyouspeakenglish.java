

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

@TeleOp(name = "VanichkinMotorDrive_Iterative", group = "Testing")
public class andthewinnergoestovanichkindoyouspeakenglish extends OpMode {

    private DcMotorEx fl, fr, bl, br;
    private CRServo intake;

    // --- Camera / Vision ---
    private OpenCvCamera webcam;
    private ColorDetectionPipeline pipeline;

    // --- Buttons ---
    private boolean bPressed = false;
    private boolean xPressed = false;

    // --- Color search state ---
    private boolean searchingForCenterGreen = false;
    private boolean searchingForCenterPurple = false;

    private boolean searchingForColor = false;
    private String targetColor = "None";

    // --- Config ---
    private static final double SEARCH_TURN_POWER = 0.20;
    private static final double CENTER_TOLERANCE_PIXELS = 90.0;
    private static final int FRAMES_TO_CONFIRM_CENTER = 5;

    // --- Deadzones ---
    private static final double STICK_DEADZONE = 0.08;
    private static final double TRIGGER_DEADZONE = 0.20;

    private int centeredFrames = 0;

    @Override
    public void init() {
        intake = hardwareMap.get(CRServo.class, "intake");

        fl = hardwareMap.get(DcMotorEx.class, "motor");
        fr = hardwareMap.get(DcMotorEx.class, "motor2");
        bl = hardwareMap.get(DcMotorEx.class, "motor3");
        br = hardwareMap.get(DcMotorEx.class, "motor4");

        fl.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        fr.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        bl.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        br.setMode(DcMotor.RunMode.RUN_USING_ENCODER);

        fl.setDirection(DcMotorSimple.Direction.REVERSE);
        bl.setDirection(DcMotorSimple.Direction.REVERSE);
        fr.setDirection(DcMotorSimple.Direction.FORWARD);
        br.setDirection(DcMotorSimple.Direction.FORWARD);

        int cameraMonitorViewId = hardwareMap.appContext.getResources()
                .getIdentifier("cameraMonitorViewId", "id", hardwareMap.appContext.getPackageName());

        webcam = OpenCvCameraFactory.getInstance().createWebcam(
                hardwareMap.get(WebcamName.class, "Webcam 1"),
                cameraMonitorViewId
        );

        pipeline = new ColorDetectionPipeline();
        webcam.setPipeline(pipeline);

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
        telemetry.addLine("B = center GREEN | X = center PURPLE | A = cancel auto");
        telemetry.update();
    }

    @Override
    public void start() {
        intake.setPower(0.0);
    }

    @Override
    public void loop() {

        // ----------------------------
        // 0) Cancel auto with A
        // ----------------------------
        if (gamepad1.a) {
            searchingForCenterGreen = false;
            searchingForCenterPurple = false;
            centeredFrames = 0;
            setDrivePower(0.0, 0.0, 0.0);
        }

        // ----------------------------
        // 1) Button edge detection (B/X)
        // ----------------------------
        if (gamepad1.b && !bPressed) {
            bPressed = true;

            searchingForCenterGreen = true;
            searchingForCenterPurple = false;
            centeredFrames = 0;

            telemetry.addLine("Centering on GREEN...");
        } else if (!gamepad1.b) {
            bPressed = false;
        }

        if (gamepad1.x && !xPressed) {
            xPressed = true;

            searchingForCenterPurple = true;
            searchingForCenterGreen = false;
            centeredFrames = 0;

            telemetry.addLine("Centering on PURPLE...");
        } else if (!gamepad1.x) {
            xPressed = false;
        }

        // ----------------------------
        // 2) If driver moves sticks -> cancel auto mode
        // ----------------------------
        boolean driverWantsControl =
                Math.abs(gamepad1.left_stick_x) > 0.15 ||
                        Math.abs(gamepad1.left_stick_y) > 0.15 ||
                        Math.abs(gamepad1.right_stick_x) > 0.15;

        if (driverWantsControl) {
            searchingForCenterGreen = false;
            searchingForCenterPurple = false;
            centeredFrames = 0;
        }

        // ----------------------------
        // 3) Auto-centering mode
        // ----------------------------
        boolean inCenterSearch = searchingForCenterGreen || searchingForCenterPurple;

        if (inCenterSearch) {
            String detectedColor = pipeline.getDetectedColor();
            int centerX = pipeline.getCenterX();

            int imageCenterX = 640 / 2;

            String wantedColor;
            if (searchingForCenterGreen) {
                wantedColor = "Green";
            } else {
                wantedColor = "Purple";
            }

            boolean correctColor = detectedColor.equals(wantedColor);
            boolean hasValidCenter = centerX != 0;

            int error = centerX - imageCenterX;
            boolean centered = hasValidCenter && (Math.abs(error) <= CENTER_TOLERANCE_PIXELS);

            if (correctColor && centered) {
                centeredFrames++;

                // stay still while confirming
                setDrivePower(0.0, 0.0, 0.0);

                if (centeredFrames >= FRAMES_TO_CONFIRM_CENTER) {
                    searchingForCenterGreen = false;
                    searchingForCenterPurple = false;
                    telemetry.addData("Auto-align", "FOUND %s centered -> STOP", wantedColor);
                } else {
                    telemetry.addData("Auto-align", "Centered %s... (%d/%d)",
                            wantedColor, centeredFrames, FRAMES_TO_CONFIRM_CENTER);
                }
            } else {
                centeredFrames = 0;

                double turnPower;

                if (correctColor && hasValidCenter) {
                    if (error > 0) {
                        turnPower = Math.abs(SEARCH_TURN_POWER);   // object right -> turn right
                    } else {
                        turnPower = -Math.abs(SEARCH_TURN_POWER);  // object left  -> turn left
                    }
                } else {
                    turnPower = Math.abs(SEARCH_TURN_POWER);       // scanning right
                }

                setDrivePower(0.0, 0.0, turnPower);

                telemetry.addData("Auto-align",
                        "Searching %s | detected=%s | centerX=%d | err=%d | turn=%.2f",
                        wantedColor, detectedColor, centerX, error, turnPower);
            }

        } else {

            // ----------------------------
            // 4) Intake control with trigger deadzone
            // ----------------------------
            double rt = gamepad1.right_trigger;
            double lt = gamepad1.left_trigger;

            if (rt < TRIGGER_DEADZONE) rt = 0.0;
            if (lt < TRIGGER_DEADZONE) lt = 0.0;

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
                if (rt > 0.0) {
                    intake.setPower(1.0);
                } else if (lt > 0.0) {
                    intake.setPower(-1.0);
                } else {
                    intake.setPower(0.0);
                }
            }

            // ----------------------------
            // 5) Manual mecanum drive (fixed mapping + stick deadzone)
            // ----------------------------
            double fwd = -gamepad1.left_stick_y;
            double strafe = gamepad1.left_stick_x;
            double turn = gamepad1.right_stick_x;

            if (Math.abs(fwd) < STICK_DEADZONE) fwd = 0.0;
            if (Math.abs(strafe) < STICK_DEADZONE) strafe = 0.0;
            if (Math.abs(turn) < STICK_DEADZONE) turn = 0.0;

            setDrivePower(fwd, strafe, turn);

            telemetry.addData("Drive f/s/t", "%.2f / %.2f / %.2f", fwd, strafe, turn);
        }

        // ----------------------------
        // 6) Telemetry (includes trigger values!)
        // ----------------------------
        telemetry.addData("Auto Green", searchingForCenterGreen ? "YES" : "NO");
        telemetry.addData("Auto Purple", searchingForCenterPurple ? "YES" : "NO");
        telemetry.addData("Detected", pipeline.getDetectedColor());
        telemetry.addData("Pct", "%.2f%%", pipeline.getColorPercentage());
        telemetry.addData("Pos", pipeline.getColorPosition());
        telemetry.addData("CenterX", pipeline.getCenterX());
        telemetry.addData("CenteredFrames", centeredFrames);

        telemetry.addData("RT raw", "%.3f", gamepad1.right_trigger);
        telemetry.addData("LT raw", "%.3f", gamepad1.left_trigger);

        telemetry.update();
    }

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
            Imgproc.cvtColor(input, hsvMat, Imgproc.COLOR_RGB2HSV);

            Core.inRange(hsvMat, lowerGreen, upperGreen, maskGreen);

            Core.inRange(hsvMat, lowerPurple1, upperPurple1, maskPurple1);
            Core.inRange(hsvMat, lowerPurple2, upperPurple2, maskPurple2);
            Core.addWeighted(maskPurple1, 1.0, maskPurple2, 1.0, 0.0, maskPurple);

            double greenPixels = Core.countNonZero(maskGreen);
            double purplePixels = Core.countNonZero(maskPurple);

            double totalPixels = (double) input.rows() * (double) input.cols();

            double maxPixels = Math.max(greenPixels, purplePixels);

            if (maxPixels > totalPixels * 0.01) {
                Mat dominantMask;

                if (maxPixels == greenPixels) {
                    detectedColor = "Green";
                    colorPercentage = (greenPixels / totalPixels) * 100.0;
                    dominantMask = maskGreen;
                } else {
                    detectedColor = "Purple";
                    colorPercentage = (purplePixels / totalPixels) * 100.0;
                    dominantMask = maskPurple;
                }

                List<org.opencv.core.MatOfPoint> contours = new ArrayList<>();
                Imgproc.findContours(dominantMask, contours, hierarchy,
                        Imgproc.RETR_EXTERNAL, Imgproc.CHAIN_APPROX_SIMPLE);

                if (!contours.isEmpty()) {
                    double maxArea = 0.0;
                    int maxIndex = 0;

                    for (int i = 0; i < contours.size(); i++) {
                        double area = Imgproc.contourArea(contours.get(i));
                        if (area > maxArea) {
                            maxArea = area;
                            maxIndex = i;
                        }
                    }

                    Moments moments = Imgproc.moments(contours.get(maxIndex));
                    if (moments.m00 != 0.0) {
                        centerX = (int) (moments.m10 / moments.m00);
                        int centerY = (int) (moments.m01 / moments.m00);

                        if (centerX < input.width() / 3) {
                            position = "Left";
                        } else if (centerX < 2 * input.width() / 3) {
                            position = "Center";
                        } else {
                            position = "Right";
                        }

                        Imgproc.circle(input, new Point(centerX, centerY), 10,
                                new Scalar(255, 0, 0), -1);

                        Imgproc.drawContours(input, contours, maxIndex,
                                new Scalar(0, 255, 0), 2);
                    } else {
                        centerX = 0;
                        position = "None";
                    }
                } else {
                    centerX = 0;
                    position = "None";
                }
            } else {
                detectedColor = "None";
                colorPercentage = 0.0;
                position = "None";
                centerX = 0;
            }

            Imgproc.line(input, new Point(input.width() / 3, 0),
                    new Point(input.width() / 3, input.height()),
                    new Scalar(255, 255, 0), 2);

            Imgproc.line(input, new Point(2 * input.width() / 3, 0),
                    new Point(2 * input.width() / 3, input.height()),
                    new Scalar(255, 255, 0), 2);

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



