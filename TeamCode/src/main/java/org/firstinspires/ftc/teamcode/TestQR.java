//package org.firstinspires.ftc.teamcode;
//
//import androidx.annotation.NonNull;
//
//import com.qualcomm.robotcore.eventloop.opmode.OpMode;
//import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
//
//import org.firstinspires.ftc.robotcore.external.hardware.camera.WebcamName;
//import org.firstinspires.ftc.vision.VisionPortal;
//import org.firstinspires.ftc.vision.apriltag.AprilTagDetection;
//import org.firstinspires.ftc.vision.apriltag.AprilTagProcessor;
//
//import java.util.List;
//
//@TeleOp(name = "TestQR", group = "Testing")
//public class TestQR extends OpMode {
//
//    // Vision components
//    private VisionPortal visionPortal;
//    private AprilTagProcessor aprilTag;
//    private String[] arr = new String[3];
//
//    @NonNull
//    @Override
//    public String toString() {
//        return super.toString();
//    }
//
//    @Override
//    public void init() {
//
//        // --- AprilTag Processor ---
//        aprilTag = new AprilTagProcessor.Builder()
//                .build();   // ברירת מחדל – עובד עם תגי 36h11 של FTC
//
//        // --- Camera + VisionPortal ---
//        visionPortal = new VisionPortal.Builder()
//                .setCamera(hardwareMap.get(WebcamName.class, "Webcam 1"))
//                .addProcessor(aprilTag)
//                .enableLiveView(true)   // מפעיל תצוגת מצלמה על ה-RC
//                .build();
//
//        telemetry.addLine("Initialized – point an AprilTag at the camera");
//        telemetry.update();
//    }
//
//    @Override
//    public void loop() {
//
//        // --- Get detections ---
//        List<AprilTagDetection> detections = aprilTag.getDetections();
//
//        if (!detections.isEmpty()) {
//
//            AprilTagDetection tag = detections.get(0);
//
//            telemetry.addLine("AprilTag FOUND!");
//            telemetry.addData("Tag ID", tag.id);
//            if(tag.id == 21)
//            {
//                arr[0] = "G";
//                arr[1] = "P";
//                arr[2] = "P";
//            }
//            else if(tag.id == 22)
//            {
//                arr[0] = "P";
//                arr[1] = "G";
//                arr[2] = "P";
//            }
//            else if(tag.id == 23)
//            {
//                arr[0] = "P";
//                arr[1] = "P";
//                arr[2] = "G";
//            }
//            telemetry.addLine("The seder:["+arr[0]+","+arr[1]+","+arr[2]+"]");
//            if (tag.ftcPose != null) {
//                telemetry.addData("X (m)", "%.2f", tag.ftcPose.x);
//                telemetry.addData("Y (m)", "%.2f", tag.ftcPose.y);
//                telemetry.addData("Z (m)", "%.2f", tag.ftcPose.z);
//                telemetry.addData("Yaw (deg)",   "%.1f", tag.ftcPose.yaw);
//                telemetry.addData("Pitch (deg)", "%.1f", tag.ftcPose.pitch);
//                telemetry.addData("Roll (deg)",  "%.1f", tag.ftcPose.roll);
//            } else {
//                telemetry.addLine("No ftcPose available (check calibration/tag size).");
//            }
//
//        } else {
//            telemetry.addLine("No AprilTag detected");
//        }
//
//        telemetry.update();
//    }
//
//    @Override
//    public void stop() {
//        if (visionPortal != null) {
//            visionPortal.close();
//        }
//    }
//}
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

import org.firstinspires.ftc.vision.VisionPortal;
import org.firstinspires.ftc.vision.apriltag.AprilTagDetection;
import org.firstinspires.ftc.vision.apriltag.AprilTagProcessor;

import java.util.ArrayList;
import java.util.List;

@TeleOp(name = "TestCamQR", group = "Testing")
public class TestQR extends OpMode {

    // --- Drive + intake ---
    private DcMotorEx fl, fr, bl, br;
    private CRServo intake;

    // --- Color camera (EasyOpenCV) ---
    private OpenCvCamera webcam;
    private ColorDetectionPipeline pipeline;

    // --- AprilTag (VisionPortal) ---
    private VisionPortal visionPortal;
    private AprilTagProcessor aprilTag;
    private String[] arr = new String[3];

    // --- Color search state ---
    private boolean bPressed = false;
    private boolean xPressed = false;

    private boolean searchingForCenterGreen = false;
    private boolean searchingForCenterPurple = false;

    private boolean approachingGreen = false;   // כרגע לא בשימוש אצלך אבל השארתי
    private boolean approachingPurple = false;

    private boolean searchingForColor = false;
    private String targetColor = "None";

    // Search config
    private static final double SEARCH_TURN_POWER = 0.2;         // כמה מהר לסובב
    private static final double CENTER_TOLERANCE_PIXELS = 40.0;  // טולרנס סביב האמצע

    @Override
    public void init() {
        // --- Hardware map ---
        intake = hardwareMap.get(CRServo.class, "intake");

        fl = hardwareMap.get(DcMotorEx.class, "motor");    // FRONT LEFT
        fr = hardwareMap.get(DcMotorEx.class, "motor2");   // FRONT RIGHT
        bl = hardwareMap.get(DcMotorEx.class, "motor3");   // BACK LEFT
        br = hardwareMap.get(DcMotorEx.class, "motor4");   // BACK RIGHT

        fl.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        fr.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        bl.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        br.setMode(DcMotor.RunMode.RUN_USING_ENCODER);

        fl.setDirection(DcMotorSimple.Direction.REVERSE);
        bl.setDirection(DcMotorSimple.Direction.REVERSE);
        fr.setDirection(DcMotorSimple.Direction.FORWARD);
        br.setDirection(DcMotorSimple.Direction.FORWARD);

        // --- EasyOpenCV camera for color detection ---
        int cameraMonitorViewId = hardwareMap.appContext.getResources()
                .getIdentifier("cameraMonitorViewId", "id",
                        hardwareMap.appContext.getPackageName());

        webcam = OpenCvCameraFactory.getInstance().createWebcam(
                hardwareMap.get(WebcamName.class, "Webcam 1"),
                cameraMonitorViewId);

        pipeline = new ColorDetectionPipeline();
        webcam.setPipeline(pipeline);

        webcam.openCameraDeviceAsync(new OpenCvCamera.AsyncCameraOpenListener() {
            @Override
            public void onOpened() {
                webcam.startStreaming(640, 480, OpenCvCameraRotation.UPRIGHT);
            }

            @Override
            public void onError(int errorCode) {
                telemetry.addData("Error", "Camera failed to open (EasyOpenCV): " + errorCode);
                telemetry.update();
            }
        });

        // --- VisionPortal + AprilTag ---
        aprilTag = new AprilTagProcessor.Builder()
                .build();   // תגי 36h11 של FTC

        visionPortal = new VisionPortal.Builder()
                .setCamera(hardwareMap.get(WebcamName.class, "Webcam 1"))
                .addProcessor(aprilTag)
                .enableLiveView(true)
                .build();

        telemetry.addLine("Initialized –");
        telemetry.addLine("B: center on GREEN (auto turn)");
        telemetry.addLine("X: center on PURPLE (auto turn)");
        telemetry.addLine("AprilTag: show G/P/G in arr[0..2]");
        telemetry.update();
    }

    @Override
    public void start() {
        intake.setPower(0.0);
    }

    @Override
    public void loop() {
        // ======================
        // 1. כפתורים ל־AUTO ALIGN על צבע
        // ======================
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

        // ======================
        // 2. לוגיקת סיבוב לפי צבע
        // ======================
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
            boolean centered = Math.abs(centerX - imageCenterX) <= CENTER_TOLERANCE_PIXELS && centerX != 0;

            if (correctColor && centered) {
                setDrivePower(0.0, 0.0, 0.0);

                searchingForCenterGreen = false;
                searchingForCenterPurple = false;

                telemetry.addData("Auto-align", "FOUND %s in center, stopping", wantedColor);
            } else {
                setDrivePower(0.0, 0.0, SEARCH_TURN_POWER);
                telemetry.addData("Auto-align", "Searching for centered %s...", wantedColor);
            }
        } else {
            // ======================
            // 3. אינטייק טריגרים (כשלא בסריקה)
            // ======================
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

            // ======================
            // 4. שליטה ידנית על המקנום
            // ======================
            double fwd    = gamepad1.left_stick_x;
            double strafe = -gamepad1.left_stick_y;
            double turn   = gamepad1.right_stick_x;

            setDrivePower(fwd, strafe, turn);

            telemetry.addData("fwd/strafe/turn", "%.2f / %.2f / %.2f", fwd, strafe, turn);
        }

        // ======================
        // 5. AprilTag → מילוי arr[0..2]
        // ======================
        List<AprilTagDetection> detections = aprilTag.getDetections();

        if (!detections.isEmpty()) {
            AprilTagDetection tag = detections.get(0);

            telemetry.addLine("AprilTag FOUND!");
            telemetry.addData("Tag ID", tag.id);

            if (tag.id == 21) {
                arr[0] = "G";
                arr[1] = "P";
                arr[2] = "P";
            } else if (tag.id == 22) {
                arr[0] = "P";
                arr[1] = "G";
                arr[2] = "P";
            } else if (tag.id == 23) {
                arr[0] = "P";
                arr[1] = "P";
                arr[2] = "G";
            }
            driveByID(tag.id);

            telemetry.addData("The seder", "[%s,%s,%s]", arr[0], arr[1], arr[2]);

            if (tag.ftcPose != null) {
                telemetry.addData("X (m)", "%.2f", tag.ftcPose.x);
                telemetry.addData("Y (m)", "%.2f", tag.ftcPose.y);
                telemetry.addData("Z (m)", "%.2f", tag.ftcPose.z);
                telemetry.addData("Yaw (deg)",   "%.1f", tag.ftcPose.yaw);
                telemetry.addData("Pitch (deg)", "%.1f", tag.ftcPose.pitch);
                telemetry.addData("Roll (deg)",  "%.1f", tag.ftcPose.roll);
            } else {
                telemetry.addLine("No ftcPose available (check calibration/tag size).");
            }
        } else {
            telemetry.addLine("No AprilTag detected");
        }

        // ======================
        // 6. Telemetry כללי
        // ======================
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

    void driveByID(int id)
    {
        if(id == 20)
            telemetry.addLine("driving to 20");
        else if( id == 21)
        {
            for(int i = 0; i < arr.length; i++)
            {
                telemetry.addLine("seraching for " + arr[i]);
            }
        }
        else if( id == 22)
        {
            for(int i = 0; i < arr.length; i++)
            {
                telemetry.addLine("seraching for " + arr[i]);
            }
        }
        else if( id == 23)
        {
            for(int i = 0; i < arr.length; i++)
            {
                telemetry.addLine("seraching for " + arr[i]);
            }
        }
    }

    // === עזר למקנום ===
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
        if (visionPortal != null) {
            visionPortal.close();
        }
    }

    // --- Color Detection Pipeline (EasyOpenCV) ---
    class ColorDetectionPipeline extends OpenCvPipeline {

        // HSV color ranges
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
            double totalPixels = input.rows() * input.cols();

            double maxPixels = Math.max(greenPixels, purplePixels);

            if (maxPixels > totalPixels * 0.01) {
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

                List<org.opencv.core.MatOfPoint> contours = new ArrayList<>();
                Imgproc.findContours(dominantMask, contours, hierarchy,
                        Imgproc.RETR_EXTERNAL, Imgproc.CHAIN_APPROX_SIMPLE);

                if (!contours.isEmpty()) {
                    double maxArea = 0;
                    int maxIndex = 0;
                    for (int i = 0; i < contours.size(); i++) {
                        double area = Imgproc.contourArea(contours.get(i));
                        if (area > maxArea) {
                            maxArea = area;
                            maxIndex = i;
                        }
                    }

                    Moments moments = Imgproc.moments(contours.get(maxIndex));
                    if (moments.m00 != 0) {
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
                    }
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
