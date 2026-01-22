package org.firstinspires.ftc.teamcode;

import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.CRServo;
import com.qualcomm.robotcore.hardware.PIDFCoefficients;

@TeleOp(name = "Two_Drivers", group = "Testing")
public class Two_Drivers extends OpMode {

    // ================= DRIVE =================
    private DcMotorEx FL, FR, BL, BR;

    // ================= MECHANISMS =================
    private DcMotorEx THROWMOTOR;
    private DcMotorEx REV_HEX;

    private CRServo intake;
    private CRServo saveB1;
    private CRServo saveB2;

    // ================= CONSTANTS =================
    private static final double STICK_DEADZONE = 0.08;
    private static final double TRIGGER_DEADZONE = 0.20;

    // ================= SHOOTER =================
    private boolean throwOn = false;
    private boolean lastX = false;

    private static final double MAX_TPS = 3000.0;
    private double throwSpeedPercent = 50.0;
    private static final double SPEED_STEP = 4.0;

    private boolean lastUp = false;
    private boolean lastDown = false;

    // PIDF (basic – tune if needed)
    private static final double NEW_P = 2.5;
    private static final double NEW_I = 0.1;
    private static final double NEW_D = 0.2;
    private static final double NEW_F = 0.5;

    // ==================================================

    @Override
    public void init() {

        intake = hardwareMap.get(CRServo.class, "intake");
        saveB1 = hardwareMap.get(CRServo.class, "saveB1");
        saveB2 = hardwareMap.get(CRServo.class, "saveB2");

        FL = hardwareMap.get(DcMotorEx.class, "front_left_motor");
        FR = hardwareMap.get(DcMotorEx.class, "front_right_motor");
        BL = hardwareMap.get(DcMotorEx.class, "back_left_motor");
        BR = hardwareMap.get(DcMotorEx.class, "back_right_motor");

        THROWMOTOR = hardwareMap.get(DcMotorEx.class, "throw_motor");
        REV_HEX = hardwareMap.get(DcMotorEx.class, "rev_hex_motor");

        // Drive motors
        FL.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        FR.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        BL.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        BR.setMode(DcMotor.RunMode.RUN_USING_ENCODER);

        FL.setDirection(DcMotorSimple.Direction.REVERSE);
        BL.setDirection(DcMotorSimple.Direction.REVERSE);
        FR.setDirection(DcMotorSimple.Direction.FORWARD);
        BR.setDirection(DcMotorSimple.Direction.FORWARD);

        // Shooter
        THROWMOTOR.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        THROWMOTOR.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);

        PIDFCoefficients pidf = new PIDFCoefficients(NEW_P, NEW_I, NEW_D, NEW_F);
        THROWMOTOR.setPIDFCoefficients(DcMotor.RunMode.RUN_USING_ENCODER, pidf);

        // Hex
        REV_HEX.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
    }

    @Override
    public void loop() {

        // ================= INTAKE =================
        double rt = gamepad2.right_trigger;
        double lt = gamepad2.left_trigger;

        if (rt < TRIGGER_DEADZONE) rt = 0;
        if (lt < TRIGGER_DEADZONE) lt = 0;

        if (rt > 0) intake.setPower(1);
        else if (lt > 0) intake.setPower(-1);
        else intake.setPower(0);

        // ================= SAVE B SERVOS =================
        double setPowerL = 0.0;
        double setPowerR = 0.0;

        if (lt > 0) setPowerL = 1.0;
        if (gamepad1.left_bumper) setPowerL = -1.0;

        if (rt > 0) setPowerR = -1.0;
        if (gamepad1.right_bumper) setPowerR = 1.0;

        saveB1.setPower(setPowerL);
        saveB2.setPower(setPowerR);

        // ================= SHOOTER SPEED =================
        if (gamepad2.dpad_up && !lastUp) {
            throwSpeedPercent += SPEED_STEP;
        }
        if (gamepad2.dpad_down && !lastDown) {
            throwSpeedPercent -= SPEED_STEP;
        }

        throwSpeedPercent = Math.max(0, Math.min(100, throwSpeedPercent));

        lastUp = gamepad2.dpad_up;
        lastDown = gamepad2.dpad_down;

        // ================= SHOOTER TOGGLE =================
        if (gamepad2.x && !lastX) {
            throwOn = !throwOn;
        }
        lastX = gamepad2.x;

        if (throwOn) {
            double targetTps = (throwSpeedPercent / 100.0) * MAX_TPS;
            THROWMOTOR.setVelocity(targetTps);
        } else {
            THROWMOTOR.setVelocity(0);
        }

        // ================= REV HEX =================
        double hexPower = 0;
        if (gamepad2.right_bumper) hexPower = 1;
        if (gamepad2.left_bumper) hexPower = -1;
        REV_HEX.setPower(hexPower);

        // ================= DRIVE =================
        double fwd = -gamepad1.left_stick_y;
        double strafe = gamepad1.left_stick_x;
        double turn = gamepad1.right_stick_x;

        if (Math.abs(fwd) < STICK_DEADZONE) fwd = 0;
        if (Math.abs(strafe) < STICK_DEADZONE) strafe = 0;
        if (Math.abs(turn) < STICK_DEADZONE) turn = 0;

        setDrivePower(fwd, strafe, turn);

        // ================= TELEMETRY =================
        telemetry.addData("Throw ON", throwOn);
        telemetry.addData("Speed %", throwSpeedPercent);
        telemetry.addData("Target TPS", (throwSpeedPercent / 100.0) * MAX_TPS);
        telemetry.addData("Actual TPS", THROWMOTOR.getVelocity());
        telemetry.update();
    }

    private void setDrivePower(double fwd, double strafe, double turn) {

        double pFL = fwd + strafe + turn;
        double pFR = fwd - strafe - turn;
        double pBL = fwd - strafe + turn;
        double pBR = fwd + strafe - turn;

        double max = Math.max(1.0,
                Math.max(Math.abs(pFL),
                        Math.max(Math.abs(pFR),
                                Math.max(Math.abs(pBL), Math.abs(pBR)))));

        FL.setPower(pFL / max);
        FR.setPower(pFR / max);
        BL.setPower(pBL / max);
        BR.setPower(pBR / max);
    }
}