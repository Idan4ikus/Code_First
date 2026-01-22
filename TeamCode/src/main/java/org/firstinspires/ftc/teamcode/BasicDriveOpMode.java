package org.firstinspires.ftc.teamcode;

import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.arcrobotics.ftclib.hardware.motors.Motor;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;

@TeleOp(name = "Single Motor Control", group = "Examples")
public class BasicDriveOpMode extends LinearOpMode {

    @Override
    public void runOpMode() throws InterruptedException {
        // Initialize motor (name in configuration must match "motor")
        Motor motor = new Motor(hardwareMap, "motor");

        telemetry.addLine("Ready! Press Play.");
        telemetry.update();
        waitForStart();

        while (opModeIsActive()) {
            double power = 0.0;

            // R2 → forward, R1 → backward
            if (gamepad1.right_trigger > 0.1) {
                motor.motor.setPower(-1);   // forward, proportional
            } else if (gamepad1.right_bumper) {
                power = 1.0;                     // full speed backward
            }

            motor.set(power);

            telemetry.addData("Power", power);
            telemetry.update();
        }

        motor.stopMotor();
    }
}
