package org.firstinspires.ftc.teamcode;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

@TeleOp(name = "Driver Hub Test", group = "Diagnostics")
public class testsmth extends LinearOpMode {

    @Override
    public void runOpMode() {
        telemetry.addLine("✅ Driver Hub is connected.");
        telemetry.addLine("✅ Code is running.");
        telemetry.addLine("Press START to begin loop...");
        telemetry.update();

        waitForStart();

        while (opModeIsActive()) {
            telemetry.addLine("✅ Code is actively running.");
            telemetry.addData("Time", "%.1f sec", getRuntime());
            telemetry.update();
            sleep(500);
        }
    }

}
