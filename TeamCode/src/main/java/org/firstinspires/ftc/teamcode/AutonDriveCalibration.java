package org.firstinspires.ftc.teamcode;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.util.ElapsedTime;

/**
 * Drive calibration for BiobuzzAuton.
 *
 * HOW TO USE:
 *  1. Put the robot on the field with a tape measure / mark where it starts.
 *  2. Press START, then press:
 *        A = drive FORWARD for 3 s      B = drive BACKWARD for 3 s
 *        X = strafe LEFT for 3 s        Y = strafe RIGHT for 3 s
 *  3. Measure how far the robot actually went (inches).
 *  4. Type that number in with the D-pad:
 *        D-pad UP / DOWN    = +1 / -1 inch
 *        D-pad RIGHT / LEFT = +0.1 / -0.1 inch
 *  5. Telemetry shows the line to copy into BiobuzzAuton, e.g.
 *        FORWARD_IN_PER_SEC = 21.40
 *  6. Do this for all 4 directions (strafing is usually slower than forward).
 *
 * Uses the same motor setup as BiobuzzTeleop5 and the same power /
 * battery compensation as BiobuzzAuton, so the numbers match the auton.
 */
@TeleOp(name = "Auton Drive Calibration", group = "Calibration")
public class AutonDriveCalibration extends LinearOpMode {
    private static final double TEST_SECONDS = 3.0;

    private DcMotor fl, fr, bl, br;
    private String lastTest = "none yet";
    private String constantName = "";
    private double measuredInches = 0;
    private double avgVoltage = Double.NaN;
    private double avgPower = Double.NaN;
    private long avgTicks = 0;
    private double finalHeading = Double.NaN;
    private BiobuzzAuton.HeadingSensor imu;

    @Override public void runOpMode() {
        fl = BiobuzzAuton.driveMotor(hardwareMap, "frontLeft", false);
        fr = BiobuzzAuton.driveMotor(hardwareMap, "frontRight", true);
        bl = BiobuzzAuton.driveMotor(hardwareMap, "backLeft", false);
        br = BiobuzzAuton.driveMotor(hardwareMap, "backRight", true);
        imu = new BiobuzzAuton.HeadingSensor(hardwareMap);

        telemetry.addLine("Auton Drive Calibration ready.");
        telemetry.addLine("After START: A fwd | B back | X left | Y right (3 s each)");
        telemetry.update();
        waitForStart();

        boolean oldA = false, oldB = false, oldX = false, oldY = false;
        boolean oldUp = false, oldDown = false, oldLeft = false, oldRight = false;

        try {
            while (opModeIsActive()) {
                boolean a = gamepad1.a, b = gamepad1.b, x = gamepad1.x, y = gamepad1.y;
                if (a && !oldA) runTest("FORWARD", "FORWARD_IN_PER_SEC", 1, 0);
                else if (b && !oldB) runTest("BACKWARD", "BACKWARD_IN_PER_SEC", -1, 0);
                else if (x && !oldX) runTest("STRAFE LEFT", "STRAFE_LEFT_IN_PER_SEC", 0, -1);
                else if (y && !oldY) runTest("STRAFE RIGHT", "STRAFE_RIGHT_IN_PER_SEC", 0, 1);
                oldA = gamepad1.a; oldB = gamepad1.b; oldX = gamepad1.x; oldY = gamepad1.y;

                boolean up = gamepad1.dpad_up, down = gamepad1.dpad_down;
                boolean left = gamepad1.dpad_left, right = gamepad1.dpad_right;
                if (up && !oldUp) measuredInches += 1.0;
                if (down && !oldDown) measuredInches -= 1.0;
                if (right && !oldRight) measuredInches += 0.1;
                if (left && !oldLeft) measuredInches -= 0.1;
                measuredInches = Math.max(0, Math.round(measuredInches * 10) / 10.0);
                oldUp = up; oldDown = down; oldLeft = left; oldRight = right;

                showResults();
                idle();
            }
        } finally {
            BiobuzzAuton.stopAll(fl, fr, bl, br);
        }
    }

    /** forward: +1 forward / -1 back. right: +1 right / -1 left. */
    private void runTest(String label, String constant, double forward, double right) {
        lastTest = label;
        constantName = constant;
        measuredInches = 0;

        double voltageSum = 0, powerSum = 0;
        int samples = 0;
        long[] start = {fl.getCurrentPosition(), fr.getCurrentPosition(),
                bl.getCurrentPosition(), br.getCurrentPosition()};

        imu.reset(); // hold the heading the robot has right now
        ElapsedTime timer = new ElapsedTime();
        while (opModeIsActive() && timer.seconds() < TEST_SECONDS) {
            double volts = BiobuzzAuton.readBattery(hardwareMap);
            double power = BiobuzzAuton.compensatedPower(volts);
            double turn = imu.correction(0);
            BiobuzzAuton.setDrive(fl, fr, bl, br, forward * power, right * power, turn);
            if (!Double.isNaN(volts)) { voltageSum += volts; powerSum += power; samples++; }
            telemetry.addData("Running", "%s  %.1f / %.1f s", label, timer.seconds(), TEST_SECONDS);
            telemetry.addData("Heading", "%.1f deg | correction %.2f | %s", imu.headingDeg(), turn, imu.status());
            telemetry.update();
        }
        finalHeading = imu.headingDeg();
        BiobuzzAuton.stopAll(fl, fr, bl, br);
        sleep(500); // let the robot settle so the measured distance includes the stop

        avgVoltage = samples > 0 ? voltageSum / samples : Double.NaN;
        avgPower = samples > 0 ? powerSum / samples : BiobuzzAuton.DRIVE_POWER;
        avgTicks = (Math.abs(fl.getCurrentPosition() - start[0]) + Math.abs(fr.getCurrentPosition() - start[1])
                + Math.abs(bl.getCurrentPosition() - start[2]) + Math.abs(br.getCurrentPosition() - start[3])) / 4;
    }

    private void showResults() {
        telemetry.addLine("A fwd | B back | X strafe L | Y strafe R  (3 s each)");
        telemetry.addLine("D-pad UP/DOWN +/-1 in | RIGHT/LEFT +/-0.1 in");
        telemetry.addLine();
        telemetry.addData("Last test", lastTest);
        telemetry.addData("Measured distance", "%.1f inches  (enter with D-pad)", measuredInches);
        telemetry.addData("Test time", "%.1f s at DRIVE_POWER %.2f", TEST_SECONDS, BiobuzzAuton.DRIVE_POWER);
        telemetry.addData("Avg battery / applied power", "%.2f V / %.3f", avgVoltage, avgPower);
        telemetry.addData("Avg encoder ticks (info only)", avgTicks);
        telemetry.addData("Heading change during test", "%.1f deg | %s", finalHeading, imu.status());
        if (!constantName.isEmpty()) {
            double ips = measuredInches / TEST_SECONDS;
            telemetry.addLine();
            telemetry.addLine("COPY INTO BiobuzzAuton:");
            telemetry.addLine(String.format("  %s = %.2f;", constantName, ips));
            telemetry.addData("Inches in 3 s", "%.1f", measuredInches);
        }
        telemetry.update();
    }
}
