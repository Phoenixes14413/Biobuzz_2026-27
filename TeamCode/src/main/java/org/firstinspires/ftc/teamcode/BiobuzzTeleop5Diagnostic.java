package org.firstinspires.ftc.teamcode;

import com.qualcomm.hardware.rev.RevHubOrientationOnRobot;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.IMU;
import com.qualcomm.robotcore.hardware.PwmControl;
import com.qualcomm.robotcore.hardware.ServoImplEx;
import com.qualcomm.robotcore.hardware.VoltageSensor;
import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;

@TeleOp(name = "BiobuzzTeleop5Diagnostic", group = "Linear Opmode")
public class BiobuzzTeleop5Diagnostic extends LinearOpMode {
    private static final int MAX_RPM = 6000, STEP = 100, START_RPM = 4000;
    private static final double TICKS_PER_REV = 28.0;
    private static final double GATE_CLOSED = 150.0 / 300.0;
    private static final double MIN_V = 9.0, MAX_V = 15.0;
    private static final long SAMPLE_NS = 40_000_000L;
    private static final double F = 32767.0 / 2520.0;
    private static final double P = .1 * F, I = .1 * P;

    private DcMotor fl, fr, bl, br;
    private DcMotorEx intake, intake2;
    private IMU imu, imu2;
    private Launcher pollen, nectar;
    private final Command pc = new Command(), nc = new Command();
    private double battery = Double.NaN, minimumBattery = Double.POSITIVE_INFINITY;
    private boolean batteryFault;
    private double faultBattery = Double.NaN;

    // Existing TeleOp 3/4 dual-IMU drive and wall reset state.
    private double yaw1 = Double.NaN, yaw2 = Double.NaN;
    private double heading = Double.NaN, diff = Double.NaN;
    private double oldYaw1 = Double.NaN, oldYaw2 = Double.NaN;
    private long oldYawTime;
    private boolean bad1, bad2, lastBack, wallPending;
    private int preference, wallMask;
    private long wallStart, wallStill;
    private double wallYaw1, wallYaw2;
    private String source = "NONE", wallStatus = "Ready";

    @Override public void runOpMode() {
        try {
            initHardware();
            telemetry.addLine("G2 A/Y: pollen RPM; RT toggle. D-pad D/U: nectar; LT toggle.");
            telemetry.addLine("DIAGNOSTIC: fixed hub PIDF; gates remain closed; B stops both.");
            telemetry.addLine("Clear game pieces, keep hands away, test at low RPM first.");
            telemetry.update();
            waitForStart();
            if (isStopRequested()) return;
            resetYaws();
            syncCommands();
            lastBack = gamepad1.back;
            long lastTelemetry = 0, lastBatteryRead = 0;
            while (opModeIsActive()) {
                long now = System.nanoTime();
                if (lastBatteryRead == 0 || now - lastBatteryRead >= SAMPLE_NS) {
                    battery = readBattery();
                    lastBatteryRead = now;
                    if (valid(battery)) minimumBattery = Math.min(minimumBattery, battery);
                    if (!batteryFault && (!valid(battery) || battery < MIN_V || battery > MAX_V)) {
                        batteryFault = true; faultBattery = battery;
                        pollen.fail("Battery cutoff", battery); nectar.fail("Battery cutoff", battery);
                    }
                }
                handleCommands(now);
                updateDrive(now, false);
                double in = deadband(gamepad2.left_stick_y);
                intake.setPower(in);
                if (intake2 != null) intake2.setPower(in);

                if (batteryFault) {
                    pc.enabled = nc.enabled = false;
                    pollen.off(); nectar.off();
                } else {
                    pollen.update(pc.target(), battery, now);
                    nectar.update(nc.target(), battery, now);
                }
                if (now - lastTelemetry >= 100_000_000L) {
                    telemetry.addData("Battery", "%.2f V%s", battery,
                            batteryFault ? " - LAUNCHERS LOCKED" : "");
                    telemetry.addData("Min battery / fault voltage", "%.2f / %.2f V", minimumBattery, faultBattery);
                    telemetry.addLine("DIAGNOSTIC: gates closed, fixed hub PIDF");
                    pollen.show(pc); nectar.show(nc);
                    telemetry.addData("Heading", "%.1f deg (%s)", Math.toDegrees(heading), source);
                    telemetry.addData("Wall reset", wallStatus);
                    telemetry.addData("IMU difference", "%.1f deg", Math.toDegrees(diff));
                    telemetry.addLine("G2 B stops both | A/Y & RT | D-pad D/U & LT");
                    telemetry.update(); lastTelemetry = now;
                }
                idle();
            }
        } finally {
            safeStop(fl); safeStop(fr); safeStop(bl); safeStop(br);
            safeStop(intake); safeStop(intake2);
            if (pollen != null) pollen.off();
            if (nectar != null) nectar.off();
        }
    }

    private void initHardware() {
        fl = driveMotor("frontLeft", false); fr = driveMotor("frontRight", true);
        bl = driveMotor("backLeft", false); br = driveMotor("backRight", true);
        intake = hardwareMap.get(DcMotorEx.class, "intake");
        intake2 = hardwareMap.tryGet(DcMotorEx.class, "outtake");
        setupIntake(intake, false);
        if (intake2 != null) setupIntake(intake2, true);
        pollen = new Launcher("Pollen", "pollenOuttake", "pollenGate", false);
        nectar = new Launcher("Nectar", "nectarOuttake", "nectarGate", true);
        imu = initImu("imu", RevHubOrientationOnRobot.LogoFacingDirection.RIGHT,
                RevHubOrientationOnRobot.UsbFacingDirection.UP);
        imu2 = initImu("imu2", RevHubOrientationOnRobot.LogoFacingDirection.LEFT,
                RevHubOrientationOnRobot.UsbFacingDirection.DOWN);
    }

    private DcMotor driveMotor(String name, boolean reverse) {
        DcMotor m = hardwareMap.get(DcMotor.class, name);
        setupMotor(m, reverse, true); return m;
    }
    private static void setupMotor(DcMotor m, boolean reverse, boolean brake) {
        m.setPower(0);
        m.setDirection(reverse ? DcMotor.Direction.REVERSE : DcMotor.Direction.FORWARD);
        m.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        m.setZeroPowerBehavior(brake ? DcMotor.ZeroPowerBehavior.BRAKE : DcMotor.ZeroPowerBehavior.FLOAT);
    }
    private static void setupIntake(DcMotor m, boolean reverse) {
        m.setPower(0);
        m.setDirection(reverse ? DcMotor.Direction.REVERSE : DcMotor.Direction.FORWARD);
        m.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
    }
    private double readBattery() {
        double result = Double.POSITIVE_INFINITY;
        for (VoltageSensor sensor : hardwareMap.voltageSensor) {
            try {
                double v = sensor.getVoltage();
                if (valid(v) && v > 0) result = Math.min(result, v);
            } catch (RuntimeException ignored) { }
        }
        return valid(result) ? result : Double.NaN;
    }

    private static final class Command {
        int rpm = START_RPM;
        boolean enabled, upOld, downOld, triggerHeld;
        void sync(boolean up, boolean down, double trigger) {
            enabled = false; upOld = up; downOld = down; triggerHeld = trigger > .25;
        }
        void update(boolean up, boolean down, double trigger) {
            if (!(up && down)) {
                if (up && !upOld) rpm = rpm == MAX_RPM ? 0 : rpm + STEP;
                if (down && !downOld) rpm = rpm == 0 ? MAX_RPM : rpm - STEP;
            }
            upOld = up; downOld = down;
            if (triggerHeld) { if (trigger <= .25) triggerHeld = false; }
            else if (trigger >= .50) { triggerHeld = true; enabled = !enabled; }
        }
        int target() { return enabled ? rpm : 0; }
    }
    private void syncCommands() {
        pc.sync(gamepad2.y, gamepad2.a, gamepad2.right_trigger);
        nc.sync(gamepad2.dpad_up, gamepad2.dpad_down, gamepad2.left_trigger);
    }
    private void handleCommands(long now) {
        if (gamepad2.b || batteryFault) {
            syncCommands(); pollen.off(); nectar.off(); return;
        }
        pc.update(gamepad2.y, gamepad2.a, gamepad2.right_trigger);
        nc.update(gamepad2.dpad_up, gamepad2.dpad_down, gamepad2.left_trigger);
    }

    // Isolation test: let the REV Hub run its native velocity feedback loop.
    // No learning, software PI, calibration, or automatic feeding in this OpMode.
    private final class Launcher {
        final String label;
        DcMotorEx motor;
        ServoImplEx gate;
        int target, faultTarget;
        double rpm = Double.NaN, peak = 0, faultRpm = Double.NaN;
        double faultVolts = Double.NaN, faultPower = Double.NaN;
        double power = 0;
        long lastSample, stallSince, reverseSince;
        String fault;
        Launcher(String label, String motorName, String gateName, boolean reverse) {
            this.label = label;
            try {
                motor = hardwareMap.get(DcMotorEx.class, motorName);
                setupMotor(motor, reverse, false);
                gate = hardwareMap.tryGet(ServoImplEx.class, gateName);
                if (gate != null) {
                    gate.setPwmRange(new PwmControl.PwmRange(500,2500));
                    gate.setPosition(GATE_CLOSED);
                }
                motor.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
                motor.setVelocityPIDFCoefficients(P,I,0,F);
            } catch (RuntimeException e) { fail("Init: " + e.getMessage(), battery); }
        }
        void update(int requested, double volts, long now) {
            if (motor == null || fault != null) return;
            try {
                if (requested != target) {
                    target = requested;
                    stallSince = reverseSince = 0;
                    if (target == 0) motor.setPower(0);
                    else motor.setVelocity(target * TICKS_PER_REV / 60.0);
                }
                if (lastSample != 0 && now - lastSample < SAMPLE_NS) return;
                lastSample = now;
                rpm = motor.getVelocity() * 60.0 / TICKS_PER_REV;
                power = motor.getPower(); // SDK reported power, not necessarily measured PWM.
                if (valid(rpm)) peak = Math.max(peak, Math.abs(rpm));
                if (!valid(rpm) || Math.abs(rpm) > 6300) { fail("Encoder/overspeed", volts); return; }
                if (target == 0) return;
                if (rpm < -150) {
                    if (reverseSince == 0) reverseSince = now;
                    if (now - reverseSince >= 250_000_000L) { fail("Wrong encoder direction", volts); return; }
                } else reverseSince = 0;
                if (target >= 1000 && Math.abs(rpm) < 100) {
                    if (stallSince == 0) stallSince = now;
                    if (now - stallSince >= 1_000_000_000L) { fail("Stall/encoder disconnected", volts); return; }
                } else stallSince = 0;
            } catch (RuntimeException e) { fail("SDK: " + e.getMessage(), volts); }
        }
        void off() {
            if (gate != null) try { gate.setPosition(GATE_CLOSED); } catch (RuntimeException ignored) { }
            if (motor != null) try { motor.setPower(0); } catch (RuntimeException ignored) { }
            target = 0; stallSince = reverseSince = 0;
        }
        void fail(String why, double volts) {
            if (fault == null) {
                fault = why; faultRpm = rpm; faultTarget = target;
                faultVolts = volts; faultPower = power;
            }
            off();
        }
        void show(Command cmd) {
            telemetry.addData(label, "%s | selected %d | target %d | encoder %.0f RPM",
                    fault != null ? "FAULT: " + fault : target == 0 ? "OFF" : "RUNNING",
                    cmd.rpm, target, rpm);
            telemetry.addData(label + " peak / SDK power", "%.0f RPM / %.2f", peak, power);
            if (fault != null) telemetry.addData(label + " fault snapshot",
                    "target %d | RPM %.0f | %.2f V | power %.2f", faultTarget, faultRpm, faultVolts, faultPower);
            if (motor != null) telemetry.addData(label + " port", motor.getConnectionInfo() + " / " + motor.getPortNumber());
        }
    }

    private IMU initImu(String name, RevHubOrientationOnRobot.LogoFacingDirection logo,
                       RevHubOrientationOnRobot.UsbFacingDirection usb) {
        try {
            IMU sensor = hardwareMap.get(IMU.class, name);
            return sensor.initialize(new IMU.Parameters(new RevHubOrientationOnRobot(logo, usb))) ? sensor : null;
        } catch (RuntimeException e) { return null; }
    }
    private static boolean reset(IMU sensor) {
        if (sensor == null) return false;
        try { sensor.resetYaw(); return true; } catch (RuntimeException e) { return false; }
    }
    private int resetYaws() {
        boolean a = reset(imu), b = reset(imu2);
        bad1 = imu != null && !a; bad2 = imu2 != null && !b;
        oldYaw1 = oldYaw2 = yaw1 = yaw2 = heading = diff = Double.NaN;
        oldYawTime = 0; source = "RESETTING";
        return (a ? 1 : 0) + (b ? 1 : 0);
    }
    private static double readYaw(IMU sensor) {
        if (sensor == null) return Double.NaN;
        try { return wrap(sensor.getRobotYawPitchRollAngles().getYaw(AngleUnit.RADIANS)); }
        catch (RuntimeException e) { return Double.NaN; }
    }
    private void updateHeading(long now) {
        yaw1 = readYaw(imu); yaw2 = readYaw(imu2);
        boolean both = valid(yaw1) && valid(yaw2);
        diff = both ? Math.abs(wrap(yaw1 - yaw2)) : Double.NaN;
        if (both && valid(oldYaw1) && valid(oldYaw2) && oldYawTime != 0
                && now - oldYawTime < 150_000_000L && diff > Math.toRadians(12)) {
            double a = Math.abs(wrap(yaw1 - oldYaw1)), b = Math.abs(wrap(yaw2 - oldYaw2));
            if (a > Math.toRadians(50) && b < Math.toRadians(15)) bad1 = true;
            else if (b > Math.toRadians(50) && a < Math.toRadians(15)) bad2 = true;
        }
        oldYaw1 = yaw1; oldYaw2 = yaw2; oldYawTime = now;
        boolean a = valid(yaw1) && !bad1, b = valid(yaw2) && !bad2;
        if (preference == 1 && a) { heading = yaw1; source = "CONTROL chosen"; }
        else if (preference == 2 && b) { heading = yaw2; source = "EXPANSION chosen"; }
        else if (a && b && diff < Math.toRadians(12)) {
            double taper = Math.min(1, (Math.toRadians(12) - diff) / Math.toRadians(4));
            heading = wrap(yaw1 + .5 * taper * wrap(yaw2 - yaw1)); source = "FUSED";
        } else if (a) { heading = yaw1; source = "CONTROL"; }
        else if (b) { heading = yaw2; source = "EXPANSION"; }
        else { heading = Double.NaN; source = "NONE"; }
    }
    private void updateDrive(long now, boolean lock) {
        if (gamepad1.a) preference = 0;
        else if (gamepad1.dpad_left) preference = 1;
        else if (gamepad1.dpad_right) preference = 2;
        if (gamepad1.back && !lastBack) {
            wallPending = true; wallStart = now; wallStill = 0; wallMask = 0;
            wallStatus = "Waiting for stillness";
        }
        lastBack = gamepad1.back;
        updateHeading(now);
        boolean inhibit = wallPending || lock;
        if (wallPending) updateWall(now);
        if (inhibit) { drive(0,0,0,1); return; }
        double x = -deadband(gamepad1.left_stick_x);
        double y = -deadband(-gamepad1.left_stick_y);
        double r = deadband(gamepad1.right_stick_x);
        double turn = .55 * r + .45 * r*r*r;
        double right = x, forward = y;
        if (!gamepad1.left_bumper && valid(heading)) {
            right = x * Math.cos(heading); forward = y - x * Math.sin(heading);
        }
        double norm = Math.max(1, Math.hypot(right, forward));
        drive(forward/norm, right/norm, turn, gamepad1.right_bumper ? .35 : 1);
    }
    private void updateWall(long now) {
        int mask = (valid(yaw1) ? 1 : 0) | (valid(yaw2) ? 2 : 0);
        if (mask == 0) { wallPending = false; wallStatus = "No readable IMU"; return; }
        if (mask != wallMask || wallStill == 0
                || ((mask & 1) != 0 && Math.abs(wrap(yaw1-wallYaw1)) > Math.toRadians(1))
                || ((mask & 2) != 0 && Math.abs(wrap(yaw2-wallYaw2)) > Math.toRadians(1))) {
            wallStill = now; wallMask = mask; wallYaw1 = yaw1; wallYaw2 = yaw2;
        }
        if (now - wallStill >= 300_000_000L) {
            int count = resetYaws(); wallPending = false;
            wallStatus = count > 0 ? "Zeroed (" + count + " IMU)" : "Reset failed";
            if (count > 0) try { gamepad1.rumble(160); } catch (RuntimeException ignored) { }
        } else if (now - wallStart >= 2_000_000_000L) {
            wallPending = false; wallStatus = "Timeout: press BACK again";
        }
    }
    private void drive(double f, double s, double t, double scale) {
        double a = f+s+t, b = f-s-t, c = f-s+t, d = f+s-t;
        double n = Math.max(1, Math.max(Math.max(Math.abs(a),Math.abs(b)),Math.max(Math.abs(c),Math.abs(d))));
        fl.setPower(scale*a/n); fr.setPower(scale*b/n); bl.setPower(scale*c/n); br.setPower(scale*d/n);
    }
    private static void safeStop(DcMotor m) {
        if (m != null) try { m.setPower(0); } catch (RuntimeException ignored) { }
    }
    private static double deadband(double v) {
        return Math.abs(v) <= .04 ? 0 : Math.copySign((Math.abs(v)-.04)/.96,v);
    }
    private static double wrap(double v) { return Math.atan2(Math.sin(v),Math.cos(v)); }
    private static boolean valid(double v) { return !Double.isNaN(v) && !Double.isInfinite(v); }
    private static double clamp(double v, double lo, double hi) { return Math.max(lo,Math.min(hi,v)); }
}
