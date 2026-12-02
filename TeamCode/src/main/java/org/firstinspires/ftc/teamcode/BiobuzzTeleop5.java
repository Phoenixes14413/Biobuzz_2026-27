package org.firstinspires.ftc.teamcode;

import android.content.Context;
import android.content.SharedPreferences;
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

@TeleOp(name = "BiobuzzTeleop5", group = "Linear Opmode")
public class BiobuzzTeleop5 extends LinearOpMode {
    private static final int MAX_RPM = 6000;
    // Change this constant to adjust the fixed shooter speed.
    private static final int SHOOTER_RPM = 4000;
    private static final double TICKS_PER_REV = 28.0, REF_V = 12.0;
    private static final double GATE_CLOSED = 150.0 / 300.0;
    private static final double GATE_OPEN = 90.0 / 300.0;
    private static final double MIN_V = 9.0, MAX_V = 15.0;
    private static final long SAMPLE_NS = 40_000_000L;
    private static final long READY_NS = 150_000_000L;
    private static final long LEARN_COOLDOWN_NS = 400_000_000L;
    private static final double READY_RPM = 150.0;
    // Slew the requested speed only; feedback remains free to recover after shots.
    private static final double SPINUP_RPM_PER_SEC = 4500.0;
    private static final double SPINDOWN_RPM_PER_SEC = 9000.0;

    private DcMotor fl, fr, bl, br;
    private DcMotorEx intake, intake2;
    private IMU imu, imu2;
    private Launcher pollen;
    private final Command pc = new Command();
    private final IntakeCommand secondaryIntake = new IntakeCommand();
    private SharedPreferences prefs;
    private double battery = Double.NaN;
    private boolean batteryFault;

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
            telemetry.addLine("G2 A: shooter toggle | left stick Y: intake");
            telemetry.addLine("G2 B: intake2 toggle | Y: reverse intake2");
            telemetry.addLine("Automatic model learning during normal shooter operation.");
            telemetry.addLine("G1 drive unchanged. Both mechanisms start OFF.");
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
                    if (!batteryFault && (!valid(battery) || battery < MIN_V || battery > MAX_V)) {
                        batteryFault = true;
                        pollen.fail("Battery cutoff");
                    }
                }
                handleCommands(now);
                updateDrive(now, false);
                double in = deadband(gamepad2.left_stick_y);
                intake.setPower(in);
                intake2.setPower(secondaryIntake.power(now));

                if (batteryFault) {
                    pc.enabled = false;
                    pollen.off();
                } else {
                    pollen.update(pc.target(), true, battery, now);
                }
                if (now - lastTelemetry >= 100_000_000L) {
                    telemetry.addData("Battery", "%.2f V%s", battery,
                            batteryFault ? " - SHOOTER LOCKED" : "");
                    pollen.show(pc);
                    telemetry.addData("Intake", "%.2f", in);
                    telemetry.addData("Intake2", secondaryIntake.status(now));
                    telemetry.addData("Intake2 port", intake2.getConnectionInfo() + " / " + intake2.getPortNumber());
                    telemetry.addData("Heading", "%.1f deg (%s)", Math.toDegrees(heading), source);
                    telemetry.addData("Wall reset", wallStatus);
                    telemetry.addData("IMU difference", "%.1f deg", Math.toDegrees(diff));
                    telemetry.addLine("G2 A shooter | B intake2 | Y reverse intake2");
                    telemetry.update(); lastTelemetry = now;
                }
                idle();
            }
        } finally {
            safeStop(fl); safeStop(fr); safeStop(bl); safeStop(br);
            safeStop(intake); safeStop(intake2);
            if (pollen != null) pollen.off();
        }
    }

    private void initHardware() {
        fl = driveMotor("frontLeft", false); fr = driveMotor("frontRight", true);
        bl = driveMotor("backLeft", false); br = driveMotor("backRight", true);
        intake = hardwareMap.get(DcMotorEx.class, "intake");
        intake2 = hardwareMap.get(DcMotorEx.class, "intake2");
        setupIntake(intake, false);
        setupIntake(intake2, true);
        intake2.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        prefs = hardwareMap.appContext.getSharedPreferences("biobuzz_single_shooter_v1", Context.MODE_PRIVATE);
        // Configure the former nectar motor as pollenOuttake, on its old port.
        // Preserve its physical reverse direction. No second shooter is mapped.
        pollen = new Launcher("Pollen shooter", "pollenOuttake", "pollenGate", true);
        if (pollen.gate == null) telemetry.addLine("No pollenGate configured; shooter has no feed interlock.");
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

    // Gamepad 2: A toggles once per press; start in OFF state.
    private static final class Command {
        final int rpm = SHOOTER_RPM;
        boolean enabled, aOld;
        void sync(boolean a) { enabled = false; aOld = a; }
        void update(boolean a) {
            if (a && !aOld) enabled = !enabled;
            aOld = a;
        }
        int target() { return enabled ? rpm : 0; }
    }

    // B toggles run/stop. Y changes the selected direction, even while OFF.
    // The configured REVERSE motor direction is the normal intake direction.
    // Negative power reverses that direction without changing SDK configuration.
    private static final class IntakeCommand {
        private static final long REVERSAL_PAUSE_NS = 250_000_000L;
        boolean enabled, reversed, bOld, yOld;
        long pauseUntil;

        void sync(boolean b, boolean y) {
            enabled = false;
            reversed = false;
            bOld = b;
            yOld = y;
            pauseUntil = 0;
        }

        void update(boolean b, boolean y, long now) {
            if (b && !bOld) enabled = !enabled;
            if (y && !yOld) {
                reversed = !reversed;
                // Stop briefly before applying opposite full power. Also covers
                // a reversal selected just after stopping the motor.
                pauseUntil = now + REVERSAL_PAUSE_NS;
            }
            bOld = b;
            yOld = y;
        }

        double power(long now) {
            if (!enabled || now < pauseUntil) return 0.0;
            return reversed ? -1.0 : 1.0;
        }

        String status(long now) {
            String direction = reversed ? "REVERSED" : "NORMAL";
            return (!enabled ? "OFF" : now < pauseUntil ? "REVERSING (PAUSE)" : "ON (100%)")
                    + " | " + direction;
        }
    }

    private void syncCommands() {
        pc.sync(gamepad2.a);
        secondaryIntake.sync(gamepad2.b, gamepad2.y);
    }

    private void handleCommands(long now) {
        pc.update(gamepad2.a);
        if (batteryFault || pollen.fault != null) pc.enabled = false;
        // Shooter faults do not silently disable or toggle the separate intake.
        secondaryIntake.update(gamepad2.b, gamepad2.y, now);
    }

    // Online identification: dx = dt/.05 * (-a*x + b*u - c).
    // x = RPM/6000, u = estimated motor voltage/12. RLS uses midpoint x.
    // a,b,c represent drag, motor response, and constant friction respectively.
    private static final class Model {
        private static final double H = .05;
        final double[] theta = {.143, .132, .004};
        final double[][] cov = new double[3][3];
        final double[] phi = new double[3], q = new double[3];
        int samples, transientSamples;
        double minX, maxX, minU, maxU, mse;
        boolean learned, loaded;
        double kp = .85, ki = 2.0, kv = 1.08, ks = .03;
        Model() { resetLearning(); }
        void resetLearning() {
            samples = transientSamples = 0;
            minX = minU = Double.POSITIVE_INFINITY;
            maxX = maxU = Double.NEGATIVE_INFINITY; mse = 0;
            learned = false;
            for (int i = 0; i < 3; i++) for (int j = 0; j < 3; j++) cov[i][j] = i == j ? 100 : 0;
        }
        static boolean plausible(double a, double b, double c) {
            return valid(a) && valid(b) && valid(c) && a >= .025 && a <= .60
                    && b >= .025 && b <= .65 && c >= -.02 && c <= .10
                    && a / b >= .45 && a / b <= 1.75 && c / b >= -.08 && c / b <= .25;
        }
        void observe(double oldX, double x, double u, double dt) {
            if (dt < .025 || dt > .15 || oldX < .025 || x < .025 || u < .08) return;
            double h = dt / H;
            phi[0] = -h * (oldX + x) * .5; phi[1] = h * u; phi[2] = -h;
            double y = x - oldX, prediction = 0;
            for (int i = 0; i < 3; i++) prediction += phi[i] * theta[i];
            double error = y - prediction;
            // Reject large disturbances and corrupted encoder samples.
            if (Math.abs(error) > .12) return;
            double denominator = 1.0;
            for (int i = 0; i < 3; i++) {
                q[i] = 0;
                for (int j = 0; j < 3; j++) q[i] += cov[i][j] * phi[j];
                denominator += phi[i] * q[i];
            }
            if (!valid(denominator) || denominator <= 0) return;
            for (int i = 0; i < 3; i++) theta[i] += q[i] * error / denominator;
            for (int i = 0; i < 3; i++) for (int j = 0; j < 3; j++)
                cov[i][j] -= q[i] * q[j] / denominator;
            if (!valid(theta[0]) || !valid(theta[1]) || !valid(theta[2])) {
                theta[0] = .143; theta[1] = .132; theta[2] = .004; resetLearning(); return;
            }
            samples++;
            if (Math.abs(y) > .012) transientSamples++;
            minX = Math.min(minX, x); maxX = Math.max(maxX, x);
            minU = Math.min(minU, u); maxU = Math.max(maxU, u);
            mse = samples == 1 ? error * error : .97 * mse + .03 * error * error;
            learned = samples >= 35 && transientSamples >= 12 && maxX - minX >= .18
                    && maxU - minU >= .15 && cov[0][0] < 20 && cov[1][1] < 20
                    && cov[2][2] < 20 && mse < .0016
                    && plausible(theta[0], theta[1], theta[2]);
        }
        // First-order plant has a natural PI tuning; D=0 avoids encoder noise.
        // Install bounded model-based gains only between shooter runs.
        void applyModel(double alpha) {
            double a = theta[0], b = theta[1], c = theta[2];
            if (!plausible(a,b,c)) return;
            double tau = H / a;
            double response = Math.max(.30, .7 * tau);
            double p = clamp(H / (b * response), .20, 1.50);
            double i = clamp(p / Math.min(tau, 4 * response), .25, 4.0);
            kp += alpha * (p - kp); ki += alpha * (i - ki);
            kv += alpha * (clamp(a / b, .55, 1.6) - kv);
            ks += alpha * (clamp(c / b, 0, .18) - ks);
        }
    }

    private final class Launcher {
        final String label;
        DcMotorEx motor;
        ServoImplEx gate;
        final Model model = new Model();
        String fault, key;
        int faultTarget;
        double faultRpm = Double.NaN, faultVolts = Double.NaN, faultDuty = Double.NaN;
        double rawRpm = Double.NaN, filteredRpm = Double.NaN;
        double integral, duty, oldX, oldV, referenceRpm;
        boolean wasRunning;
        int target;
        long sampleTime, readySince, learnAfter, stallSince, reverseSince;
        boolean gateOpen, ready, previousLearn, allowFeed;
        Launcher(String label, String motorName, String gateName, boolean reverse) {
            this.label = label;
            try {
                motor = hardwareMap.get(DcMotorEx.class, motorName);
                setupMotor(motor, reverse, false);
                gate = hardwareMap.tryGet(ServoImplEx.class, gateName);
                if (gate != null) {
                    gateOpen = true; // Force a close attempt if initialization fails.
                    gate.setPwmRange(new PwmControl.PwmRange(500,2500));
                    gate.setPosition(GATE_CLOSED);
                    gateOpen = false;
                }
                key = motorName + ":" + motor.getConnectionInfo() + ":" + reverse;
                loadModel();
            } catch (RuntimeException e) { fail("Init: " + e.getMessage()); }
        }
        void update(int rpm, boolean feed, double volts, long now) {
            if (fault != null || motor == null) return;
            try {
                if (rpm <= 0) { off(); return; }
                if (!valid(volts) || volts < MIN_V || volts > MAX_V) { fail("Battery invalid"); return; }
                rpm = Math.min(MAX_RPM, rpm);
                if (rpm != target || feed != allowFeed) {
                    setGate(false, now); readySince = 0; ready = false;
                    // Preserve integral across live speed changes; OFF resets it.
                    target = rpm; allowFeed = feed;
                }
                if (sampleTime != 0 && now - sampleTime < SAMPLE_NS) return;
                boolean first = sampleTime == 0;
                double dt = first ? .04 : (now - sampleTime) * 1e-9;
                if (dt > .25) { fail("Control loop stalled"); return; }
                rawRpm = motor.getVelocity() * 60.0 / TICKS_PER_REV;
                if (!valid(rawRpm) || Math.abs(rawRpm) > 6300) { fail("Encoder/overspeed"); return; }
                double x = rawRpm / MAX_RPM;
                if (!first && previousLearn && !gateOpen && now >= learnAfter) {
                    model.observe(oldX, x, duty * (oldV + volts) / (2 * REF_V), dt);
                }
                // Keep gains constant during a firing run. Learn in the background,
                // then apply accepted model coefficients when the launcher is OFF.
                if (first) {
                    referenceRpm = clamp(rawRpm, 0, target);
                    integral = 0;
                    wasRunning = true;
                }
                double delta = target - referenceRpm;
                referenceRpm += clamp(delta, -SPINDOWN_RPM_PER_SEC * dt,
                        SPINUP_RPM_PER_SEC * dt);
                filteredRpm = first ? rawRpm : filteredRpm + dt / (.025 + dt) * (rawRpm - filteredRpm);
                double error = (referenceRpm - filteredRpm) / MAX_RPM;
                double ff = model.ks + model.kv * referenceRpm / MAX_RPM;
                // Cap estimated applied voltage at the motor's nominal 12 V.
                double limit = Math.min(volts, REF_V) / REF_V;
                double unsat = ff + model.kp * error + integral;
                // Hold integration during reference ramps, then integrate slowly
                // far from target and normally near target. Prevents startup windup.
                if (Math.abs(referenceRpm - target) < 1.0
                        && !((unsat >= limit && error > 0) || (unsat <= 0 && error < 0))) {
                    double iScale = Math.abs(error) > .05 ? .15 : 1.0;
                    integral = clamp(integral + model.ki * iScale * error * dt, -.35, .35);
                }
                double u = clamp(ff + model.kp * error + integral, 0, limit);
                duty = clamp(u * REF_V / volts, 0, 1);
                motor.setPower(duty);
                if (duty >= .45 && target >= 1000 && Math.abs(rawRpm) < 100) {
                    if (stallSince == 0) stallSince = now;
                    if (now - stallSince > 1_000_000_000L) { fail("Stall/encoder disconnected"); return; }
                } else stallSince = 0;
                if (rawRpm < -150) {
                    if (reverseSince == 0) reverseSince = now;
                    if (now - reverseSince > 250_000_000L) { fail("Wrong encoder direction"); return; }
                } else reverseSince = 0;
                boolean inBand = target >= 500 && Math.abs(referenceRpm - target) < 1.0
                        && Math.abs(rawRpm - target) <= READY_RPM
                        && Math.abs(filteredRpm - target) <= READY_RPM;
                if (inBand) { if (readySince == 0) readySince = now; ready = now - readySince >= READY_NS; }
                else { readySince = 0; ready = false; }
                setGate(feed && ready, now);
                previousLearn = !gateOpen && now >= learnAfter;
                oldX = x; oldV = volts; sampleTime = now;
            } catch (RuntimeException e) { fail(String.valueOf(e.getMessage())); }
        }
        void setGate(boolean open, long now) {
            if (gate == null || gateOpen == open) return;
            gate.setPosition(open ? GATE_OPEN : GATE_CLOSED);
            gateOpen = open; learnAfter = now + LEARN_COOLDOWN_NS;
        }
        void off() {
            if (gate != null && (gateOpen || fault != null)) {
                try { gate.setPosition(GATE_CLOSED); gateOpen = false; learnAfter = System.nanoTime() + LEARN_COOLDOWN_NS; }
                catch (RuntimeException e) { if (fault == null) fault = "Gate close failed"; }
            }
            if (motor != null) {
                try { motor.setPower(0); }
                catch (RuntimeException e) { if (fault == null) fault = "Motor stop failed"; }
            }
            // Commit a physically plausible, confident model only between runs.
            // A launcher fault prevents installing new coefficients.
            if (wasRunning && fault == null && model.learned) {
                model.applyModel(1.0);
                saveModel();
            }
            wasRunning = false;
            target = 0; referenceRpm = 0; duty = integral = 0; ready = false;
            readySince = sampleTime = stallSince = reverseSince = 0;
            rawRpm = filteredRpm = Double.NaN; previousLearn = false;
        }
        void fail(String why) {
            if (fault == null) {
                fault = why; faultTarget = target; faultRpm = rawRpm;
                faultVolts = battery; faultDuty = duty;
            }
            off();
        }
        void loadModel() {
            if (key == null) return;
            try {
                String[] v = prefs.getString(key, "").split(",");
                if (v.length != 3) return;
                double a = Double.parseDouble(v[0]), b = Double.parseDouble(v[1]), c = Double.parseDouble(v[2]);
                if (!Model.plausible(a,b,c)) return;
                model.theta[0] = a; model.theta[1] = b; model.theta[2] = c;
                model.loaded = true; model.applyModel(1.0);
            } catch (RuntimeException ignored) { }
        }
        boolean saveModel() {
            if (fault != null || !model.learned || key == null) return false;
            try {
                prefs.edit().putString(key, model.theta[0] + "," + model.theta[1] + "," + model.theta[2]).apply();
                return true;
            } catch (RuntimeException e) { return false; }
        }
        void show(Command cmd) {
            telemetry.addData(label, "%s | selected %d | target %d | actual %.0f RPM",
                    fault != null ? "FAULT: " + fault : target == 0 ? "OFF" : ready ? "READY" : "SPINNING",
                    cmd.rpm, target, rawRpm);
            if (fault != null) telemetry.addData(label + " fault snapshot",
                    "target %d | RPM %.0f | %.2f V | duty %.2f", faultTarget, faultRpm, faultVolts, faultDuty);
            telemetry.addData(label + " ramp reference", "%.0f RPM", referenceRpm);
            telemetry.addData(label + " power/gate", "%.0f%% | %s", duty * 100,
                    gate == null ? "MISSING" : gateOpen ? "OPEN" : "CLOSED");
            telemetry.addData(label + " PI/F", "P %.3f I %.3f D 0 kV %.3f kS %.3f",
                    model.kp, model.ki, model.kv, model.ks);
            telemetry.addData(label + " model", "%s | %d samples | %d transient",
                    model.learned ? "ADAPTIVE" : model.loaded ? "SAVED" : "BASELINE", model.samples, model.transientSamples);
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
