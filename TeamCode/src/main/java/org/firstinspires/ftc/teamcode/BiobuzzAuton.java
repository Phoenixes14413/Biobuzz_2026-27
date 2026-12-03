package org.firstinspires.ftc.teamcode;

import com.qualcomm.hardware.rev.RevHubOrientationOnRobot;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.IMU;
import com.qualcomm.robotcore.hardware.PIDFCoefficients;
import com.qualcomm.robotcore.hardware.PwmControl;
import com.qualcomm.robotcore.hardware.ServoImplEx;
import com.qualcomm.robotcore.hardware.VoltageSensor;
import com.qualcomm.robotcore.util.ElapsedTime;
import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;

/**
 * Time-based autonomous. Same motors / directions as BiobuzzTeleop5.
 *
 * Edit the PATH in runPath() below. Commands (run in order, top to bottom):
 *   forward(inches)      backward(inches)
 *   strafeLeft(inches)   strafeRight(inches)
 *   outtakeOn()   outtakeOff()
 *   intakeOn()    intakeOff()
 *   intake2On()   intake2Off()
 *   addWait(seconds)
 *
 * On/off commands do NOT wait: the mechanism keeps running during the
 * following moves / waits until you turn it off. Use addWait(seconds) to
 * give it time. Everything is stopped automatically when the path ends.
 *
 * The outtake gate only opens when the shooter is at speed (same as teleop),
 * so outtakeOn() then addWait(...) gives it time to spin up and shoot.
 *
 * While driving, the IMU holds the heading the robot had at START, so
 * strafing doesn't turn the robot.
 */
@Autonomous(name = "BiobuzzAuton", group = "Auton")
public class BiobuzzAuton extends LinearOpMode {

    // ========================= PATH =========================
    private void runPath() {
        outtakeOn();
        addWait(1);

        intake2On();
        intakeOn();
        addWait(6);

        intake2Off();
        intakeOff();
        outtakeOff();

        backward(12);
        strafeLeft(20);
    }

    // ===================== CALIBRATION ======================
    // Paste the values from "Auton Drive Calibration" here (inches per second).
    static final double FORWARD_IN_PER_SEC = 26.64;
    static final double BACKWARD_IN_PER_SEC = 26.64;
    static final double STRAFE_LEFT_IN_PER_SEC = 22.0;
    static final double STRAFE_RIGHT_IN_PER_SEC = 22.0;

    /** Drive power used by both the calibration test and the auton. If you change it, re-calibrate. */
    public static final double DRIVE_POWER = 0.5;
    /** Power is scaled by REFERENCE_VOLTAGE / battery so speed stays the same as the battery drains. */
    static final double REFERENCE_VOLTAGE = 12.0;
    /** Pause after each drive move so the robot stops fully before the next command. */
    static final double SETTLE_SECONDS = 0.25;

    // ==================== HEADING HOLD ======================
    /** How hard to correct heading: turn power per degree of error. */
    static final double HEADING_KP = 0.02;
    /** Max turn power used for correction. */
    static final double HEADING_MAX_TURN = 0.3;
    /**
     * If the robot spins MORE (or spins in circles) when strafing, change this to -1.
     * If the IMU error ever goes past 45 degrees, correction turns itself off for safety.
     */
    static final double HEADING_SIGN = 1.0;

    // ===================== MECHANISMS =======================
    static final int SHOOTER_RPM = 3500;
    // Shooter velocity PIDF (runs on the hub). F = 32767 / real max ticks/s.
    // A loaded 6000 RPM motor really tops out nearer 5400 RPM (2500 ticks/s), so F is
    // based on that; a stronger P and I pull it up to target and recover faster after a shot.
    static final double SHOOTER_F = 32767.0 / 2500.0;   // ~13.1
    static final double SHOOTER_P = 2.0;
    static final double SHOOTER_I = 0.5;
    static final double SHOOTER_D = 0.0;
    // Gate opens only after RPM is within this of target for SHOOTER_READY_SECONDS,
    // and closes again as soon as it leaves the band (same interlock as teleop),
    // so every ball is fired at full speed.
    static final double SHOOTER_READY_RPM = 100.0;
    static final double SHOOTER_READY_SECONDS = 0.15;
    static final double GATE_CLOSED = 150.0 / 300.0;
    static final double GATE_OPEN = 90.0 / 300.0;
    static final double TICKS_PER_REV = 28.0;
    // Flip the sign if a mechanism spins the wrong way.
    static final double INTAKE_POWER = -1.0;
    static final double INTAKE2_POWER = 1.0;        // +1 = teleop "NORMAL" direction

    private DcMotor fl, fr, bl, br;
    private DcMotorEx intake, intake2, shooter;
    private ServoImplEx gate;
    private HeadingSensor imu;
    private boolean shooterOn, gateOpen;
    private final ElapsedTime inBandTimer = new ElapsedTime();
    private boolean inBand;
    private double minShotRpm = Double.NaN; // lowest RPM seen while the gate was open
    private String currentStep = "";

    @Override public void runOpMode() {
        initHardware();
        telemetry.addLine("BiobuzzAuton ready.");
        telemetry.addData("Battery", "%.2f V", readBattery(hardwareMap));
        telemetry.addData("IMU", imu.status());
        PIDFCoefficients pidf = shooter.getPIDFCoefficients(DcMotor.RunMode.RUN_USING_ENCODER);
        telemetry.addData("Shooter PIDF (on hub)", "P %.3f I %.3f D %.3f F %.3f | target %d RPM",
                pidf.p, pidf.i, pidf.d, pidf.f, SHOOTER_RPM);
        if (gate == null) telemetry.addLine("WARNING: no pollenGate configured.");
        telemetry.update();
        waitForStart();
        if (isStopRequested()) return;
        imu.reset(); // the heading at START is the heading we hold
        try {
            runPath();
        } finally {
            stopEverything();
        }
    }

    // ===================== PATH COMMANDS ====================
    public void forward(double inches)     { move("Forward", inches, FORWARD_IN_PER_SEC, 1, 0); }
    public void backward(double inches)    { move("Backward", inches, BACKWARD_IN_PER_SEC, -1, 0); }
    public void strafeLeft(double inches)  { move("Strafe left", inches, STRAFE_LEFT_IN_PER_SEC, 0, -1); }
    public void strafeRight(double inches) { move("Strafe right", inches, STRAFE_RIGHT_IN_PER_SEC, 0, 1); }

    public void intakeOn()   { intake.setPower(INTAKE_POWER); }
    public void intakeOff()  { intake.setPower(0); }
    public void intake2On()  { intake2.setPower(INTAKE2_POWER); }
    public void intake2Off() { intake2.setPower(0); }

    /** Starts the shooter. The gate opens by itself once it reaches SHOOTER_RPM. */
    public void outtakeOn() {
        shooterOn = true;
        inBand = false;
        shooter.setVelocity(SHOOTER_RPM * TICKS_PER_REV / 60.0);
    }

    /** Closes the gate and stops the shooter. */
    public void outtakeOff() {
        shooterOn = false;
        setGate(false);
        shooter.setPower(0);
    }

    /** Waits, while keeping any mechanisms that are on running. */
    public void addWait(double seconds) {
        currentStep = String.format("Wait %.1f s", seconds);
        ElapsedTime timer = new ElapsedTime();
        while (opModeIsActive() && timer.seconds() < seconds) {
            updateMechanisms();
            showStatus(String.format("%.1f / %.1f s", timer.seconds(), seconds), 0);
        }
    }

    // ======================== HELPERS =======================
    private void move(String label, double inches, double inchesPerSec, double forward, double right) {
        if (!opModeIsActive() || inches <= 0) return;
        currentStep = String.format("%s %.1f in", label, inches);
        double seconds = inches / inchesPerSec;
        ElapsedTime timer = new ElapsedTime();
        while (opModeIsActive() && timer.seconds() < seconds) {
            double power = compensatedPower(readBattery(hardwareMap));
            double turn = imu.correction(0);
            setDrive(fl, fr, bl, br, forward * power, right * power, turn);
            updateMechanisms();
            showStatus(String.format("%.2f / %.2f s", timer.seconds(), seconds), turn);
        }
        stopAll(fl, fr, bl, br);
        // Settle, but keep shooter/intakes running.
        ElapsedTime settle = new ElapsedTime();
        while (opModeIsActive() && settle.seconds() < SETTLE_SECONDS) updateMechanisms();
    }

    /** Opens the gate only when the shooter has been at speed for a moment; closes it as soon as it isn't. */
    private void updateMechanisms() {
        if (!shooterOn) return;
        double rpm = shooterRpm();
        boolean nowInBand = Math.abs(rpm - SHOOTER_RPM) <= SHOOTER_READY_RPM;
        if (nowInBand && !inBand) inBandTimer.reset();
        inBand = nowInBand;
        setGate(inBand && inBandTimer.seconds() >= SHOOTER_READY_SECONDS);
        if (gateOpen && (Double.isNaN(minShotRpm) || rpm < minShotRpm)) minShotRpm = rpm;
    }

    private void setGate(boolean open) {
        gateOpen = open;
        if (gate != null) gate.setPosition(open ? GATE_OPEN : GATE_CLOSED);
    }

    private void showStatus(String progress, double turn) {
        telemetry.addData("Step", "%s (%s)", currentStep, progress);
        telemetry.addData("Shooter", shooterOn
                ? String.format("%s | %.0f / %d RPM", gateOpen ? "GATE OPEN" : "SPINNING UP", shooterRpm(), SHOOTER_RPM)
                : "OFF");
        telemetry.addData("Lowest RPM with gate open", "%.0f", minShotRpm);
        telemetry.addData("Intake / Intake2", "%s / %s",
                intake.getPower() != 0 ? "ON" : "OFF", intake2.getPower() != 0 ? "ON" : "OFF");
        telemetry.addData("Heading", "%.1f deg | correction %.2f | %s", imu.headingDeg(), turn, imu.status());
        telemetry.update();
    }

    private double shooterRpm() {
        return shooter.getVelocity() * 60.0 / TICKS_PER_REV;
    }

    private void initHardware() {
        fl = driveMotor(hardwareMap, "frontLeft", false);
        fr = driveMotor(hardwareMap, "frontRight", true);
        bl = driveMotor(hardwareMap, "backLeft", false);
        br = driveMotor(hardwareMap, "backRight", true);

        intake = hardwareMap.get(DcMotorEx.class, "intake");
        intake2 = hardwareMap.get(DcMotorEx.class, "intake2");
        setupIntake(intake, false);
        setupIntake(intake2, true);
        intake2.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);

        // Shooter: same motor + direction as teleop, using the hub's built-in
        // velocity PIDF (see SHOOTER_P/I/D/F above).
        shooter = hardwareMap.get(DcMotorEx.class, "pollenOuttake");
        shooter.setPower(0);
        shooter.setDirection(DcMotor.Direction.REVERSE);
        shooter.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);
        shooter.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
        shooter.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        shooter.setVelocityPIDFCoefficients(SHOOTER_P, SHOOTER_I, SHOOTER_D, SHOOTER_F);

        gate = hardwareMap.tryGet(ServoImplEx.class, "pollenGate");
        if (gate != null) {
            gate.setPwmRange(new PwmControl.PwmRange(500, 2500));
            gate.setPosition(GATE_CLOSED);
        }

        imu = new HeadingSensor(hardwareMap);
    }

    private void stopEverything() {
        stopAll(fl, fr, bl, br);
        safeStop(intake); safeStop(intake2); safeStop(shooter);
        if (gate != null) try { gate.setPosition(GATE_CLOSED); } catch (RuntimeException ignored) { }
    }

    private static void setupIntake(DcMotor m, boolean reverse) {
        m.setPower(0);
        m.setDirection(reverse ? DcMotor.Direction.REVERSE : DcMotor.Direction.FORWARD);
        m.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
    }

    // ---- Shared with AutonDriveCalibration so both drive exactly the same way ----

    /** Same two IMUs and orientations as BiobuzzTeleop5. Uses "imu", falls back to "imu2". */
    static final class HeadingSensor {
        private final IMU imu1, imu2;
        private boolean disabled;

        HeadingSensor(HardwareMap hw) {
            imu1 = init(hw, "imu", RevHubOrientationOnRobot.LogoFacingDirection.RIGHT,
                    RevHubOrientationOnRobot.UsbFacingDirection.UP);
            imu2 = init(hw, "imu2", RevHubOrientationOnRobot.LogoFacingDirection.LEFT,
                    RevHubOrientationOnRobot.UsbFacingDirection.DOWN);
        }

        private static IMU init(HardwareMap hw, String name, RevHubOrientationOnRobot.LogoFacingDirection logo,
                                RevHubOrientationOnRobot.UsbFacingDirection usb) {
            try {
                IMU sensor = hw.get(IMU.class, name);
                return sensor.initialize(new IMU.Parameters(new RevHubOrientationOnRobot(logo, usb))) ? sensor : null;
            } catch (RuntimeException e) { return null; }
        }

        void reset() {
            disabled = false;
            for (IMU s : new IMU[]{imu1, imu2}) {
                if (s != null) try { s.resetYaw(); } catch (RuntimeException ignored) { }
            }
        }

        double headingDeg() {
            double h = read(imu1);
            return Double.isNaN(h) ? read(imu2) : h;
        }

        private static double read(IMU s) {
            if (s == null) return Double.NaN;
            try { return s.getRobotYawPitchRollAngles().getYaw(AngleUnit.DEGREES); }
            catch (RuntimeException e) { return Double.NaN; }
        }

        /** Turn power that steers the robot back to targetDeg. 0 if no IMU. */
        double correction(double targetDeg) {
            double h = headingDeg();
            if (disabled || Double.isNaN(h)) return 0;
            double error = targetDeg - h;
            while (error > 180) error -= 360;
            while (error < -180) error += 360;
            if (Math.abs(error) > 45) { disabled = true; return 0; } // probably wrong HEADING_SIGN
            double turn = HEADING_SIGN * HEADING_KP * error;
            return Math.max(-HEADING_MAX_TURN, Math.min(HEADING_MAX_TURN, turn));
        }

        String status() {
            if (imu1 == null && imu2 == null) return "NO IMU - heading hold off";
            if (disabled) return "HOLD OFF (error > 45 deg, flip HEADING_SIGN?)";
            return imu1 != null ? "imu" : "imu2";
        }
    }

    static DcMotor driveMotor(HardwareMap hw, String name, boolean reverse) {
        DcMotor m = hw.get(DcMotor.class, name);
        m.setPower(0);
        m.setDirection(reverse ? DcMotor.Direction.REVERSE : DcMotor.Direction.FORWARD);
        m.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        m.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        return m;
    }

    /**
     * forward: +1 = robot forward, right: +1 = strafe right, turn: heading correction.
     * Matches BiobuzzTeleop5: pushing the stick up/right gives drive(-f, -s, ...),
     * so robot-forward / robot-right are negative in the teleop's drive() math.
     */
    static void setDrive(DcMotor fl, DcMotor fr, DcMotor bl, DcMotor br,
                         double forward, double right, double turn) {
        double f = -forward, s = -right, t = turn;
        double a = f + s + t, b = f - s - t, c = f - s + t, d = f + s - t;
        double n = Math.max(1, Math.max(Math.max(Math.abs(a), Math.abs(b)), Math.max(Math.abs(c), Math.abs(d))));
        fl.setPower(a / n); fr.setPower(b / n); bl.setPower(c / n); br.setPower(d / n);
    }

    static void stopAll(DcMotor... motors) {
        for (DcMotor m : motors) safeStop(m);
    }

    static void safeStop(DcMotor m) {
        if (m != null) try { m.setPower(0); } catch (RuntimeException ignored) { }
    }

    static double compensatedPower(double volts) {
        if (Double.isNaN(volts) || volts < 8) return DRIVE_POWER;
        return Math.min(1.0, DRIVE_POWER * REFERENCE_VOLTAGE / volts);
    }

    static double readBattery(HardwareMap hw) {
        double result = Double.POSITIVE_INFINITY;
        for (VoltageSensor sensor : hw.voltageSensor) {
            try {
                double v = sensor.getVoltage();
                if (v > 0 && !Double.isInfinite(v) && !Double.isNaN(v)) result = Math.min(result, v);
            } catch (RuntimeException ignored) { }
        }
        return Double.isInfinite(result) ? Double.NaN : result;
    }
}
