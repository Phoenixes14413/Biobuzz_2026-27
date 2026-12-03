package org.firstinspires.ftc.teamcode;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.PwmControl;
import com.qualcomm.robotcore.hardware.ServoImplEx;
import com.qualcomm.robotcore.hardware.VoltageSensor;

/** Uses the unchanged, physically verified V3 BioBuzzTimedMotion drivetrain. */
@Autonomous(name = "Biobuzz Timed Auton", group = "Auton")
public class BiobuzzTimedAuton extends LinearOpMode {
    // Measured at the timed tester's nominal 50% power, voltage compensated.
    private static final double FORWARD_IPS = 26.5;
    private static final double STRAFE_IPS = 22.5;
    private static final double SETTLE_SECONDS = 0.25;

    // Updated shooter target; retain the original hub PIDF.
    private static final int SHOOTER_RPM = 3500;
    private static final double SHOOTER_TICKS_PER_REV = 28.0;
    private static final double SHOOTER_READY_RPM = 100.0;
    private static final long READY_NS = 150_000_000L;
    private static final double INTAKE_POWER = -1.0;
    private static final double INTAKE2_POWER = 1.0;
    private static final double GATE_CLOSED = 150.0 / 300.0;
    private static final double GATE_OPEN = 90.0 / 300.0;

    private BioBuzzTimedMotion drive;
    private DcMotorEx shooter, intake, intake2;
    private ServoImplEx gate;
    private long readySince, stallSince;
    private boolean gateOpen;

    @Override public void runOpMode() {
        try {
            initHardware();
            telemetry.addLine("Shooter 1.5 s -> both intakes 10 s -> forward 20 in -> right 60 in");
            telemetry.addData("Shooter target RPM", SHOOTER_RPM);
            telemetry.addData("Forward seconds", 20.0 / FORWARD_IPS);
            telemetry.addData("Right seconds", 60.0 / STRAFE_IPS);
            if (gate == null) telemetry.addLine("WARNING: no pollenGate configured");
            telemetry.update();
            waitForStart();
            if (!opModeIsActive()) return;
            boolean ok = runPath();
            telemetry.addData("Autonomous", ok ? "Complete" : "Aborted: " + drive.status());
        } catch (RuntimeException e) {
            telemetry.addData("Autonomous fault", String.valueOf(e.getMessage()));
        } finally {
            stopEverything();
            telemetry.update();
        }
    }

    private boolean runPath() {
        // Start shooter, then wait 1.5 seconds before enabling intakes.
        shooter.setVelocity(SHOOTER_RPM * SHOOTER_TICKS_PER_REV / 60.0);
        if (!waitWithShooter(1.5, "Shooter spin-up")) return false;

        // Both intakes run concurrently, shooter stays on throughout.
        intake.setPower(INTAKE_POWER);
        intake2.setPower(INTAKE2_POWER);
        if (!waitWithShooter(10.0, "Feeding with both intakes")) return false;
        stopMechanisms();

        // Distance conversion only; movement uses the exact calibration engine.
        telemetry.addLine("Driving forward 20 inches"); telemetry.update();
        if (!drive.forward(20.0 / FORWARD_IPS)) return false;
        if (!waitStopped(SETTLE_SECONDS)) return false;
        telemetry.addLine("Strafing right 60 inches"); telemetry.update();
        return drive.strafeRight(60.0 / STRAFE_IPS);
    }

    private void initHardware() {
        drive = new BioBuzzTimedMotion(this);
        intake = hardwareMap.get(DcMotorEx.class, "intake");
        intake2 = hardwareMap.get(DcMotorEx.class, "intake2");
        setupIntake(intake, false);
        setupIntake(intake2, true);
        intake2.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);

        gate = hardwareMap.tryGet(ServoImplEx.class, "pollenGate");
        if (gate != null) {
            gate.setPwmRange(new PwmControl.PwmRange(500, 2500));
            gate.setPosition(GATE_CLOSED);
        }
        shooter = hardwareMap.get(DcMotorEx.class, "pollenOuttake");
        shooter.setPower(0);
        shooter.setDirection(DcMotor.Direction.REVERSE);
        shooter.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);
        shooter.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
        shooter.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        shooter.setVelocityPIDFCoefficients(2.0, 0.5, 0.0, 32767.0 / 2500.0);
    }

    private static void setupIntake(DcMotor motor, boolean reverse) {
        motor.setPower(0);
        motor.setDirection(reverse ? DcMotor.Direction.REVERSE : DcMotor.Direction.FORWARD);
        motor.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
    }

    private boolean waitWithShooter(double seconds, String step) {
        long start = System.nanoTime(), lastTelemetry = 0;
        while (opModeIsActive() && (System.nanoTime() - start) < seconds * 1e9) {
            long now = System.nanoTime();
            double rpm = shooter.getVelocity() * 60.0 / SHOOTER_TICKS_PER_REV;
            double volts = batteryVoltage();
            if (!Double.isFinite(volts) || volts < 9 || volts > 15)
                throw new IllegalStateException("Battery voltage out of range");
            if (!Double.isFinite(rpm) || rpm < -150 || rpm > 6300)
                throw new IllegalStateException("Shooter encoder or speed fault");
            if (rpm < 100) {
                if (stallSince == 0) stallSince = now;
                if (now - stallSince > 1_000_000_000L)
                    throw new IllegalStateException("Shooter stalled");
            } else stallSince = 0;

            if (Math.abs(rpm - SHOOTER_RPM) <= SHOOTER_READY_RPM) {
                if (readySince == 0) readySince = now;
            } else readySince = 0;
            setGate(readySince != 0 && now - readySince >= READY_NS);
            if (now - lastTelemetry >= 100_000_000L) {
                telemetry.addData("Step", step);
                telemetry.addData("Time", "%.1f / %.1f s", (now - start) / 1e9, seconds);
                telemetry.addData("Shooter", "%.0f / %d RPM", rpm, SHOOTER_RPM);
                telemetry.addData("Gate", gate == null ? "Not configured" : gateOpen ? "Open" : "Closed");
                telemetry.update();
                lastTelemetry = now;
            }
            sleep(10);
        }
        return opModeIsActive();
    }

    private boolean waitStopped(double seconds) {
        long start = System.nanoTime();
        while (opModeIsActive() && System.nanoTime() - start < seconds * 1e9) sleep(10);
        return opModeIsActive();
    }

    private double batteryVoltage() {
        double result = Double.POSITIVE_INFINITY;
        for (VoltageSensor sensor : hardwareMap.voltageSensor) {
            double v = sensor.getVoltage();
            if (Double.isFinite(v) && v > 0) result = Math.min(result, v);
        }
        return result;
    }

    private void setGate(boolean open) {
        if (gate != null && gateOpen != open) gate.setPosition(open ? GATE_OPEN : GATE_CLOSED);
        gateOpen = open && gate != null;
    }

    private void stopMechanisms() {
        // Stop each mechanism independently, even if another hardware call fails.
        safeStop(intake);
        safeStop(intake2);
        if (gate != null) try { gate.setPosition(GATE_CLOSED); } catch (RuntimeException ignored) { }
        gateOpen = false;
        safeStop(shooter);
        readySince = stallSince = 0;
    }

    private void stopEverything() {
        try { if (drive != null) drive.stop(); }
        finally { stopMechanisms(); }
    }

    private static void safeStop(DcMotor motor) {
        if (motor != null) try { motor.setPower(0); } catch (RuntimeException ignored) { }
    }
}
