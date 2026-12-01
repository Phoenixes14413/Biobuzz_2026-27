package org.firstinspires.ftc.teamcode;

import com.qualcomm.hardware.rev.RevHubOrientationOnRobot;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.IMU;
import com.qualcomm.robotcore.hardware.ServoImplEx;
import com.qualcomm.robotcore.hardware.PwmControl;

import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;

@TeleOp(name = "Biobuzz Teleop 4", group = "Linear Opmode")
public class BiobuzzTeleop4 extends LinearOpMode {

    // ============================================================
    // HARDWARE
    // ============================================================

    private DcMotor frontLeft;
    private DcMotor frontRight;
    private DcMotor backLeft;
    private DcMotor backRight;

    private DcMotorEx intakeMotor;
    private DcMotorEx intake2Motor;

    private IMU controlImu;
    private IMU expansionImu;

    private Launcher pollen;
    private Launcher nectar;

    // ============================================================
    // DRIVE CONFIGURATION
    // ============================================================

    private static final double FIELD_STRAFE_POLARITY = -1.0;
    private static final double ROBOT_FORWARD_POLARITY = -1.0;
    private static final double TURN_POLARITY = 1.0;

    private static final boolean REVERSE_LEFT_DRIVE = false;
    private static final boolean REVERSE_RIGHT_DRIVE = true;

    private static final boolean INTAKE_REVERSED = false;
    private static final boolean INTAKE2_REVERSED = true;

    private static final double DEADBAND = 0.04;
    private static final double PRECISION_SCALE = 0.35;
    private static final double STRAFE_COMPENSATION = 1.0;

    // ============================================================
    // LAUNCHER CONFIGURATION
    // ============================================================

    private static final String POLLEN_MOTOR = "pollenOuttake";
    private static final String NECTAR_MOTOR = "nectarOuttake";

    private static final String POLLEN_GATE = "pollenGate";
    private static final String NECTAR_GATE = "nectarGate";

    private static final double TICKS_PER_REV = 28.0;

    private static final int INITIAL_RPM = 4000;
    private static final int MIN_RPM = 0;
    private static final int MAX_RPM = 6000;
    private static final int RPM_STEP = 100;

    private static final double MIN_FEED_RPM = 500.0;
    private static final double READY_TOLERANCE_RPM = 150.0;
    private static final long READY_DWELL_NS = 150_000_000L;

    private static final double TRIGGER_PRESS = 0.50;
    private static final double TRIGGER_RELEASE = 0.25;

    private static final double GATE_CLOSED = 150.0 / 300.0;
    private static final double GATE_OPEN = 90.0 / 300.0;

    // Existing hub velocity PIDF coefficients.
    // Tune on the physical robot if necessary.

    private static final double VELOCITY_F = 32767.0 / 2520.0;
    private static final double VELOCITY_P = 0.1 * VELOCITY_F;
    private static final double VELOCITY_I = 0.1 * VELOCITY_P;
    private static final double VELOCITY_D = 0.0;

    private final LauncherCommand pollenCommand =
            new LauncherCommand();

    private final LauncherCommand nectarCommand =
            new LauncherCommand();

    // ============================================================
    // IMU CONFIGURATION
    // ============================================================

    private static final double MAX_IMU_DISAGREEMENT =
            Math.toRadians(12.0);

    private static final double BLEND_TAPER =
            Math.toRadians(4.0);

    private static final double SUDDEN_JUMP =
            Math.toRadians(50.0);

    private static final double OTHER_IMU_STILL =
            Math.toRadians(15.0);

    private static final double WALL_STILL_TOLERANCE =
            Math.toRadians(1.0);

    private static final long WALL_STILL_NS =
            300_000_000L;

    private static final long WALL_TIMEOUT_NS =
            2_000_000_000L;

    private static final long TELEMETRY_NS =
            100_000_000L;

    private enum HeadingPreference {
        AUTO,
        CONTROL,
        EXPANSION
    }

    private HeadingPreference headingPreference =
            HeadingPreference.AUTO;

    private double controlYaw = Double.NaN;
    private double expansionYaw = Double.NaN;
    private double heading = Double.NaN;
    private double disagreement = Double.NaN;

    private double previousControlYaw = Double.NaN;
    private double previousExpansionYaw = Double.NaN;

    private long previousReadTimeNs = 0L;

    private boolean controlQuarantined = false;
    private boolean expansionQuarantined = false;

    private String headingSource = "NONE";

    // ============================================================
    // WALL RESET STATE
    // ============================================================

    private boolean wallResetPending = false;
    private boolean lastBackButton = false;

    private long wallRequestedNs = 0L;
    private long wallStillSinceNs = 0L;

    private int wallSensorMask = 0;

    private double wallInitialControl = Double.NaN;
    private double wallInitialExpansion = Double.NaN;

    private String wallStatus = "Ready";

    // ============================================================
    // MAIN OPMODE
    // ============================================================

    @Override
    public void runOpMode() {

        try {
            initializeHardware();
            showInitTelemetry();

            waitForStart();

            if (isStopRequested()) {
                return;
            }

            initializeMatch();

            long lastTelemetryNs = 0L;

            while (opModeIsActive()) {

                long now = System.nanoTime();

                updateHeadingPreference();
                handleWallResetButton(now);
                updateHeading(now);

                boolean inhibitDrive = wallResetPending;

                if (wallResetPending) {
                    updateWallReset(now);
                }

                if (inhibitDrive) {
                    driveMecanum(0, 0, 0, 1.0);
                } else {
                    driveFromGamepad();
                }

                double intakePower = updateIntake();

                updateLaunchers(now);

                if (now - lastTelemetryNs >= TELEMETRY_NS) {

                    updateTelemetry(
                            inhibitDrive,
                            intakePower
                    );

                    lastTelemetryNs = now;
                }

                idle();
            }

        } finally {

            stopAllHardware();
        }
    }

    // ============================================================
    // HARDWARE INITIALIZATION
    // ============================================================

    private void initializeHardware() {

        frontLeft = hardwareMap.get(
                DcMotor.class, "frontLeft");

        frontRight = hardwareMap.get(
                DcMotor.class, "frontRight");

        backLeft = hardwareMap.get(
                DcMotor.class, "backLeft");

        backRight = hardwareMap.get(
                DcMotor.class, "backRight");

        setupDriveMotor(frontLeft, REVERSE_LEFT_DRIVE);
        setupDriveMotor(backLeft, REVERSE_LEFT_DRIVE);

        setupDriveMotor(frontRight, REVERSE_RIGHT_DRIVE);
        setupDriveMotor(backRight, REVERSE_RIGHT_DRIVE);

        // Main intake.

        intakeMotor = hardwareMap.get(
                DcMotorEx.class, "intake");

        setupIntakeMotor(
                intakeMotor,
                INTAKE_REVERSED
        );

        // Optional legacy secondary intake.
        // This is not the nectar launcher.

        intake2Motor = hardwareMap.tryGet(
                DcMotorEx.class, "outtake");

        if (intake2Motor != null) {

            setupIntakeMotor(
                    intake2Motor,
                    INTAKE2_REVERSED
            );
        }

        // Pollen direction remains unchanged.

        pollen = new Launcher(
                "Pollen",
                POLLEN_MOTOR,
                POLLEN_GATE,
                DcMotor.Direction.FORWARD
        );

        // Nectar direction is REVERSED.

        nectar = new Launcher(
                "Nectar",
                NECTAR_MOTOR,
                NECTAR_GATE,
                DcMotor.Direction.REVERSE
        );

        // Control Hub orientation:
        // REV logo RIGHT, USB ports UP.

        controlImu = initializeImu(
                "imu",
                RevHubOrientationOnRobot
                        .LogoFacingDirection.RIGHT,
                RevHubOrientationOnRobot
                        .UsbFacingDirection.UP
        );

        // Expansion Hub orientation:
        // REV logo LEFT, USB ports DOWN.

        expansionImu = initializeImu(
                "imu2",
                RevHubOrientationOnRobot
                        .LogoFacingDirection.LEFT,
                RevHubOrientationOnRobot
                        .UsbFacingDirection.DOWN
        );
    }

    private void setupDriveMotor(
            DcMotor motor,
            boolean reversed
    ) {

        motor.setPower(0);

        motor.setDirection(
                reversed
                        ? DcMotor.Direction.REVERSE
                        : DcMotor.Direction.FORWARD
        );

        motor.setZeroPowerBehavior(
                DcMotor.ZeroPowerBehavior.BRAKE
        );

        motor.setMode(
                DcMotor.RunMode.RUN_WITHOUT_ENCODER
        );
    }

    private void setupIntakeMotor(
            DcMotorEx motor,
            boolean reversed
    ) {

        motor.setPower(0);

        motor.setDirection(
                reversed
                        ? DcMotor.Direction.REVERSE
                        : DcMotor.Direction.FORWARD
        );

        motor.setMode(
                DcMotor.RunMode.RUN_WITHOUT_ENCODER
        );
    }

    private IMU initializeImu(
            String name,
            RevHubOrientationOnRobot.LogoFacingDirection logo,
            RevHubOrientationOnRobot.UsbFacingDirection usb
    ) {

        try {

            IMU sensor = hardwareMap.get(
                    IMU.class,
                    name
            );

            IMU.Parameters parameters =
                    new IMU.Parameters(
                            new RevHubOrientationOnRobot(
                                    logo,
                                    usb
                            )
                    );

            if (!sensor.initialize(parameters)) {
                return null;
            }

            return sensor;

        } catch (RuntimeException e) {

            telemetry.addData(
                    "IMU " + name,
                    "Initialization failed: %s",
                    e.getMessage()
            );

            return null;
        }
    }

    private void initializeMatch() {

        int successfulResets = resetBothYaws();

        wallStatus = successfulResets > 0
                ? "Zeroed at START"
                : "No working IMU";

        // Both launchers start OFF at a selected 4000 RPM.
        // Capture existing button states to prevent accidental
        // activation if a button is held during START.

        pollenCommand.initialize(
                gamepad2.y,
                gamepad2.a,
                gamepad2.right_trigger
        );

        nectarCommand.initialize(
                gamepad2.dpad_up,
                gamepad2.dpad_down,
                gamepad2.left_trigger
        );

        lastBackButton = gamepad1.back;
    }

    // ============================================================
    // INTAKE
    // ============================================================

    private double updateIntake() {

        double intakePower =
                applyDeadband(gamepad2.left_stick_y);

        intakeMotor.setPower(intakePower);

        if (intake2Motor != null) {
            intake2Motor.setPower(intakePower);
        }

        return intakePower;
    }

    // ============================================================
    // LAUNCHER INPUT CONTROLS
    // ============================================================

    private void updateLaunchers(long now) {

        // POLLEN:
        // A  = decrease RPM by 100
        // Y  = increase RPM by 100
        // RT = toggle ON/OFF

        pollenCommand.update(
                gamepad2.y,
                gamepad2.a,
                gamepad2.right_trigger
        );

        // NECTAR:
        // D-pad down = decrease RPM by 100
        // D-pad up   = increase RPM by 100
        // LT         = toggle ON/OFF

        nectarCommand.update(
                gamepad2.dpad_up,
                gamepad2.dpad_down,
                gamepad2.left_trigger
        );

        // Each launcher receives its own independent
        // velocity target and activation state.

        pollen.update(
                pollenCommand.getTargetRpm(),
                pollenCommand.isEnabled(),
                now
        );

        nectar.update(
                nectarCommand.getTargetRpm(),
                nectarCommand.isEnabled(),
                now
        );
    }

    // ============================================================
    // INDEPENDENT LAUNCHER COMMAND STATE
    // ============================================================

    private static final class LauncherCommand {

        private int selectedRpm = INITIAL_RPM;

        private boolean enabled = false;

        private boolean lastIncrease = false;
        private boolean lastDecrease = false;

        private boolean triggerHeld = false;

        void initialize(
                boolean increase,
                boolean decrease,
                double trigger
        ) {

            selectedRpm = INITIAL_RPM;
            enabled = false;

            lastIncrease = increase;
            lastDecrease = decrease;

            // A trigger held at START must be released
            // before it can toggle the motor.

            triggerHeld = trigger > TRIGGER_RELEASE;
        }

        void update(
                boolean increase,
                boolean decrease,
                double trigger
        ) {

            boolean increasePressed =
                    increase && !lastIncrease;

            boolean decreasePressed =
                    decrease && !lastDecrease;

            lastIncrease = increase;
            lastDecrease = decrease;

            // One RPM change per physical button press.
            // Ignore opposing buttons pressed together.

            if (!(increase && decrease)) {

                if (increasePressed && !decreasePressed) {

                    selectedRpm += RPM_STEP;

                    if (selectedRpm > MAX_RPM) {
                        selectedRpm = MIN_RPM;
                    }

                } else if (
                        decreasePressed && !increasePressed
                ) {

                    selectedRpm -= RPM_STEP;

                    if (selectedRpm < MIN_RPM) {
                        selectedRpm = MAX_RPM;
                    }
                }
            }

            // Analog trigger hysteresis.
            //
            // Press above 50% to toggle.
            // Release below 25% to allow another toggle.
            //
            // Holding a trigger does not repeatedly toggle
            // the launcher.

            if (triggerHeld) {

                if (trigger <= TRIGGER_RELEASE) {
                    triggerHeld = false;
                }

            } else if (trigger >= TRIGGER_PRESS) {

                triggerHeld = true;
                enabled = !enabled;
            }
        }

        int getTargetRpm() {

            return enabled
                    ? selectedRpm
                    : 0;
        }

        int getSelectedRpm() {
            return selectedRpm;
        }

        boolean isEnabled() {
            return enabled;
        }
    }

    // ============================================================
    // CLOSED-LOOP LAUNCHER CONTROLLER
    // ============================================================

    private final class Launcher {

        private final String label;

        private DcMotorEx motor;
        private ServoImplEx gate;

        private double actualRpm = Double.NaN;
        private double targetRpm = 0.0;

        private long readySince = 0L;

        private boolean ready = false;
        private boolean gateOpen = false;

        private boolean fault = false;

        private String faultMessage = "";

        Launcher(
                String label,
                String motorName,
                String gateName,
                DcMotor.Direction direction
        ) {

            this.label = label;

            try {

                motor = hardwareMap.tryGet(
                        DcMotorEx.class,
                        motorName
                );

                gate = hardwareMap.tryGet(
                        ServoImplEx.class,
                        gateName
                );

                if (motor != null) {
                    motor.setPower(0);
                }

                // Initialize the gate in its closed position.

                if (gate != null) {

                    gate.setPwmRange(
                            new PwmControl.PwmRange(
                                    500,
                                    2500
                            )
                    );

                    gate.setPosition(GATE_CLOSED);

                    gateOpen = false;
                }

                if (motor != null) {

                    motor.setDirection(direction);

                    motor.setMode(
                            DcMotor.RunMode.RUN_USING_ENCODER
                    );

                    motor.setZeroPowerBehavior(
                            DcMotor.ZeroPowerBehavior.FLOAT
                    );

                    motor.setVelocityPIDFCoefficients(
                            VELOCITY_P,
                            VELOCITY_I,
                            VELOCITY_D,
                            VELOCITY_F
                    );
                }

            } catch (RuntimeException e) {

                fail(e);
            }
        }

        void update(
                double requestedRpm,
                boolean enabled,
                long now
        ) {

            if (motor == null || fault) {
                return;
            }

            try {

                requestedRpm = Math.max(
                        MIN_RPM,
                        Math.min(MAX_RPM, requestedRpm)
                );

                if (!enabled) {
                    requestedRpm = 0.0;
                }

                // Reset readiness whenever the target changes.
                // Prevent feeding while the flywheel is adjusting.

                if (requestedRpm != targetRpm) {

                    readySince = 0L;
                    ready = false;

                    setGate(false);
                }

                targetRpm = requestedRpm;

                if (targetRpm <= 0.0) {

                    setGate(false);

                    motor.setPower(0);

                    ready = false;
                    readySince = 0L;

                } else {

                    double targetTicksPerSecond =
                            rpmToTicksPerSecond(targetRpm);

                    // REV Hub performs closed-loop PIDF control.
                    //
                    // Both launchers receive positive logical
                    // velocity targets. The SDK handles physical
                    // direction using motor.setDirection().

                    motor.setVelocity(targetTicksPerSecond);
                }

                actualRpm = ticksPerSecondToRpm(
                        motor.getVelocity()
                );

                boolean inBand =
                        enabled
                                && targetRpm >= MIN_FEED_RPM
                                && valid(actualRpm)
                                && Math.abs(
                                actualRpm - targetRpm
                        ) <= READY_TOLERANCE_RPM;

                if (inBand) {

                    if (readySince == 0L) {
                        readySince = now;
                    }

                    ready =
                            now - readySince >= READY_DWELL_NS;

                } else {

                    readySince = 0L;
                    ready = false;
                }

                // Automatically open the corresponding gate
                // when enabled and at the selected speed.
                //
                // Close immediately when switched OFF,
                // changing speed, or falling outside tolerance.

                setGate(enabled && ready);

            } catch (RuntimeException e) {

                fail(e);
            }
        }

        private void setGate(boolean open) {

            if (gate == null) {
                return;
            }

            if (gateOpen != open) {

                gate.setPosition(
                        open
                                ? GATE_OPEN
                                : GATE_CLOSED
                );

                gateOpen = open;
            }
        }

        void stop() {

            // Each operation is attempted independently.

            if (gate != null) {

                try {

                    gate.setPosition(GATE_CLOSED);

                } catch (RuntimeException ignored) {
                }
            }

            if (motor != null) {

                try {

                    motor.setPower(0);

                } catch (RuntimeException ignored) {
                }
            }

            gateOpen = false;
            ready = false;

            readySince = 0L;
            targetRpm = 0.0;
        }

        private void fail(RuntimeException e) {

            fault = true;

            faultMessage =
                    String.valueOf(e.getMessage());

            stop();
        }

        void addTelemetry(LauncherCommand command) {

            telemetry.addData(
                    label + " selected",
                    "%d RPM",
                    command.getSelectedRpm()
            );

            if (fault) {

                telemetry.addData(
                        label + " status",
                        "FAULT: %s",
                        faultMessage
                );

                return;
            }

            if (motor == null) {

                telemetry.addData(
                        label + " status",
                        "MOTOR NOT CONFIGURED"
                );

                return;
            }

            telemetry.addData(
                    label + " status",
                    !command.isEnabled()
                            ? "OFF"
                            : targetRpm == 0
                            ? "ON - ZERO RPM"
                            : ready
                            ? "READY"
                            : "ADJUSTING SPEED"
            );

            telemetry.addData(
                    label + " target",
                    "%.0f RPM",
                    targetRpm
            );

            telemetry.addData(
                    label + " actual",
                    valid(actualRpm)
                            ? String.format(
                            "%.0f RPM",
                            actualRpm
                    )
                            : "N/A"
            );

            telemetry.addData(
                    label + " error",
                    valid(actualRpm)
                            ? String.format(
                            "%+.0f RPM",
                            targetRpm - actualRpm
                    )
                            : "N/A"
            );

            telemetry.addData(
                    label + " gate",
                    gate == null
                            ? "NOT CONFIGURED"
                            : gateOpen
                            ? "OPEN"
                            : "CLOSED"
            );
        }
    }

    // ============================================================
    // RPM CONVERSIONS
    // ============================================================

    private static double rpmToTicksPerSecond(double rpm) {

        return rpm * TICKS_PER_REV / 60.0;
    }

    private static double ticksPerSecondToRpm(
            double ticksPerSecond
    ) {

        return ticksPerSecond * 60.0 / TICKS_PER_REV;
    }

    // ============================================================
    // IMU SOURCE SELECTION
    // ============================================================

    private void updateHeadingPreference() {

        if (gamepad1.a) {

            headingPreference =
                    HeadingPreference.AUTO;

        } else if (gamepad1.dpad_left) {

            headingPreference =
                    HeadingPreference.CONTROL;

        } else if (gamepad1.dpad_right) {

            headingPreference =
                    HeadingPreference.EXPANSION;
        }
    }

    // ============================================================
    // IMU RESET
    // ============================================================

    private boolean resetYaw(IMU sensor) {

        if (sensor == null) {
            return false;
        }

        try {

            sensor.resetYaw();

            return true;

        } catch (RuntimeException e) {

            return false;
        }
    }

    private int resetBothYaws() {

        boolean controlOK = resetYaw(controlImu);
        boolean expansionOK = resetYaw(expansionImu);

        controlQuarantined =
                controlImu != null && !controlOK;

        expansionQuarantined =
                expansionImu != null && !expansionOK;

        previousControlYaw = Double.NaN;
        previousExpansionYaw = Double.NaN;

        previousReadTimeNs = 0L;

        controlYaw = Double.NaN;
        expansionYaw = Double.NaN;

        heading = Double.NaN;
        disagreement = Double.NaN;

        headingSource = "RESETTING";

        return (controlOK ? 1 : 0)
                + (expansionOK ? 1 : 0);
    }

    // ============================================================
    // WALL ALIGNMENT RESET
    // ============================================================

    private void handleWallResetButton(long now) {

        boolean back = gamepad1.back;

        if (back && !lastBackButton) {

            driveMecanum(0, 0, 0, 1.0);

            requestWallReset(now);
        }

        lastBackButton = back;
    }

    private void requestWallReset(long now) {

        wallResetPending = true;

        wallRequestedNs = now;
        wallStillSinceNs = 0L;

        wallSensorMask = 0;

        wallInitialControl = Double.NaN;
        wallInitialExpansion = Double.NaN;

        wallStatus = "Waiting for robot to settle...";
    }

    private void updateWallReset(long now) {

        int mask =
                (valid(controlYaw) ? 1 : 0)
                        | (valid(expansionYaw) ? 2 : 0);

        if (mask == 0) {

            wallResetPending = false;

            wallStatus = "FAILED: no readable IMU";

            return;
        }

        if (
                mask != wallSensorMask
                        || wallStillSinceNs == 0L
        ) {

            startStillnessWindow(now, mask);

        } else {

            boolean controlMoved =
                    (mask & 1) != 0
                            && Math.abs(
                            wrap(
                                    controlYaw
                                            - wallInitialControl
                            )
                    ) > WALL_STILL_TOLERANCE;

            boolean expansionMoved =
                    (mask & 2) != 0
                            && Math.abs(
                            wrap(
                                    expansionYaw
                                            - wallInitialExpansion
                            )
                    ) > WALL_STILL_TOLERANCE;

            if (controlMoved || expansionMoved) {

                startStillnessWindow(now, mask);
            }
        }

        if (now - wallStillSinceNs >= WALL_STILL_NS) {

            int successful = resetBothYaws();

            wallResetPending = false;

            if (successful > 0) {

                wallStatus = successful == 2
                        ? "Wall zero SUCCESS (both IMUs)"
                        : "Wall zero SUCCESS (one IMU)";

                try {

                    gamepad1.rumble(160);

                } catch (RuntimeException ignored) {
                }

            } else {

                wallStatus =
                        "FAILED: IMU reset unsuccessful";
            }

        } else if (
                now - wallRequestedNs >= WALL_TIMEOUT_NS
        ) {

            wallResetPending = false;

            wallStatus =
                    "FAILED: robot not still; press BACK again";

        } else {

            wallStatus =
                    "Hold still: zeroing after 0.30 s";
        }
    }

    private void startStillnessWindow(
            long now,
            int mask
    ) {

        wallSensorMask = mask;

        wallStillSinceNs = now;

        wallInitialControl = controlYaw;
        wallInitialExpansion = expansionYaw;
    }

    // ============================================================
    // DUAL-IMU HEADING ESTIMATION
    // ============================================================

    private void updateHeading(long now) {

        controlYaw = readYaw(controlImu);
        expansionYaw = readYaw(expansionImu);

        boolean bothRead =
                valid(controlYaw)
                        && valid(expansionYaw);

        disagreement = bothRead
                ? Math.abs(
                wrap(controlYaw - expansionYaw)
        )
                : Double.NaN;

        // Detect isolated sudden sensor discontinuities.

        if (
                bothRead
                        && valid(previousControlYaw)
                        && valid(previousExpansionYaw)
                        && previousReadTimeNs != 0L
                        && now - previousReadTimeNs < 150_000_000L
                        && disagreement > MAX_IMU_DISAGREEMENT
        ) {

            double deltaControl = Math.abs(
                    wrap(
                            controlYaw
                                    - previousControlYaw
                    )
            );

            double deltaExpansion = Math.abs(
                    wrap(
                            expansionYaw
                                    - previousExpansionYaw
                    )
            );

            if (
                    deltaControl > SUDDEN_JUMP
                            && deltaExpansion < OTHER_IMU_STILL
            ) {

                controlQuarantined = true;

            } else if (
                    deltaExpansion > SUDDEN_JUMP
                            && deltaControl < OTHER_IMU_STILL
            ) {

                expansionQuarantined = true;
            }
        }

        previousControlYaw = controlYaw;
        previousExpansionYaw = expansionYaw;

        previousReadTimeNs = now;

        boolean controlValid =
                valid(controlYaw)
                        && !controlQuarantined;

        boolean expansionValid =
                valid(expansionYaw)
                        && !expansionQuarantined;

        // Explicit driver preference has priority.

        if (
                headingPreference == HeadingPreference.CONTROL
                        && controlValid
        ) {

            heading = controlYaw;

            headingSource = "CONTROL (chosen)";

        } else if (
                headingPreference == HeadingPreference.EXPANSION
                        && expansionValid
        ) {

            heading = expansionYaw;

            headingSource = "EXPANSION (chosen)";

        } else if (
                controlValid
                        && expansionValid
                        && disagreement < MAX_IMU_DISAGREEMENT
        ) {

            // Circular weighted averaging avoids incorrect
            // heading estimates near +/-180 degrees.

            double taper = Math.min(
                    1.0,
                    (
                            MAX_IMU_DISAGREEMENT
                                    - disagreement
                    ) / BLEND_TAPER
            );

            heading = wrap(
                    controlYaw
                            + 0.5 * taper
                            * wrap(expansionYaw - controlYaw)
            );

            headingSource = "FUSED";

        } else if (controlValid) {

            heading = controlYaw;

            headingSource = "CONTROL";

        } else if (expansionValid) {

            heading = expansionYaw;

            headingSource = "EXPANSION";

        } else {

            heading = Double.NaN;

            headingSource = "NONE";
        }
    }

    private double readYaw(IMU sensor) {

        if (sensor == null) {
            return Double.NaN;
        }

        try {

            double yaw = sensor
                    .getRobotYawPitchRollAngles()
                    .getYaw(AngleUnit.RADIANS);

            return valid(yaw)
                    ? wrap(yaw)
                    : Double.NaN;

        } catch (RuntimeException e) {

            return Double.NaN;
        }
    }

    // ============================================================
    // HYBRID MECANUM DRIVE
    // ============================================================

    private void driveFromGamepad() {

        double fieldRight =
                FIELD_STRAFE_POLARITY
                        * applyDeadband(gamepad1.left_stick_x);

        double robotForward =
                ROBOT_FORWARD_POLARITY
                        * applyDeadband(-gamepad1.left_stick_y);

        double turnStick =
                TURN_POLARITY
                        * applyDeadband(gamepad1.right_stick_x);

        // Fine turning control at low stick displacement,
        // with full power available at maximum displacement.

        double turn =
                0.55 * turnStick
                        + 0.45 * turnStick
                        * turnStick * turnStick;

        double right = fieldRight;
        double forward = robotForward;

        // Left stick X is field-relative.
        // Left stick Y is robot-relative.
        //
        // Holding LB disables heading compensation.

        if (!gamepad1.left_bumper && valid(heading)) {

            right =
                    fieldRight * Math.cos(heading);

            forward =
                    robotForward
                            - fieldRight * Math.sin(heading);
        }

        right *= STRAFE_COMPENSATION;

        double translation =
                Math.hypot(right, forward);

        if (translation > 1.0) {

            right /= translation;
            forward /= translation;
        }

        double scale = gamepad1.right_bumper
                ? PRECISION_SCALE
                : 1.0;

        driveMecanum(
                forward,
                right,
                turn,
                scale
        );
    }

    private void driveMecanum(
            double forward,
            double right,
            double turn,
            double scale
    ) {

        double fl = forward + right + turn;
        double fr = forward - right - turn;

        double bl = forward - right + turn;
        double br = forward + right - turn;

        double denominator = Math.max(
                1.0,
                Math.max(
                        Math.max(
                                Math.abs(fl),
                                Math.abs(fr)
                        ),
                        Math.max(
                                Math.abs(bl),
                                Math.abs(br)
                        )
                )
        );

        frontLeft.setPower(
                scale * fl / denominator
        );

        frontRight.setPower(
                scale * fr / denominator
        );

        backLeft.setPower(
                scale * bl / denominator
        );

        backRight.setPower(
                scale * br / denominator
        );
    }

    // ============================================================
    // INITIALIZATION TELEMETRY
    // ============================================================

    private void showInitTelemetry() {

        telemetry.addLine("BIOBUZZ TELEOP 4");
        telemetry.addLine("--------------------------");

        telemetry.addData(
                "Control Hub IMU",
                controlImu == null
                        ? "UNAVAILABLE"
                        : "OK"
        );

        telemetry.addData(
                "Expansion Hub IMU",
                expansionImu == null
                        ? "UNAVAILABLE"
                        : "OK"
        );

        telemetry.addLine("");

        telemetry.addLine("GAMEPAD 1 - DRIVE");
        telemetry.addLine("Left stick: translation");
        telemetry.addLine("Right stick X: turning");
        telemetry.addLine("LB: robot-centric override");
        telemetry.addLine("RB: precision mode");
        telemetry.addLine("BACK: wall heading reset");
        telemetry.addLine("D-pad L/R: select IMU");
        telemetry.addLine("A: automatic IMU selection");

        telemetry.addLine("");

        telemetry.addLine("GAMEPAD 2 - MECHANISMS");
        telemetry.addLine("Left stick Y: intake");
        telemetry.addLine("A/Y: pollen RPM -/+100");
        telemetry.addLine("RT: pollen ON/OFF");
        telemetry.addLine("D-pad D/U: nectar RPM -/+100");
        telemetry.addLine("LT: nectar ON/OFF");

        telemetry.addLine("");

        telemetry.addData(
                "Initial launcher RPM",
                INITIAL_RPM
        );

        telemetry.addData(
                "RPM range",
                "%d - %d",
                MIN_RPM,
                MAX_RPM
        );

        telemetry.addData(
                "Nectar direction",
                "REVERSED"
        );

        telemetry.addLine("Both launchers start OFF.");
        telemetry.addLine("Gates open automatically at speed.");
        telemetry.addLine("Start facing field-forward.");

        telemetry.update();
    }

    // ============================================================
    // LIVE TELEMETRY
    // ============================================================

    private void updateTelemetry(
            boolean inhibitDrive,
            double intakePower
    ) {

        telemetry.addLine("===== BIOBUZZ TELEOP 4 =====");

        telemetry.addLine("");
        telemetry.addLine("----- POLLEN OUTTAKE -----");

        pollen.addTelemetry(pollenCommand);

        telemetry.addLine("A: -100 | Y: +100 | RT: Toggle");

        telemetry.addLine("");
        telemetry.addLine("----- NECTAR OUTTAKE -----");

        nectar.addTelemetry(nectarCommand);

        telemetry.addLine("Down: -100 | Up: +100 | LT: Toggle");
        telemetry.addLine("Motor direction: REVERSED");

        telemetry.addLine("");
        telemetry.addLine("----- INTAKE -----");

        telemetry.addData(
                "Intake power",
                "%.2f",
                intakePower
        );

        telemetry.addLine("");
        telemetry.addLine("----- DRIVETRAIN -----");

        telemetry.addData(
                "Drive mode",
                inhibitDrive
                        ? "STOPPED FOR WALL ZERO"
                        : gamepad1.left_bumper || !valid(heading)
                        ? "ROBOT-CENTRIC"
                        : "HYBRID (field X / robot Y)"
        );

        telemetry.addData(
                "Drive speed",
                gamepad1.right_bumper
                        ? "35%"
                        : "100%"
        );

        telemetry.addData(
                "Wall reset",
                wallStatus
        );

        telemetry.addData(
                "Heading",
                formatDegrees(heading)
        );

        telemetry.addData(
                "IMU source",
                "%s (%s)",
                headingSource,
                headingPreference
        );

        telemetry.addData(
                "Control yaw",
                formatDegrees(controlYaw)
        );

        telemetry.addData(
                "Expansion yaw",
                formatDegrees(expansionYaw)
        );

        telemetry.addData(
                "IMU difference",
                formatDegrees(disagreement)
        );

        if (controlQuarantined || expansionQuarantined) {

            telemetry.addLine(
                    "WARNING: IMU glitch detected."
            );

            telemetry.addLine(
                    "Square to wall and press BACK."
            );

        } else if (
                valid(disagreement)
                        && disagreement > MAX_IMU_DISAGREEMENT
        ) {

            telemetry.addLine(
                    "WARNING: IMUs disagree."
            );
        }

        if (!valid(heading)) {

            telemetry.addLine(
                    "WARNING: robot-centric fallback."
            );
        }

        telemetry.update();
    }

    // ============================================================
    // SAFE SHUTDOWN
    // ============================================================

    private void stopAllHardware() {

        safeStop(frontLeft);
        safeStop(frontRight);

        safeStop(backLeft);
        safeStop(backRight);

        safeStop(intakeMotor);
        safeStop(intake2Motor);

        if (pollen != null) {
            pollen.stop();
        }

        if (nectar != null) {
            nectar.stop();
        }
    }

    private static void safeStop(DcMotor motor) {

        if (motor != null) {

            try {

                motor.setPower(0);

            } catch (RuntimeException ignored) {
            }
        }
    }

    // ============================================================
    // MATH UTILITIES
    // ============================================================

    private static double applyDeadband(double input) {

        double magnitude = Math.abs(input);

        if (magnitude <= DEADBAND) {
            return 0.0;
        }

        return Math.copySign(
                (magnitude - DEADBAND)
                        / (1.0 - DEADBAND),
                input
        );
    }

    private static boolean valid(double value) {

        return !Double.isNaN(value)
                && !Double.isInfinite(value);
    }

    private static double wrap(double radians) {

        return Math.atan2(
                Math.sin(radians),
                Math.cos(radians)
        );
    }

    private static String formatDegrees(double radians) {

        return valid(radians)
                ? String.format(
                "%.1f deg",
                Math.toDegrees(radians)
        )
                : "N/A";
    }
}