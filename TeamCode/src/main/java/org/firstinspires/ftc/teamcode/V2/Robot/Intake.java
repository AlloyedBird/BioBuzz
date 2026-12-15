package org.firstinspires.ftc.teamcode.V2.Robot;

import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.util.ElapsedTime;
import com.qualcomm.robotcore.util.Range;

import org.firstinspires.ftc.robotcore.external.navigation.CurrentUnit;

public class Intake {
    private final DcMotorEx intakeMotor;

    // --- 1:1 YELLOW JACKET VELOCITY CONFIGURATION ---
    // 1:1 specs: 6000 RPM max = 100 revs/sec. 100 RPS * 28 Ticks/Rev = 2800 Ticks/Sec absolute max.
    public static final double MAX_ALLOWED_VELOCITY_TICKS = 2800.0;

    public static double INTAKE_VELOCITY_TICKS_PER_SEC = 2500.0;  // High forward sweep target
    public static double REVERSE_VELOCITY_TICKS_PER_SEC = -1500.0; // Clear velocity

    // --- PROPORTIONAL ELECTRICAL SAFETY SETTINGS ---
    // Base current draw of the 1:1 motor at absolute stall is roughly 9.5-11.0 Amps.
    public static double MAX_STALL_CURRENT_LIMIT_AMPS = 9.0;

    // Normal running current (no ball) at max speed is around 1.5 - 2.0 Amps.
    public static double MIN_RUNNING_CURRENT_FLOOR_AMPS = 2.5;

    public static double MAX_STALL_DURATION_SECONDS = 0.30;
    public static double AUTO_JAM_CLEAR_SECONDS = 0.40;

    public enum State {
        INTAKING,
        REJECT,
        OVERCURRENT
    }

    private State currentState = State.REJECT;
    private boolean driverWantsIntake = false;

    // Safety Tracking Timers
    private final ElapsedTime stallTimer = new ElapsedTime();
    private final ElapsedTime clearTimer = new ElapsedTime();
    private boolean isStallTimerRunning = false;

    /**
     * Modular constructor setting up your 1:1 closed-loop velocity configurations.
     */
    public Intake(HardwareMap hwMap, String intakeMotorName) {
        this.intakeMotor = hwMap.get(DcMotorEx.class, intakeMotorName);
        this.intakeMotor.setZeroPowerBehavior(DcMotorEx.ZeroPowerBehavior.BRAKE);

        this.intakeMotor.setMode(DcMotorEx.RunMode.STOP_AND_RESET_ENCODER);
        this.intakeMotor.setMode(DcMotorEx.RunMode.RUN_USING_ENCODER);
    }

    /**
     * Dynamically calculates what the current threshold *should* be based on
     * how fast we are asking the 1:1 motor to spin.
     */
    public double getProportionalCurrentThreshold(double targetVelocity) {
        // Calculate what % of maximum speed we are running
        double velocityPercentage = Math.abs(targetVelocity) / MAX_ALLOWED_VELOCITY_TICKS;
        velocityPercentage =    Range.clip(velocityPercentage, 0.0, 1.0);

        // Linear interpolation formula:
        // Scaling threshold smoothly between our floor limit and maximum stall limit
        return MIN_RUNNING_CURRENT_FLOOR_AMPS + (velocityPercentage * (MAX_STALL_CURRENT_LIMIT_AMPS - MIN_RUNNING_CURRENT_FLOOR_AMPS));
    }

    /**
     * Self-contained tracking loop. Call once per frame in your OpMode.
     */
    public void update() {
        double currentAmps = intakeMotor.getCurrent(CurrentUnit.AMPS);

        // Determine active target velocity based on state to feed the safety calculator
        double activeTargetVelocity = 0.0;
        if (currentState == State.INTAKING) {
            activeTargetVelocity = INTAKE_VELOCITY_TICKS_PER_SEC;
        } else if (currentState == State.REJECT) {
            activeTargetVelocity = REVERSE_VELOCITY_TICKS_PER_SEC;
        }

        // 1. CALCULATE LIVE PROPORTIONAL SAFETY THRESHOLD
        double dynamicCurrentThreshold = getProportionalCurrentThreshold(activeTargetVelocity);

        // 2. MONITOR STALL ENFORCEMENT
        if (currentState == State.INTAKING) {
            if (currentAmps >= dynamicCurrentThreshold) {
                if (!isStallTimerRunning) {
                    stallTimer.reset();
                    isStallTimerRunning = true;
                }

                if (stallTimer.seconds() >= MAX_STALL_DURATION_SECONDS) {
                    if (driverWantsIntake) {
                        currentState = State.REJECT; // Ball wedged in 1:1 paths -> Auto-Reject!
                        clearTimer.reset();
                    } else {
                        currentState = State.OVERCURRENT; // External push back from opponent -> Kill power!
                    }
                    isStallTimerRunning = false;
                }
            } else {
                isStallTimerRunning = false;
            }
        } else {
            isStallTimerRunning = false;
        }

        // 3. AUTOMATICALLY ESCAPE AN AUTO-CLEARING JAM
        if (currentState == State.REJECT && driverWantsIntake && clearTimer.seconds() >= AUTO_JAM_CLEAR_SECONDS) {
            currentState = State.INTAKING;
        }

        // 4. CLOSED-LOOP HARDWARE VELOCITY INJECTION
        switch (currentState) {
            case INTAKING:
                intakeMotor.setVelocity(INTAKE_VELOCITY_TICKS_PER_SEC);
                break;

            case REJECT:
                if (driverWantsIntake && clearTimer.seconds() < AUTO_JAM_CLEAR_SECONDS) {
                    intakeMotor.setVelocity(REVERSE_VELOCITY_TICKS_PER_SEC);
                } else if (!driverWantsIntake && intakeMotor.getVelocity() != 0.0) {
                    intakeMotor.setVelocity(intakeMotor.getVelocity());
                }
                break;

            case OVERCURRENT:
            default:
                intakeMotor.setVelocity(0.0);
                break;
        }
    }

    // --- Command Interface Mappings ---
    public void intake() {
        driverWantsIntake = true;
        if (currentState != State.OVERCURRENT) {
            if (currentState != State.REJECT || clearTimer.seconds() >= AUTO_JAM_CLEAR_SECONDS) {
                currentState = State.INTAKING;
            }
        }
    }

    public void reject() {
        driverWantsIntake = false;
        if (currentState != State.OVERCURRENT) {
            currentState = State.REJECT;
            intakeMotor.setVelocity(REVERSE_VELOCITY_TICKS_PER_SEC);
        }
    }

    public void stop() {
        driverWantsIntake = false;
        currentState = State.REJECT;
        intakeMotor.setVelocity(0.0);
    }

    public State getCurrentState() { return currentState; }
    public double getCurrentAmps() { return intakeMotor.getCurrent(CurrentUnit.AMPS); }
    public double getActiveThreshold() { return getProportionalCurrentThreshold(intakeMotor.getVelocity()); }
}
