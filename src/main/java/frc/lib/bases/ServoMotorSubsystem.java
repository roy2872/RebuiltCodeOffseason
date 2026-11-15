package frc.lib.bases;

import static edu.wpi.first.units.Units.Amps;
import static edu.wpi.first.units.Units.Rotation;
import static edu.wpi.first.units.Units.Rotations;
import static edu.wpi.first.units.Units.RotationsPerSecond;
import static edu.wpi.first.units.Units.Seconds;
import static edu.wpi.first.units.Units.Volts;

import edu.wpi.first.units.BaseUnits;
import edu.wpi.first.units.Units;
import edu.wpi.first.units.measure.Angle;
import edu.wpi.first.units.measure.AngularVelocity;
import edu.wpi.first.units.measure.Current;
import edu.wpi.first.units.measure.Time;
import edu.wpi.first.units.measure.Voltage;
import edu.wpi.first.wpilibj.DriverStation;
import edu.wpi.first.wpilibj.Timer;
import edu.wpi.first.wpilibj2.command.*;
import frc.lib.io.MotorIO;
import frc.lib.io.MotorIO.Setpoint;
import frc.lib.util.DelayedBoolean;
import frc.lib.util.Util;
import org.littletonrobotics.junction.Logger;

/**
 * Base subsystem for any subsystem that uses motors and requires precise position control.
 *
 * @param <C> The configuration class type (e.g., SparkMaxConfig or TalonFXConfiguration).
 * @param <IO> The generic MotorIO interface managing that configuration.
 */
public class ServoMotorSubsystem<C, IO extends MotorIO<C>> extends MotorSubsystem<C, IO> {
    protected final Angle epsilonThreshold;

    // Variables for handling homing logic
    protected boolean isHomingSubsystem;
    private ServoHomingConfig homingConfig;
    private boolean mHoming = false;
    private boolean mNeedsToHome = true;
    private boolean mHomingFailed = false;
    private double mHomingStartTime = 0.0;
    private DelayedBoolean mHomingDelay;

    // Stall protection, off unless the subsystem enables it
    private StallProtectionConfig stallConfig = null;
    private DelayedBoolean mStallDelay;

    /**
     * Creates a *non-homing* ServoMotorSubsystem with a MotorIO, name for telemetry, and threshold for differences in measurement.
     *
     * @param io MotorIO for the subsystem.
     * @param name Name for telemetry.
     * @param epsilonThreshold Acceptable error range for position.
     * @param tuningMode Boolean determining whether the user wants to enable tuning on the fly.
     */
    public ServoMotorSubsystem(IO io, String name, Angle epsilonThreshold, boolean tuningMode) {
        super(io, name, tuningMode);
        this.isHomingSubsystem = false;
        this.epsilonThreshold = epsilonThreshold;
    }

    public ServoMotorSubsystem(IO io, String name, Angle epsilonThreshold) {
        this(io, name, epsilonThreshold, false);
    }

    /**
     * Creates a *homing* ServoMotorSubsystem with a MotorIO, name for telemetry, and threshold for differences in measurement.
     *
     * @param io MotorIO for the subsystem.
     * @param name Name for telemetry.
     * @param epsilonThreshold Acceptable error range for position.
     * @param tuningMode Boolean determining whether the user wants to enable tuning on the fly.
     * @param config Homing configuration.
     */
    public ServoMotorSubsystem(
            IO io, String name, Angle epsilonThreshold, boolean tuningMode, ServoHomingConfig config) {
        this(io, name, epsilonThreshold, tuningMode);
        this.isHomingSubsystem = true;
        homingConfig = config;
        mHomingDelay = new DelayedBoolean(0.0, homingConfig.kStallTime.in(Units.Seconds));
    }

    public ServoMotorSubsystem(IO io, String name, Angle epsilonThreshold, ServoHomingConfig config) {
        this(io, name, epsilonThreshold, false, config);
    }

    @Override
    public void periodic() {
        super.periodic();
        if (isHomingSubsystem) {
            updateHoming();
        }
        if (stallConfig != null) {
            updateStallProtection();
        }
        if (isHomingSubsystem) {
            Logger.recordOutput(name + "/Homing/Active", mHoming);
            Logger.recordOutput(name + "/Homing/NeedsToHome", mNeedsToHome);
            Logger.recordOutput(name + "/Homing/Failed", mHomingFailed);
        }
    }

    /**
     * Drives into the home hard stop and zeroes there. The stop only counts as found when the motor
     * pushes hard (current at least kHomedCurrent) without moving (velocity at most
     * kSetHomedVelocity) for kStallTime. Free motion never matches (it moves at low current), and the
     * standstill at the start of the move is skipped by waiting kSpinUpTime first. A stall farther
     * than kMaxHomingError from home, or no stall within kHomingTimeout, fails homing: the motor goes
     * neutral without zeroing instead of pushing forever.
     */
    private void updateHoming() {
        double now = Timer.getFPGATimestamp();
        if (!mHoming && mNeedsToHome && setpointNearHome() && nearHomingLocation()) {
            startHoming(now);
        }
        if (!mHoming) {
            return;
        }
        // Disabled: the motor gives no output, so the timers start over once enabled again
        if (!DriverStation.isEnabled()) {
            mHomingStartTime = now;
            mHomingDelay.update(now, false);
            return;
        }
        io.applySetpoint(Setpoint.withVoltageSetpoint(homingConfig.kHomingVoltage));

        double elapsed = now - mHomingStartTime;
        boolean stalled = elapsed > homingConfig.kSpinUpTime.in(Units.Seconds)
                && isStalled(homingConfig.kHomedCurrent, homingConfig.kSetHomedVelocity);
        if (mHomingDelay.update(now, stalled)) {
            if (nearPosition(homingConfig.kHomePosition, homingConfig.kMaxHomingError)) {
                setCurrentPosition(homingConfig.kHomePosition);
                // Also ends homing and turns the soft limits back on
                applySetpoint(Setpoint.withMotionMagicSetpoint(homingConfig.kHomePosition));
                mNeedsToHome = false;
            } else {
                failHoming("stalled too far from home, at " + getPosition().in(io.unitType));
            }
        } else if (elapsed > homingConfig.kHomingTimeout.in(Units.Seconds)) {
            failHoming("no hard stop found within " + homingConfig.kHomingTimeout.in(Units.Seconds) + " s");
        }
    }

    private void startHoming(double now) {
        mHoming = true;
        mHomingFailed = false;
        mHomingStartTime = now;
        mHomingDelay = new DelayedBoolean(now, homingConfig.kStallTime.in(Units.Seconds));
        useSoftLimits(false);
    }

    /** Stops homing without zeroing and leaves the motor neutral. */
    private void failHoming(String reason) {
        mHoming = false;
        mHomingFailed = true;
        // Straight to the IO, a neutral setpoint is not near home so homing does not restart
        io.applySetpoint(Setpoint.withNeutralSetpoint());
        useSoftLimits(true);
        DriverStation.reportWarning(name + " homing failed: " + reason, false);
    }

    /**
     * Catches the motor pushing into something in position control: a hard stop the encoder has
     * drifted away from, or a jam. When it is far from its setpoint, pushing hard and not moving for
     * kStallTime, it stops fighting. Heading home on a homing subsystem it re-homes, otherwise it
     * holds where it stopped.
     */
    private void updateStallProtection() {
        double now = Timer.getFPGATimestamp();
        boolean fighting = !mHoming
                && DriverStation.isEnabled()
                && getSetpoint().mode.isPositionControl()
                // Holding near the setpoint only pushes lightly, that is not a stall
                && Math.abs(getSetpointDoubleInUnits() - getPosition().in(io.unitType))
                        > epsilonThreshold.in(io.unitType)
                && isStalled(stallConfig.kStallCurrent, stallConfig.kStallVelocity);
        if (!mStallDelay.update(now, fighting)) {
            return;
        }
        mStallDelay = new DelayedBoolean(now, stallConfig.kStallTime.in(Units.Seconds));
        double stalledAt = getPosition().in(io.unitType);
        Logger.recordOutput(name + "/StallProtection/LastStallPosition", stalledAt);
        Logger.recordOutput(name + "/StallProtection/LastStallTime", now);
        if (isHomingSubsystem && setpointNearHome()) {
            // Pinned on the home stop while the encoder reads elsewhere: homing checks it and re-zeroes
            startHoming(now);
        } else {
            applySetpoint(Setpoint.withMotionMagicSetpoint(getPosition()));
            DriverStation.reportWarning(name + " stalled, holding at " + stalledAt, false);
        }
    }

    /** True when the motor draws at least the given current while moving no faster than the given velocity. */
    private boolean isStalled(Current minCurrent, AngularVelocity maxVelocity) {
        return Math.abs(getStatorCurrent().in(Amps)) >= minCurrent.in(Amps)
                && Math.abs(getVelocity().in(RotationsPerSecond)) <= maxVelocity.in(RotationsPerSecond);
    }

    /**
     * Turns on stall protection. Call once from the constructor.
     *
     * @param config When the motor counts as stalled.
     */
    protected void enableStallProtection(StallProtectionConfig config) {
        stallConfig = config;
        mStallDelay = new DelayedBoolean(0.0, config.kStallTime.in(Units.Seconds));
    }

    /** True while driving into the home stop. */
    public boolean isHoming() {
        return mHoming;
    }

    /** True when the last homing attempt gave up without zeroing. */
    public boolean homingFailed() {
        return mHomingFailed;
    }

    /** True when the home stop was found and the subsystem has not been sent away from home since. */
    public boolean isHomed() {
        return isHomingSubsystem && !mNeedsToHome;
    }

    /**
     * Determines whether the currently set setpoint is near subsystem's home position.
     *
     * @return True if setpoint is near the home position, false if not.
     */
    public boolean setpointNearHome() {
        return getSetpoint().mode.isPositionControl()
                && Util.epsilonEquals(
                        getSetpointDoubleInUnits(),
                        homingConfig.kHomePosition.in(io.unitType),
                        epsilonThreshold.in(io.unitType));
    }

    /**
     * Determines whether the subsystem is near it's homing position.
     *
     * @return True if currently near home position, false if not.
     */
    public boolean nearHomingLocation() {
        return nearPosition(homingConfig.kHomePosition);
    }

    /**
     * Determines whether the subsystem is near it's position setpoint.
     *
     * @return True if currently near setpoint, false if not. Returns false if not in position control.
     */
    public boolean nearPositionSetpoint() {
        return (getSetpoint().mode.isPositionControl()) && nearPosition(getPosition());
    }

    /**
     * Gets the current setpoint value of the MotorIO using units of the MotorIO.
     *
     * @return Setpoint in mechanism units.
     */
    public double getSetpointDoubleInUnits() {
        return io.getSetpointDoubleInUnits();
    }

    /**
     * Determines whether the subsystem is near a given position.
     *
     * @param mechanismPosition Position to compare to.
     * @return True if near provided position, false if not.
     */
    public boolean nearPosition(Angle mechanismPosition) {
        return Util.epsilonEquals(
                getPosition().in(BaseUnits.AngleUnit),
                mechanismPosition.in(BaseUnits.AngleUnit),
                epsilonThreshold.in(BaseUnits.AngleUnit));
    }

    /**
     * Determines whether the subsystem is near a given position.
     *
     * @param mechanismPosition Position to compare to.
     * @param epsilon Acceptable error range for position
     * @return True if near provided position, false if not.
     */
    public boolean nearPosition(Angle mechanismPosition, Angle epsilon) {
        return Util.epsilonEquals(
                getPosition().in(BaseUnits.AngleUnit),
                mechanismPosition.in(BaseUnits.AngleUnit),
                epsilon.in(BaseUnits.AngleUnit));
    }

    /**
     * Applies a setpoint to the MotorIO. Explicitly accepts Angle sets to maintain type safety.
     *
     * @param setpoint Setpoint to apply.
     */
    @SuppressWarnings("unchecked")
    @Override
    public void applySetpoint(Setpoint setpoint) {
        super.applySetpoint(setpoint);
        if (isHomingSubsystem) {
            if (mHoming) {
                mHoming = false;
                useSoftLimits(true);
            }
            if (!setpointNearHome()) {
                mNeedsToHome = true;
            }
        }
    }

    /**
     * Creates a Command that waits until the mechanism is near a given position.
     *
     * @param mechanismPosition Position to evaluate proximity to.
     * @return A wait command.
     */
    public Command waitForPositionCommand(Angle mechanismPosition) {
        return Commands.waitUntil(() -> nearPosition(mechanismPosition));
    }

    /**
     * Creates a Command that goes to a setpoint and then waits until the mechanism is the setpoint's position.
     *
     * @param setpoint Position Setpoint target configuration.
     * @return A new Command to apply setpoint and wait.
     */
    public Command setpointCommandWithWait(Setpoint<Angle> setpoint) {
        return waitForPositionCommand(BaseUnits.AngleUnit.of(setpoint.baseUnits))
                .deadlineFor(setpointCommand(setpoint));
    }

    /**
     * Enables or disables soft limits.
     *
     * @param enable True to enable, soft to disable.
     */
    public void useSoftLimits(boolean enable) {
        io.useSoftLimits(enable);
    }

    /**
     * Sets neutral mode to brake or coast.
     *
     * @param wantsBrake True for brake, false for coast.
     */
    public void setNeutralBrake(boolean wantsBrake) {
        io.setNeutralBrake(wantsBrake);
    }

    /**
     * Sets the mechanism's current location as a given position.
     *
     * @param position the mechanism's position to set location as.
     */
    public void setCurrentPosition(Angle position) {
        io.setCurrentPosition(position);
    }

    /**
     * Configuration to make a homing ServoMotorSubsystem
     */
    public static class ServoHomingConfig {
        public Angle kHomePosition = Rotation.of(0);
        public Voltage kHomingVoltage = Volts.of(1.0);
        /** Longest homing may push before giving up. */
        public Time kHomingTimeout = Seconds.of(1.5);
        /** A stall only counts at or below this speed. */
        public AngularVelocity kSetHomedVelocity = RotationsPerSecond.of(0.5);
        /** A stall only counts at or above this current, so free motion is never taken for the stop. */
        public Current kHomedCurrent = Amps.of(10);
        /** How long the stall has to last. */
        public Time kStallTime = Seconds.of(0.15);
        /** Stalls are ignored this long after homing starts, while the motor is still speeding up. */
        public Time kSpinUpTime = Seconds.of(0.15);
        /** A stall farther than this from kHomePosition is not the home stop, so homing fails instead. */
        public Angle kMaxHomingError = Rotations.of(1.0);
    }

    /**
     * When the motor of a ServoMotorSubsystem counts as stalled for stall protection.
     */
    public static class StallProtectionConfig {
        public Current kStallCurrent = Amps.of(20);
        public AngularVelocity kStallVelocity = RotationsPerSecond.of(0.5);
        public Time kStallTime = Seconds.of(0.25);
    }
}
