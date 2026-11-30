package frc.robot.motors;

import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.units.measure.AngularVelocity;

/**
 * A motor with a built-in encoder and closed-loop control (e.g. a Talon FX / Kraken).
 * Adds velocity and position control on top of {@link BaseMotor}.
 *
 * @param <T> Motor type
 * @param <CT> Configurator type
 */
public interface BrushlessMotor<T, CT> extends BaseMotor<T, CT>{
    /** Spins the motor at the given velocity, using the PID set with {@link #setPID(PID)}. */
    void setVelocity(AngularVelocity velocity);

    /** Moves the motor to the given position, using the PID set with {@link #setPID(PID)}. */
    void setPosition(Rotation2d position);

    /** Stops the motor. */
    void stop();

    /** @return The current velocity measured by the encoder. */
    AngularVelocity getVelocity();

    /** @return The current position measured by the encoder. */
    Rotation2d getPosition();

    /** Sets the closed-loop gains used by {@link #setVelocity} and {@link #setPosition}. */
    void setPID(PID pid);
}
