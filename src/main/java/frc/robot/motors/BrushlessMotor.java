package frc.robot.motors;

import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.units.measure.AngularVelocity;

/**
 * A motor with an encoder that supports closed-loop (PID) velocity and position control.
 *
 * @param <T> Motor type
 * @param <CT> Configurator type
 */
public interface BrushlessMotor<T, CT> extends BaseMotor<T, CT> {
    /**
     * Spins the motor at the given velocity using the PID gains.
     */
    void setVelocity(AngularVelocity velocity);

    /**
     * Turns the motor to the given position using the PID gains.
     */
    void setPosition(Rotation2d position);

    /**
     * Stops the motor.
     */
    void stop();

    /**
     * @return The current velocity of the motor.
     */
    AngularVelocity getVelocity();

    /**
     * @return The current position of the motor.
     */
    Rotation2d getPosition();

    /**
     * Sets the PID and feedforward gains used by {@link #setVelocity} and {@link #setPosition}.
     */
    void setPID(PID pid);
}
