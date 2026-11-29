package frc.robot.motors;

/**
 * PID and feedforward gains for closed-loop motor control.
 *
 * @param p Proportional gain
 * @param i Integral gain
 * @param d Derivative gain
 * @param s Static feedforward - the voltage needed to start moving
 * @param v Velocity feedforward
 * @param a Acceleration feedforward
 * @param g Gravity feedforward
 */
public record PID(
        double p,
        double i,
        double d,
        double s,
        double v,
        double a,
        double g
) {
}
