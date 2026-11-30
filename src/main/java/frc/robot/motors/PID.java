package frc.robot.motors;

/**
 * Closed-loop gains for a motor controller.
 *
 * @param p Proportional gain
 * @param i Integral gain
 * @param d Derivative gain
 * @param s Static feedforward: output needed to overcome friction
 * @param v Velocity feedforward: output per unit of target velocity
 * @param a Acceleration feedforward: output per unit of target acceleration
 * @param g Gravity feedforward: output needed to hold against gravity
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
