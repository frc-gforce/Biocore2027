package frc.robot.subsystems.intakexshooter;

import edu.wpi.first.units.Units;
import edu.wpi.first.units.measure.AngularVelocity;
import frc.robot.motors.BrushlessMotor;
import frc.robot.subsystems.GenericSubsystem;
import org.littletonrobotics.junction.Logger;

/**
 * Controls the ball collecting and shooting mechanisms
 * <br>
 * The motor runs in closed-loop velocity control, so speeds are given in RPM.
 *
 * @param <T> Motor type
 */
@SuppressWarnings("rawtypes")
public class IntakeXShooter<T extends BrushlessMotor> extends GenericSubsystem {
    private final IntakeXShooterConstants constants;
    private final T motor;

    /**
     * Controls the ball collecting and shooting mechanisms
     *
     * @param constants The constants used in the system
     * @param motor     The motor used in the system
     */
    public IntakeXShooter(IntakeXShooterConstants constants, T motor) {
        super(constants.logPath());
        this.constants = constants;
        this.motor = motor;
    }

    /**
     * Sets the speed of the motor. A speed of 0 stops the motor (lets it coast) instead of
     * actively holding 0 RPM.
     *
     * @param speed The speed to set the motor to in RPM
     */
    public void setMotorSpeed(double speed) {
        if (speed != 0) {
            motor.setVelocity(AngularVelocity.ofRelativeUnits(speed, Units.RPM));
        } else {
            motor.stop();
        }
    }

    /**
     * Returns the current speed of the motor
     *
     * @return current speed in RPM
     */
    public double getCurrentSpeed() {
        return motor.getVelocity().in(Units.RPM);
    }

    @Override
    protected void subsystemPeriodic() {
        Logger.recordOutput(constants.speedLogPath(), motor.getVelocity().in(Units.RPM));
    }
}
