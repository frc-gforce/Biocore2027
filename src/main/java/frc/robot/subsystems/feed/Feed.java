package frc.robot.subsystems.feed;

import frc.robot.motors.BaseMotor;
import frc.robot.subsystems.GenericSubsystem;
import org.littletonrobotics.junction.Logger;

/**
 * Moves balls inside the robot, between the intake and the shooter.
 * <p>
 * It has two motors: the feed motor and the conveyor motor.
 * The speed values in the methods below were found by testing on the robot.
 *
 * @param <T> Motor type
 */
@SuppressWarnings("rawtypes")
public class Feed<T extends BaseMotor> extends GenericSubsystem {

    private final T motor;
    private final T conveyorMotor;
    private final FeedConstants constants;
    /** Whether the feed motor is on. Used by {@link #toggleActivation()}. */
    private Boolean motorActive = false;

    /**
     * Controls the feed mechanisms
     * @param constants The constants for the feed subsystem
     * @param motor The feed motor
     * @param conveyorMotor The conveyor motor
     */
    public Feed(FeedConstants constants, T motor, T conveyorMotor) {
        super(constants.logPath());
        this.motor = motor;
        this.constants = constants;
        this.conveyorMotor = conveyorMotor;
    }

    @Override
    protected void subsystemPeriodic() {
        Logger.recordOutput(constants.speedLogPath(), motor.getSpeed());
        Logger.recordOutput(constants.speedLogPath() + "Conveyor", conveyorMotor.getSpeed());
    }

    /**
     * Returns the motor of the feed's subsystem
     * @return The motor
     */
    public T getFeedMotor() {
        return motor;
    }

    /**
     * Returns the conveyor motor
     * @return The conveyor motor
     */
    public T getConveyorMotor() {
        return conveyorMotor;
    }

    /**
     * Stops both motors.
     */
    public void stop() {
        motorActive = false;
        motor.setSpeed(0);
        conveyorMotor.setSpeed(0);
    }

    /**
     * Sets the conveyor motor and the feed motor to intake position
     */
    public void intake() {
        motor.setSpeed(0.9);
        conveyorMotor.setSpeed(0);
        motorActive = true;
    }

    /**
     * Runs the feed motor slowly while the back intake is opening.
     */
    public void openIntake() {
        motor.setSpeed(0.1);
    }

    /**
     * Runs the conveyor backwards to push balls out of the robot.
     */
    public void emptying() {
        motor.setSpeed(0.9);
        conveyorMotor.setSpeed(-0.8);
    }

    /**
     * Sets the conveyor motor and the feed motor to shoot position
     */
    public void shoot(){
        motor.setSpeed(-1);
        conveyorMotor.setSpeed(0.8);
        motorActive = true;
    }

    /**
     * Returns the speed to the feed motor
     * @return motor speed
     */
    public double getSpeed() {
        return motor.getSpeed();
    }

    /**
     * Turns the feed motor on if it is off, or off if it is on.
     */
    public void toggleActivation() {
        motorActive = !motorActive;
        if(motorActive) {
            motor.setSpeed(1);
        }else{
            motor.setSpeed(0);
        }
    }

    /**
     * Turns the feed motor on or off.
     * @param mode {@code true} to turn the motor on, {@code false} to turn it off
     */
    public void toggleActivation(Boolean mode){
        motorActive = mode;
        if(motorActive) {
            motor.setSpeed(1);
        }
        else {
            motor.setSpeed(0);
        }
    }
}
