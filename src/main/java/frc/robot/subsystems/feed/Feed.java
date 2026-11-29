package frc.robot.subsystems.feed;

import frc.robot.motors.BaseMotor;
import frc.robot.subsystems.GenericSubsystem;
import org.littletonrobotics.junction.Logger;

/**
 * Moves the balls inside the robot, from the intake to the shooter.
 * <br>
 * It has two motors: the feed motor and the conveyor motor.
 */
@SuppressWarnings("rawtypes")
public class Feed extends GenericSubsystem {
    private final BaseMotor feedMotor;
    private final BaseMotor conveyorMotor;
    private final FeedConstants constants;

    /**
     * Controls the feed mechanisms
     * @param constants The constants for the feed subsystem
     * @param feedMotor The feed motor
     * @param conveyorMotor The conveyor motor
     */
    public Feed(FeedConstants constants, BaseMotor feedMotor, BaseMotor conveyorMotor) {
        super(constants.logPath());
        this.feedMotor = feedMotor;
        this.conveyorMotor = conveyorMotor;
        this.constants = constants;
    }

    @Override
    protected void subsystemPeriodic() {
        Logger.recordOutput(constants.speedLogPath(), feedMotor.getSpeed());
        Logger.recordOutput(constants.speedLogPath() + "Conveyor", conveyorMotor.getSpeed());
    }

    /**
     * Stops both motors.
     */
    public void stop() {
        feedMotor.setSpeed(0);
        conveyorMotor.setSpeed(0);
    }

    /**
     * Sets the conveyor motor and the feed motor to intake position
     */
    public void intake() {
        feedMotor.setSpeed(0.9);
        conveyorMotor.setSpeed(0);
    }

    /**
     * Runs the feed motor slowly while the intake opens. The conveyor is not changed.
     */
    public void openIntake() {
        feedMotor.setSpeed(0.1);
    }

    /**
     * Runs both motors in the opposite direction from shooting, to empty the robot.
     */
    public void emptying() {
        feedMotor.setSpeed(0.9);
        conveyorMotor.setSpeed(0.5);
    }

    /**
     * Sets the conveyor motor and the feed motor to shoot position
     */
    public void shoot() {
        feedMotor.setSpeed(-1);
        conveyorMotor.setSpeed(-0.5);
    }
}
