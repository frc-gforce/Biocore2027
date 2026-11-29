package frc.robot.subsystems.backintake;

import frc.robot.motors.BaseMotor;
import frc.robot.subsystems.GenericSubsystem;
import org.littletonrobotics.junction.Logger;

/**
 * The intake on the back of the robot.
 * <br>
 * It has two parts:
 * <ul>
 *     <li>Rollers that pull the balls in.</li>
 *     <li>An arm that opens (lowers) and closes (raises) the intake.</li>
 * </ul>
 * Each part has a left and a right motor. The left motor follows the right one (inverted),
 * so we only send commands to the right motors.
 */
@SuppressWarnings("rawtypes")
public class BackIntake extends GenericSubsystem {
    /** Speed (-1 to 1) of the rollers when intaking. Negative is used for emptying. */
    private static final double ROLLER_SPEED = 0.5;
    private static final double OPEN_SPEED = 0.2;
    private static final double CLOSE_SPEED = -0.5;

    private final BaseMotor rollerMotor;
    private final BaseMotor armMotor;

    /**
     * @param constants            The constants for the back intake.
     * @param leftIntakeMotor      Left roller motor (follows the right one).
     * @param rightIntakeMotor     Right roller motor.
     * @param openIntakeMotorLeft  Left arm motor (follows the right one).
     * @param openIntakeMotorRight Right arm motor.
     */
    @SuppressWarnings("unchecked")
    public BackIntake(BackIntakeConstants constants, BaseMotor leftIntakeMotor, BaseMotor rightIntakeMotor, BaseMotor openIntakeMotorLeft, BaseMotor openIntakeMotorRight) {
        super(constants.logPath());
        this.rollerMotor = rightIntakeMotor;
        this.armMotor = openIntakeMotorRight;

        // The motors on each side face opposite directions, so the followers are inverted.
        leftIntakeMotor.follow(rightIntakeMotor, true);
        openIntakeMotorLeft.follow(openIntakeMotorRight, true);
    }

    /** Starts lowering the intake. */
    public void openIntake() {
        armMotor.setSpeed(OPEN_SPEED);
    }

    /** Starts raising the intake. */
    public void closeIntake() {
        armMotor.setSpeed(CLOSE_SPEED);
    }

    /** Stops the intake arm (after opening or closing). */
    public void stopIntakeArm() {
        armMotor.setSpeed(0);
    }

    /** Spins the rollers to pull balls in. */
    public void intake() {
        rollerMotor.setSpeed(ROLLER_SPEED);
    }

    /** Spins the rollers backwards to push balls out. */
    public void emptying() {
        rollerMotor.setSpeed(-ROLLER_SPEED);
    }

    /** Stops the rollers. */
    public void stopIntake() {
        rollerMotor.setSpeed(0);
    }

    @Override
    protected void subsystemPeriodic() {
        Logger.recordOutput("OpenIntakeMotor", armMotor.getSpeed());
    }
}
