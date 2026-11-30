package frc.robot.subsystems.backintake;

import frc.robot.motors.BaseMotor;
import frc.robot.subsystems.GenericSubsystem;
import org.littletonrobotics.junction.Logger;

/**
 * The intake on the back of the robot.
 * <p>
 * It has two parts, each driven by a left and a right motor:
 * <ul>
 *   <li>Rollers that pull balls in ({@link #intake()}).</li>
 *   <li>An arm that lowers (opens) and raises (closes) the intake ({@link #openIntake()}, {@link #closeIntake()}).</li>
 * </ul>
 * The left motors follow the right motors (inverted), so we only command the right motors.
 */
@SuppressWarnings("rawtypes")
public class BackIntake extends GenericSubsystem {

    private final BaseMotor leftIntakeMotor;
    private final BaseMotor rightIntakeMotor;
    private final BaseMotor openIntakeMotorLeft;
    private final BaseMotor openIntakeMotorRight;

    public BackIntake(BackIntakeConstants constants, BaseMotor leftIntakeMotor, BaseMotor rightIntakeMotor, BaseMotor openIntakeMotorLeft, BaseMotor openIntakeMotorRight) {
        super(constants.logPath());
        this.leftIntakeMotor = leftIntakeMotor;
        this.rightIntakeMotor = rightIntakeMotor;
        this.openIntakeMotorLeft = openIntakeMotorLeft;
        this.openIntakeMotorRight = openIntakeMotorRight;

        // The motors on each side face opposite directions, so the followers are inverted.
        leftIntakeMotor.follow(rightIntakeMotor, true);
        openIntakeMotorLeft.follow(openIntakeMotorRight, true);
    }

    /** Starts lowering the intake arm. */
    public void openIntake() {
        openIntakeMotorRight.setSpeed(0.2);
    }

    public void stopOpenIntake() {
        openIntakeMotorRight.setSpeed(0);
    }

    /** Starts raising the intake arm. */
    public void closeIntake() {
        openIntakeMotorRight.setSpeed(-0.5);
    }

    public void stopCloseIntake() {
        openIntakeMotorRight.setSpeed(0);
    }

    /** Spins the rollers inwards to collect balls. */
    public void intake() {
        rightIntakeMotor.setSpeed(0.5);
    }

    /** Stops the rollers. */
    public void stopIntake() {
        rightIntakeMotor.setSpeed(0);
    }

    /** Spins the rollers outwards to push balls out of the robot. */
    public void emptying() {
        rightIntakeMotor.setSpeed(-0.5);
    }

    @Override
    protected void subsystemPeriodic() {
        Logger.recordOutput("OpenIntakeMotor", openIntakeMotorRight.getSpeed());
    }
}
