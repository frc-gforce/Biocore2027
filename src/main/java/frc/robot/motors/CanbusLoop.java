package frc.robot.motors;

/**
 * The CAN buses a motor can be on: the roboRIO's built-in bus, or a CANivore.
 * {@link #value} is the bus name passed to the CTRE libraries.
 */
public enum CanbusLoop {
    rio("rio"),
    canivore("canivore");

    public final String value;

    CanbusLoop(String value) {
        this.value = value;
    }
}
