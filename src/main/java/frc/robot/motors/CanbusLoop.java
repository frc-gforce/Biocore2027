package frc.robot.motors;

/**
 * The CAN buses a motor controller can be connected to.
 */
public enum CanbusLoop {
    /** The roboRIO's built-in CAN bus. */
    rio("rio"),
    /** A CTRE CANivore. */
    canivore("canivore");

    /** The bus name passed to the CTRE library. */
    public final String value;

    CanbusLoop(String value) {
        this.value = value;
    }
}
