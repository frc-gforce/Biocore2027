package frc.robot.motors;

import com.revrobotics.spark.SparkLowLevel.MotorType;

/**
 * Enumeration representing all the motors on the robot.
 * <br>
 * The swerve drive motors are not here - they are set in {@code src/main/deploy/swerve}.
 */
public enum Motors {
    SHOOT(10, "Shoot Motor", MotorType.kBrushless, MotorBrand.TALON_FX, false, CanbusLoop.rio),
    FEED(23, "Feed Motor", MotorType.kBrushed, MotorBrand.SPARK_MAX, true, CanbusLoop.rio),
    BACK_RIGHT_INTAKE(12, "Back Right Intake Motor", MotorType.kBrushless, MotorBrand.TALON_FX, false, CanbusLoop.rio),
    BACK_LEFT_INTAKE(11, "Back Left Intake Motor", MotorType.kBrushless, MotorBrand.TALON_FX, false, CanbusLoop.rio),
    OPEN_INTAKE_RIGHT(10, "Open Intake Motor Right", MotorType.kBrushless, MotorBrand.TALON_FX, false, CanbusLoop.rio),
    OPEN_INTAKE_LEFT(9, "Open Intake Motor Left", MotorType.kBrushless, MotorBrand.TALON_FX, false, CanbusLoop.rio),
    CONVEYOR_LEFT(13, "Conveyor Motor Left", MotorType.kBrushed, MotorBrand.SPARK_MAX, false, CanbusLoop.rio),
    CONVEYOR_RIGHT(14, "Conveyor Motor Right", MotorType.kBrushed, MotorBrand.TALON_FX, true, CanbusLoop.rio);

    /** CAN ID of the motor controller. */
    public final int id;
    /** Human-readable name. */
    public final String name;
    /** Brushed or brushless. Only used by SPARK MAX controllers. */
    public final MotorType type;
    /** Which motor controller this is. */
    public final MotorBrand brand;
    /** {@code true} to reverse the motor's direction. */
    public final boolean inverted;
    /** Which CAN bus the controller is on. */
    public final CanbusLoop canbusLoop;

    Motors(int id, String name, MotorType type, MotorBrand brand, boolean inverted, CanbusLoop canbusLoop) {
        this.id = id;
        this.name = name;
        this.type = type;
        this.brand = brand;
        this.inverted = inverted;
        this.canbusLoop = canbusLoop;
    }
}
