package frc.robot.motors;

import com.ctre.phoenix6.configs.TalonFXConfiguration;
import com.ctre.phoenix6.hardware.TalonFX;

/**
 * A CTRE TalonFX motor controller.
 */
public interface TalonBaseMotor extends BrushlessMotor<TalonFX, TalonFXConfiguration> {
}
