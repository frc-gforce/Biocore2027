package frc.robot.motors;

import com.ctre.phoenix6.configs.TalonFXConfiguration;
import com.ctre.phoenix6.hardware.TalonFX;

/** A {@link BrushlessMotor} for CTRE Talon FX motor controllers. */
public interface TalonBaseMotor extends BrushlessMotor<TalonFX, TalonFXConfiguration> {
}
