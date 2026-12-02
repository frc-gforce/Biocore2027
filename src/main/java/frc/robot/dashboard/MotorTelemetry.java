package frc.robot.dashboard;

import com.ctre.phoenix6.BaseStatusSignal;
import com.ctre.phoenix6.StatusSignal;
import com.ctre.phoenix6.hardware.TalonFX;
import com.revrobotics.REVLibError;
import com.revrobotics.spark.SparkBase;

/**
 * Reads output, speed, current and temperature from one motor controller, whatever brand it is.
 * Used by {@link GForceDashboard} to fill the "Motors" table on the dashboard.
 */
public abstract class MotorTelemetry {
    public final String name;

    public double output;      // -1..1
    public double rpm;
    public double current;     // amps (supply)
    public double temperature; // °C
    public boolean connected;

    protected MotorTelemetry(String name) {
        this.name = name;
    }

    /** Reads fresh values from the controller. */
    public abstract void update();

    /**
     * Creates the right reader for a raw controller object.
     *
     * @param name   name shown on the dashboard
     * @param motor  a {@link TalonFX} or a REV {@link SparkBase} (e.g. from {@code BaseMotor.getMotor()})
     * @return the reader, or {@code null} if the controller type is not supported
     */
    public static MotorTelemetry of(String name, Object motor) {
        if (motor instanceof TalonFX talon) {
            return new Talon(name, talon);
        }
        if (motor instanceof SparkBase spark) {
            return new Spark(name, spark);
        }
        return null;
    }

    /** CTRE Talon FX (Kraken / Falcon). */
    private static final class Talon extends MotorTelemetry {
        private final TalonFX motor;
        private final StatusSignal<?> velocity;
        private final StatusSignal<?> supplyCurrent;
        private final StatusSignal<?> temp;
        private final StatusSignal<?> duty;

        Talon(String name, TalonFX motor) {
            super(name);
            this.motor = motor;
            velocity = motor.getVelocity(false);
            supplyCurrent = motor.getSupplyCurrent(false);
            temp = motor.getDeviceTemp(false);
            duty = motor.getDutyCycle(false);
        }

        @Override
        public void update() {
            // Non-blocking: just takes the latest values the Talon already sent on the CAN bus.
            BaseStatusSignal.refreshAll(velocity, supplyCurrent, temp, duty);
            rpm = velocity.getValueAsDouble() * 60.0;
            current = supplyCurrent.getValueAsDouble();
            temperature = temp.getValueAsDouble();
            output = duty.getValueAsDouble();
            connected = motor.isConnected();
        }
    }

    /** REV Spark MAX / Spark Flex. */
    private static final class Spark extends MotorTelemetry {
        private final SparkBase motor;

        Spark(String name, SparkBase motor) {
            super(name);
            this.motor = motor;
        }

        @Override
        public void update() {
            output = motor.getAppliedOutput();
            current = motor.getOutputCurrent();
            temperature = motor.getMotorTemperature();
            rpm = motor.getEncoder().getVelocity();
            connected = motor.getLastError() == REVLibError.kOk;
        }
    }
}
