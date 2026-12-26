
package com.epra.epralib.ftclib.movement;

import com.qualcomm.robotcore.hardware.VoltageSensor;

import java.util.Map;
import java.util.concurrent.ConcurrentHashMap;

/**
 * Fluent configuration for encoder-feedback motor speed compensation.
 *
 * <p>Call {@link #update()} repeatedly from the OpMode control loop. The usual
 * {@code PIDController.update()} method also calls this automatically.</p>
 */
public final class AutoAdjust {
    private static final Map<String, MotorController> MOTORS = new ConcurrentHashMap<>();
    private static final Map<String, Double> REFERENCE_VOLTAGES = new ConcurrentHashMap<>();
    private static volatile VoltageSensor voltageSensor;

    private AutoAdjust() { }

    static void register(MotorController motor) {
        MOTORS.put(motor.toString(), motor);
    }

    /**
     * Configures AutoAdjust for a MotorController by its configured ID/name.
     * Example: {@code AutoAdjust.AutoAdjust("shooter", true).basespeed(25);}
     */
    public static Settings AutoAdjust(String motorName, boolean enabled) {
        MotorController motor = MOTORS.get(motorName);
        if (motor == null) {
            throw new IllegalArgumentException("No MotorController registered with name: " + motorName);
        }
        motor.setAutoAdjust(enabled);
        if (!enabled) REFERENCE_VOLTAGES.remove(motorName);
        return new Settings(motor);
    }

    /** More conventionally-named alias for {@link #AutoAdjust(String, boolean)}. */
    public static Settings configure(String motorName, boolean enabled) {
        return AutoAdjust(motorName, enabled);
    }

    /**
     * Supplies the robot battery voltage sensor for voltage compensation.
     * Pass {@code hardwareMap.voltageSensor.iterator().next()} during OpMode init.
     * Encoder feedback still works when no voltage sensor is supplied.
     */
    public static void setVoltageSensor(VoltageSensor sensor) {
        voltageSensor = sensor;
        REFERENCE_VOLTAGES.clear();
    }

    /** Updates every enabled AutoAdjust motor. Call once per OpMode loop. */
    public static void update() { updateAll(); }

    static void updateAll() {
        VoltageSensor sensor = voltageSensor;
        double voltage = Double.NaN;
        if (sensor != null) {
            try { voltage = sensor.getVoltage(); }
            catch (RuntimeException ignored) { voltage = Double.NaN; }
        }

        for (Map.Entry<String, MotorController> entry : MOTORS.entrySet()) {
            MotorController motor = entry.getValue();
            if (!motor.isAutoAdjustEnabled()) continue;

            double scale = 1.0;
            if (Double.isFinite(voltage) && voltage > 1.0) {
                Double reference = REFERENCE_VOLTAGES.putIfAbsent(entry.getKey(), voltage);
                if (reference == null) reference = voltage;
                scale = reference / voltage;
            }
            motor.updateAutoAdjust(scale);
        }
    }

    /** Fluent settings returned by {@link #AutoAdjust(String, boolean)}. */
    public static final class Settings {
        private final MotorController motor;
        private Settings(MotorController motor) { this.motor = motor; }

        /**
         * Sets initial motor power as a percentage (0-100). For example, 25
         * starts the motor at 0.25 power and then maintains the measured speed.
         */
        public Settings basespeed(double percent) {
            motor.setAutoAdjustBaseSpeed(percent);
            return this;
        }

        /** Sets the closed-loop target in motor RPM instead of encoder ticks/second. */
        public Settings targetRpm(double rpm) {
            motor.setAutoAdjustTargetRpm(rpm);
            return this;
        }
    }
}
