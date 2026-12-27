/************************* PROJECT RON *************************/
/* Copyright (c) 2026 StuyPulse Robotics. All rights reserved. */
/* Use of this source code is governed by an MIT-style license */
/* that can be found in the repository LICENSE file.           */
/***************************************************************/
package com.stuypulse.robot.util.talonfx.config;

import static edu.wpi.first.units.Units.*;

import com.ctre.phoenix6.configs.CANcoderConfiguration;
import com.ctre.phoenix6.configs.MagnetSensorConfigs;
import com.ctre.phoenix6.hardware.CANcoder;
import com.ctre.phoenix6.signals.SensorDirectionValue;
import edu.wpi.first.units.measure.*;

/** Wrapper class for configuring CANCoder encoders */
public class CANCoderConfig {
    private final CANcoderConfiguration configuration = new CANcoderConfiguration();
    private final MagnetSensorConfigs magnetSensorConfigs = new MagnetSensorConfigs();

    /**
     * Applies this configuration to the specified CANcoder.
     *
     * @param encoder The CANcoder encoder to configure.
     */
    public void configure(CANcoder encoder) {
        CANcoderConfiguration defaultConfig = new CANcoderConfiguration();
        encoder.getConfigurator().apply(defaultConfig);

        encoder.getConfigurator().apply(configuration);
    }

    /**
     * Returns this configuration.
     *
     * @return The CANcoder configuration.
     */
    public CANcoderConfiguration getConfiguration() {
        return this.configuration;
    }

    // MAGNET SENSOR CONFIGS

    /**
     * Modifies this configuration's sensor direction.
     *
     * <p>The direction of the sensor to determine positive rotation, as seen facing the LED side of
     * the CANcoder.
     *
     * @param sensorDirection The direction to modify the sensor's rotation.
     * @return This instance of the class, for method chaining.
     */
    public CANCoderConfig withSensorDirection(SensorDirectionValue sensorDirection) {
        magnetSensorConfigs.withSensorDirection(sensorDirection);

        configuration.withMagnetSensor(magnetSensorConfigs);

        return this;
    }

    /**
     * Modifies this configuration's absolute sensor discontinuity point.
     *
     * @param discontinuityPointRotations The point in rotations where the sensor wraps around.
     * @return This instance of the class, for method chaining.
     */
    public CANCoderConfig withAbsoluteSensorDiscontinuityPoint(double discontinuityPointRotations) {
        magnetSensorConfigs.withAbsoluteSensorDiscontinuityPoint(discontinuityPointRotations);

        configuration.withMagnetSensor(magnetSensorConfigs);

        return this;
    }

    /**
     * Modifies this configuration's absolute sensor discontinuity point.
     *
     * @param discontinuityPoint The point where the sensor wraps around.
     * @return This instance of the class, for method chaining.
     */
    public CANCoderConfig withAbsoluteSensorDiscontinuityPoint(Angle discontinuityPoint) {
        return this.withAbsoluteSensorDiscontinuityPoint(discontinuityPoint.in(Rotations));
    }

    /**
     * Modifies this configuration's magnet offset.
     *
     * @param magnetOffsetRotations Offset applied to the sensor's magnet, with a max value of 1 and
     *     a minimum of -1 rotations.
     * @return This instance of the class, for method chaining.
     */
    public CANCoderConfig withMagnetOffset(double magnetOffsetRotations) {
        magnetSensorConfigs.withMagnetOffset(magnetOffsetRotations);

        configuration.withMagnetSensor(magnetSensorConfigs);

        return this;
    }

    /**
     * Modifies this configuration's magnet offset.
     *
     * @param magnetOffset Offset applied to the sensor's magnet, with a max value of 1 and a
     *     minimum of -1 rotations.
     * @return This instance of the class, for method chaining.
     */
    public CANCoderConfig withMagnetOffset(Angle magnetOffset) {
        return this.withMagnetOffset(magnetOffset.in(Rotations));
    }
}
