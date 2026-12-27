/************************* PROJECT RON *************************/
/* Copyright (c) 2026 StuyPulse Robotics. All rights reserved. */
/* Use of this source code is governed by an MIT-style license */
/* that can be found in the repository LICENSE file.           */
/***************************************************************/
package com.stuypulse.robot.util.talonfx.config;

import static edu.wpi.first.units.Units.*;

import com.ctre.phoenix6.configs.*;
import com.ctre.phoenix6.hardware.TalonFX;
import com.ctre.phoenix6.signals.*;
import edu.wpi.first.units.measure.*;

/** Wrapper class for configuring TalonFX motors */
public class TalonFXConfig {
    private final TalonFXConfiguration configuration = new TalonFXConfiguration();
    private final Slot0Configs slot0Configs = new Slot0Configs();
    private final Slot1Configs slot1Configs = new Slot1Configs();
    private final Slot2Configs slot2Configs = new Slot2Configs();
    private final MotorOutputConfigs motorOutputConfigs = new MotorOutputConfigs();
    private final ClosedLoopRampsConfigs closedLoopRampsConfigs = new ClosedLoopRampsConfigs();
    private final OpenLoopRampsConfigs openLoopRampsConfigs = new OpenLoopRampsConfigs();
    private final CurrentLimitsConfigs currentLimitsConfigs = new CurrentLimitsConfigs();
    private final FeedbackConfigs feedbackConfigs = new FeedbackConfigs();
    private final MotionMagicConfigs motionMagicConfigs = new MotionMagicConfigs();
    private final SoftwareLimitSwitchConfigs softwareLimitSwitchConfigs =
            new SoftwareLimitSwitchConfigs();
    private final ClosedLoopGeneralConfigs closedLoopGeneralConfigs =
            new ClosedLoopGeneralConfigs();
    private final VoltageConfigs voltageConfigs = new VoltageConfigs();
    private final TorqueCurrentConfigs torqueCurrentConfigs = new TorqueCurrentConfigs();

    private final double[] lastKP = new double[3];
    private final double[] lastKI = new double[3];
    private final double[] lastKD = new double[3];
    private final double[] lastKS = new double[3];
    private final double[] lastKV = new double[3];
    private final double[] lastKA = new double[3];

    /**
     * Applies this configuration to the specified TalonFX motor controller.
     *
     * @param motor The TalonFX motor controller to configure.
     */
    public void configure(TalonFX motor) {
        TalonFXConfiguration defaultConfig = new TalonFXConfiguration();
        motor.getConfigurator().apply(defaultConfig);

        motor.getConfigurator().apply(configuration);
    }

    /**
     * Returns this configuration.
     *
     * @return The TalonFX configuration.
     */
    public TalonFXConfiguration getConfiguration() {
        return this.configuration;
    }

    /**
     * Updates PID and feedforward gains for the specified slot if any values have changed since the
     * last update.
     *
     * @param motor The TalonFX to update.
     * @param slot The slot to apply the gains to.
     * @param kP Proportional gain
     * @param kI Integral gain
     * @param kD Derivative gain
     * @param kS Static feedforward gain
     * @param kV Velocity feedforward gain
     * @param kA Acceleration feedforward gain
     */
    public void updateGainsConfig(
            TalonFX motor,
            int slot,
            double kP,
            double kI,
            double kD,
            double kS,
            double kV,
            double kA) {
        if (slot != 0 && slot != 1 && slot != 2) {
            return;
        }

        final boolean changed =
                kP != lastKP[slot]
                        || kI != lastKI[slot]
                        || kD != lastKD[slot]
                        || kS != lastKS[slot]
                        || kV != lastKV[slot]
                        || kA != lastKA[slot];

        if (!changed) {
            return;
        }

        final SlotConfigs gainConfig =
                new SlotConfigs().withKP(kP).withKI(kI).withKD(kD).withKS(kS).withKV(kV).withKA(kA);

        gainConfig.SlotNumber = slot;

        motor.getConfigurator().apply(gainConfig);

        lastKP[slot] = kP;
        lastKI[slot] = kI;
        lastKD[slot] = kD;
        lastKS[slot] = kS;
        lastKV[slot] = kV;
        lastKA[slot] = kA;

        switch (slot) {
            case 0 -> motor.getConfigurator().refresh(this.getConfiguration().Slot0);
            case 1 -> motor.getConfigurator().refresh(this.getConfiguration().Slot1);
            case 2 -> motor.getConfigurator().refresh(this.getConfiguration().Slot2);
        }
    }

    // SLOT CONFIGS

    /**
     * Modifies this configuration's PID constants for the specified slot.
     *
     * @param kP Proportional gain
     * @param kI Derivative gain
     * @param kD Derivative gain
     * @param slot The slot to apply the gains to.
     * @return This instance of the class, for method chaining.
     */
    public TalonFXConfig withPIDConstants(double kP, double kI, double kD, int slot) {
        switch (slot) {
            case 0:
                slot0Configs.withKP(kP).withKI(kI).withKD(kD);
                configuration.withSlot0(slot0Configs);
                break;
            case 1:
                slot1Configs.withKP(kP).withKI(kI).withKD(kD);
                configuration.withSlot1(slot1Configs);
                break;
            case 2:
                slot2Configs.withKP(kP).withKI(kI).withKD(kD);
                configuration.withSlot2(slot2Configs);
                break;
        }
        return this;
    }

    /**
     * Modifies this configuration's feedforward gains for the specified slot.
     *
     * @param kS Static feedforward gain
     * @param kV Velocity feedforward gain
     * @param kA Acceleration feedforward gain
     * @param slot The slot to apply the gains to.
     * @return This instance of the class, for method chaining.
     */
    public TalonFXConfig withFFConstants(double kS, double kV, double kA, int slot) {
        return withFFConstants(kS, kV, kA, 0.0, slot);
    }

    /**
     * Modifies this configuration's feedforward constants for the specified slot, including the
     * gravity feedforward gain.
     *
     * @param kS Static feedforward gain
     * @param kV Velocity feedforward gain
     * @param kA Acceleration feedforward gain
     * @param kG Gravity feedforward gain
     * @param slot The slot to apply the gains to.
     * @return This instance of the class, for method chaining.
     */
    public TalonFXConfig withFFConstants(double kS, double kV, double kA, double kG, int slot) {
        switch (slot) {
            case 0 -> {
                slot0Configs.withKS(kS).withKV(kV).withKA(kA).withKG(kG);
                configuration.withSlot0(slot0Configs);
            }
            case 1 -> {
                slot1Configs.withKS(kS).withKV(kV).withKA(kA).withKG(kG);
                configuration.withSlot1(slot1Configs);
            }
            case 2 -> {
                slot2Configs.withKS(kS).withKV(kV).withKA(kA).withKG(kG);
                configuration.withSlot2(slot2Configs);
            }
        }
        return this;
    }

    /**
     * Modifies this configuration's static feedforward sign for the specified slot, which
     * determines how the sign of the static feedforward gain (kS) is calculated during position
     * closed-loop control.
     *
     * @param staticFeedforwardSign The method used to determine the sign of the static feedforward
     *     gain (kS).
     * @param slot Slot to apply the static feedforward sign to.
     * @return This instance of the class, for method chaining.
     */
    public TalonFXConfig withStaticFeedforwardSign(
            StaticFeedforwardSignValue staticFeedforwardSign, int slot) {
        switch (slot) {
            case 0 -> {
                slot0Configs.withStaticFeedforwardSign(staticFeedforwardSign);
                configuration.withSlot0(slot0Configs);
            }
            case 1 -> {
                slot1Configs.withStaticFeedforwardSign(staticFeedforwardSign);
                configuration.withSlot1(slot1Configs);
            }
            case 2 -> {
                slot2Configs.withStaticFeedforwardSign(staticFeedforwardSign);
                configuration.withSlot2(slot2Configs);
            }
        }

        return this;
    }

    /**
     * Modifies this configuration's gravity type for all three slots.
     *
     * @param gravityType The type of gravity feedforward to apply.
     * @return This instance of the class, for method chaining.
     */
    public TalonFXConfig withGravityType(GravityTypeValue gravityType) {
        slot0Configs.withGravityType(gravityType);
        slot1Configs.withGravityType(gravityType);
        slot2Configs.withGravityType(gravityType);

        configuration.withSlot0(slot0Configs);
        configuration.withSlot1(slot1Configs);
        configuration.withSlot2(slot2Configs);

        return this;
    }

    /**
     * Modifies this configuration's GainSchedErrorThreshold parameter, which is the position
     * closed-loop error threshold to apply gains scheduling.
     *
     * @param value Gains scheduling behavior, see {@link
     *     com.ctre.phoenix6.signals.GainSchedBehaviorValue}.
     * @param thresholdRotations The position closed-loop error threshold for gain scheduling in
     *     rotations.
     * @param slot Slot to apply gains scheduling behavior to.
     * @return This instance of the class, for method chaining.
     */
    public TalonFXConfig withGainSchedBehavior(
            GainSchedBehaviorValue value, double thresholdRotations, int slot) {
        closedLoopGeneralConfigs.withGainSchedErrorThreshold(thresholdRotations);
        configuration.withClosedLoopGeneral(closedLoopGeneralConfigs);

        switch (slot) {
            case 0 -> {
                slot0Configs.withGainSchedBehavior(value);
                configuration.withSlot0(slot0Configs);
            }
            case 1 -> {
                slot1Configs.withGainSchedBehavior(value);
                configuration.withSlot1(slot1Configs);
            }
            case 2 -> {
                slot2Configs.withGainSchedBehavior(value);
                configuration.withSlot2(slot2Configs);
            }
        }

        return this;
    }

    /**
     * Modifies this configuration's GainSchedErrorThreshold parameter, which is the position
     * closed-loop error threshold to apply gains scheduling.
     *
     * @param value Gains scheduling behavior, see {@link
     *     com.ctre.phoenix6.signals.GainSchedBehaviorValue}.
     * @param threshold The position closed-loop error threshold for gain scheduling.
     * @param slot Slot to apply gains scheduling behavior to.
     * @return This instance of the class, for method chaining.
     */
    public TalonFXConfig withGainSchedBehavior(
            GainSchedBehaviorValue value, Angle threshold, int slot) {
        return this.withGainSchedBehavior(value, threshold.in(Rotations), slot);
    }

    // MOTOR OUTPUT CONFIGS

    /**
     * Modifies this configuration's motor inversion.
     *
     * @param invertedValue The rotational direction considered positive motor output.
     * @return This instance of the class, for method chaining.
     */
    public TalonFXConfig withInvertedValue(InvertedValue invertedValue) {
        motorOutputConfigs.withInverted(invertedValue);

        configuration.withMotorOutput(motorOutputConfigs);

        return this;
    }

    /**
     * Modifies this configuration's neutral mode.
     *
     * @param neutralMode The behavior of the motor when no control requests are applied.
     * @return This instance of the class, for method chaining.
     */
    public TalonFXConfig withNeutralMode(NeutralModeValue neutralMode) {
        motorOutputConfigs.withNeutralMode(neutralMode);

        configuration.withMotorOutput(motorOutputConfigs);

        return this;
    }

    /**
     * Modifies this configuration's velocity filter's time constant.
     *
     * @param filterTimeSeconds The configurable time constant in seconds of the Kalman velocity
     *     filter.
     * @return Itself for method-chaining
     */
    public TalonFXConfig withVelocityTimeFilter(double filterTimeSeconds) {
        feedbackConfigs.withVelocityFilterTimeConstant(filterTimeSeconds);

        configuration.withFeedback(feedbackConfigs);

        return this;
    }

    /**
     * Modifies this configuration's velocity filter's time constant.
     *
     * @param filterTime The configurable time constant of the Kalman velocity filter.
     * @return Itself for method-chaining
     */
    public TalonFXConfig withVelocityTimeFilter(Time filterTime) {
        return this.withVelocityTimeFilter(filterTime.in(Seconds));
    }

    // RAMP RATE CONFIGS

    /**
     * Modifies this configuration's open and closed loop ramp periods for the following control
     * types:
     *
     * <ul>
     *   <li>DutyCycle
     *   <li>TorqueCurrent
     *   <li>Voltage
     * </ul>
     *
     * <br>
     *
     * @param rampRateSeconds Seconds for the motor to reach peak output from 0
     * @return This instance of the class, for method chaining.
     */
    public TalonFXConfig withRampRate(double rampRateSeconds) {
        closedLoopRampsConfigs.withDutyCycleClosedLoopRampPeriod(rampRateSeconds);
        closedLoopRampsConfigs.withTorqueClosedLoopRampPeriod(rampRateSeconds);
        closedLoopRampsConfigs.withVoltageClosedLoopRampPeriod(rampRateSeconds);

        openLoopRampsConfigs.withDutyCycleOpenLoopRampPeriod(rampRateSeconds);
        openLoopRampsConfigs.withTorqueOpenLoopRampPeriod(rampRateSeconds);
        openLoopRampsConfigs.withVoltageOpenLoopRampPeriod(rampRateSeconds);

        configuration.withClosedLoopRamps(closedLoopRampsConfigs);
        configuration.withOpenLoopRamps(openLoopRampsConfigs);

        return this;
    }

    /**
     * Modifies this configuration's open and closed loop ramp periods for the following control
     * types:
     *
     * <ul>
     *   <li>DutyCycle
     *   <li>TorqueCurrent
     *   <li>Voltage
     * </ul>
     *
     * <br>
     *
     * @param rampRate Time for the motor to reach peak output from 0
     * @return Itself for easy method chaining
     */
    public TalonFXConfig withRampRate(Time rampRate) {
        return this.withRampRate(rampRate.in(Seconds));
    }

    // CURRENT LIMIT CONFIGS
    /**
     * Modifies this configuration's supply current lower limit.
     *
     * @param currentLowerLimitAmps The amount of supply current in amperes allowed after the
     *     regular {@link CurrentLimitsConfigs#SupplyCurrentLimit} is active for longer than the
     *     time parameter.
     * @param timeSeconds The amount of time in seconds that the regular {@link
     *     CurrentLimitsConfigs#SupplyCurrentLimit} can be active before lowring it to the
     *     currentLowerLimit parameter.
     * @return
     */
    public TalonFXConfig withLowerLimitSupplyCurrent(
            double currentLowerLimitAmps, double timeSeconds) {
        currentLimitsConfigs.withSupplyCurrentLowerLimit(currentLowerLimitAmps);
        currentLimitsConfigs.withSupplyCurrentLowerTime(timeSeconds);

        configuration.withCurrentLimits(currentLimitsConfigs);

        return this;
    }

    /**
     * Modifies this configuration's supply current lower limit.
     *
     * @param currentLowerLimit The amount of supply current allowed after the regular {@link
     *     CurrentLimitsConfigs#SupplyCurrentLimit} is active for longer than the time parameter.
     * @param time The amount of time that the regular {@link
     *     CurrentLimitsConfigs#SupplyCurrentLimit} can be active before lowring it to the
     *     currentLowerLimit parameter.
     * @return
     */
    public TalonFXConfig withLowerLimitSupplyCurrent(Current currentLowerLimit, Time time) {
        return this.withLowerLimitSupplyCurrent(currentLowerLimit.in(Amps), time.in(Seconds));
    }

    /**
     * Modifies this configuration's supply current limit and enables it.
     *
     * @param currentLimitAmps Maximum allowed current in amperes drawn from the battery.
     * @return This instance of the class, for method chaining.
     */
    public TalonFXConfig withSupplyCurrentLimit(double currentLimitAmps) {
        currentLimitsConfigs.withSupplyCurrentLimit(currentLimitAmps);
        currentLimitsConfigs.withSupplyCurrentLimitEnable(true);

        configuration.withCurrentLimits(currentLimitsConfigs);

        return this;
    }

    /**
     * Modifies this configuration's supply current limit and enables it.
     *
     * @param currentLimit Maximum allowed current drawn from the battery.
     * @return This instance of the class, for method chaining.
     */
    public TalonFXConfig withSupplyCurrentLimit(Current currentLimit) {
        return this.withSupplyCurrentLimit(currentLimit.in(Amps));
    }

    /**
     * Modifies the enabled field for the supply current limit.
     *
     * @param enabled Whether the supply current limit should be enabled
     * @return This instance of the class, for method chaining.
     */
    public TalonFXConfig withSupplyCurrentLimitEnabled(boolean enabled) {
        currentLimitsConfigs.withSupplyCurrentLimitEnable(enabled);

        configuration.withCurrentLimits(currentLimitsConfigs);

        return this;
    }

    /**
     * Modifies this configuration's stator current limit and enables it.
     *
     * @param currentLimitAmps Amount of current in amperes allowed in the motor (motoring and regen
     *     current).
     * @return This instance of the class, for method chaining.
     */
    public TalonFXConfig withStatorCurrentLimit(double currentLimitAmps) {
        currentLimitsConfigs.withStatorCurrentLimit(currentLimitAmps);
        currentLimitsConfigs.withStatorCurrentLimitEnable(true);

        configuration.withCurrentLimits(currentLimitsConfigs);

        return this;
    }

    /**
     * Modifies this configuration's stator current limit and enables it.
     *
     * @param currentLimit Amount of current allowed in the motor (motoring and regen current).
     * @return This instance of the class, for method chaining.
     */
    public TalonFXConfig withStatorCurrentLimit(Current currentLimit) {
        return this.withStatorCurrentLimit(currentLimit.in(Amps));
    }

    /**
     * Modifies the enabled field for the stator current limit.
     *
     * @param enabled Whether the stator current limit should be enabled
     * @return This instance of the class, for method chaining.
     */
    public TalonFXConfig withStatorCurrentLimitEnabled(boolean enabled) {
        currentLimitsConfigs.withStatorCurrentLimitEnable(enabled);

        configuration.withCurrentLimits(currentLimitsConfigs);

        return this;
    }

    /**
     * Modifies this configuration's torque current limits. Limits apply during torque current
     * control modes.
     *
     * @param maxForwardTorqueCurrentAmps Maximum forward torque current output in amperes.
     * @param maxReverseTorqueCurrentAmps Maximum reverse torque current output in amperes.
     * @param neutralToleranceAmps Current range in amperes where requested torque current will
     *     result in zero bridge output.
     * @return This instance of the class, for method chaining.
     */
    public TalonFXConfig withTorqueCurrentLimits(
            double maxForwardTorqueCurrentAmps,
            double maxReverseTorqueCurrentAmps,
            double neutralToleranceAmps) {
        torqueCurrentConfigs.withPeakForwardTorqueCurrent(maxForwardTorqueCurrentAmps);
        torqueCurrentConfigs.withPeakReverseTorqueCurrent(maxReverseTorqueCurrentAmps);
        torqueCurrentConfigs.withTorqueNeutralDeadband(neutralToleranceAmps);

        configuration.withTorqueCurrent(torqueCurrentConfigs);

        return this;
    }

    /**
     * Modifies this configuration's torque current limits. Limits apply during torque current
     * control modes.
     *
     * @param maxForward Maximum forward torque current output.
     * @param maxReverse Maximum reverse torque current output.
     * @param neutralTolerance Current range where requested torque current will result in zero
     *     bridge output.
     * @return This instance of the class, for method chaining.
     */
    public TalonFXConfig withTorqueCurrentLimits(
            Current maxForward, Current maxReverse, Current neutralTolerance) {
        return this.withTorqueCurrentLimits(
                maxForward.in(Amps), maxReverse.in(Amps), neutralTolerance.in(Amps));
    }

    // VOLTAGE LIMIT CONFIGS

    /**
     * Modifies this configuration's voltage limits. Limits apply during voltage control modes.
     *
     * @param maxForwardVolts Maximum forward voltage output in volts.
     * @param maxReverseVolts Maximum reverse voltage output in volts.
     * @return This instance of the class, for method chaining.
     */
    public TalonFXConfig withVoltageLimits(double maxForwardVolts, double maxReverseVolts) {
        voltageConfigs.withPeakForwardVoltage(maxForwardVolts);
        voltageConfigs.withPeakReverseVoltage(maxReverseVolts);

        configuration.withVoltage(voltageConfigs);

        return this;
    }

    /**
     * Modifies this configuration's voltage limits. Limits apply during voltage control modes.
     *
     * @param maxForwardVoltage Maximum forward voltage output.
     * @param maxReverseVoltage Maximum reverse voltage output.
     * @return This instance of the class, for method chaining.
     */
    public TalonFXConfig withVoltageLimits(Voltage maxForwardVoltage, Voltage maxReverseVoltage) {
        return this.withVoltageLimits(maxForwardVoltage.in(Volts), maxReverseVoltage.in(Volts));
    }

    // SOFTWARE LIMIT CONFIGS
    /**
     * Modifies this configuration's software limit switch.
     *
     * @param forwardEnable Whether to set the motor output to neutral if its position exceeds the
     *     forward threshold.
     * @param reverseEnable Whether to set the motor output to neutral if its position exceeds the
     *     reverse threshold.
     * @param forwardThresholdRotations The threshold angle in rotations for the application of the
     *     forward limit.
     * @param reverseThresholdRotations The threshold angle in rotations for the application of the
     *     reverse limit.
     * @return This instance of the class, for method chaining.
     */
    public TalonFXConfig withSoftLimits(
            boolean forwardEnable,
            boolean reverseEnable,
            double forwardThresholdRotations,
            double reverseThresholdRotations) {
        softwareLimitSwitchConfigs.withForwardSoftLimitEnable(forwardEnable);
        softwareLimitSwitchConfigs.withReverseSoftLimitEnable(reverseEnable);
        softwareLimitSwitchConfigs.withForwardSoftLimitThreshold(forwardThresholdRotations);
        softwareLimitSwitchConfigs.withReverseSoftLimitThreshold(reverseThresholdRotations);

        configuration.withSoftwareLimitSwitch(softwareLimitSwitchConfigs);

        return this;
    }

    /**
     * Modifies this configuration's software limit switch.
     *
     * @param forwardEnable Whether to set the motor output to neutral if its position exceeds the
     *     forward threshold.
     * @param reverseEnable Whether to set the motor output to neutral if its position exceeds the
     *     reverse threshold.
     * @param forwardThreshold The threshold angle for the application of the forward limit.
     * @param reverseThreshold The threshold angle for the application of the reverse limit.
     * @return This instance of the class, for method chaining.
     */
    public TalonFXConfig withSoftLimits(
            boolean forwardEnable,
            boolean reverseEnable,
            Angle forwardThreshold,
            Angle reverseThreshold) {
        return this.withSoftLimits(
                forwardEnable,
                reverseEnable,
                forwardThreshold.in(Rotations),
                reverseThreshold.in(Rotations));
    }

    // MOTION MAGIC CONFIGS
    /**
     * Modifies this configuration's motion magic profile.
     *
     * @param maxVelocityRotPerSec Maximum/cruise velocity of the motion profile in rotations per
     *     second.
     * @param maxAccelerationRotPerSecSquared Maximum acceleration of the motion profile in
     *     rotations per second squared.
     * @return This instance of the class, for method chaining.
     */
    public TalonFXConfig withMotionProfile(
            double maxVelocityRotPerSec, double maxAccelerationRotPerSecSquared) {
        motionMagicConfigs.withMotionMagicCruiseVelocity(maxVelocityRotPerSec);
        motionMagicConfigs.withMotionMagicAcceleration(maxAccelerationRotPerSecSquared);

        configuration.withMotionMagic(motionMagicConfigs);

        return this;
    }

    /**
     * Modifies this configuration's motion magic profile.
     *
     * @param maxVelocity Maximum/cruise velocity of the motion profile.
     * @param maxAcceleration Maximum acceleration of the motion profile.
     * @return This instance of the class, for method chaining.
     */
    public TalonFXConfig withMotionProfile(
            AngularVelocity maxVelocity, AngularAcceleration maxAcceleration) {
        return this.withMotionProfile(
                maxVelocity.in(RotationsPerSecond),
                maxAcceleration.in(RotationsPerSecondPerSecond));
    }

    // FEEDBACK CONFIGS

    /**
     * Modifies this configuration's remote sensor settings.
     *
     * <p>The feedback sensor source determines which sensor is used to report position and velocity
     * for use in the TalonFX motor controller in closed-loop control loops.
     *
     * @param ID CAN ID of the remote sensor.
     * @param source The source of the feedback data used by the TalonFX.
     * @param rotorToSensorRatio Ratio of the motor's rotor rotations to remote sensor rotations.
     * @return This instance of the class, for method chaining.
     */
    public TalonFXConfig withRemoteSensor(
            int ID, FeedbackSensorSourceValue source, double rotorToSensorRatio) {
        feedbackConfigs.withFeedbackRemoteSensorID(ID);
        feedbackConfigs.withFeedbackSensorSource(source);
        feedbackConfigs.withRotorToSensorRatio(rotorToSensorRatio);

        configuration.withFeedback(feedbackConfigs);

        return this;
    }

    /**
     * Modifies this configuration's sensor-to-mechanism ratio, which is the ratio of sensor
     * rotations to mechanism rotations.
     *
     * <p>This is equivalent to the gear ratio of the mechanism in reference to the sensor.
     *
     * @param sensorToMechanismRatio Ratio of sensor rotations to mechanism rotations, or the gear
     *     ratio.
     * @return This instance of the class, for method chaining.
     */
    public TalonFXConfig withSensorToMechanismRatio(double sensorToMechanismRatio) {
        feedbackConfigs.withSensorToMechanismRatio(sensorToMechanismRatio);

        configuration.withFeedback(feedbackConfigs);

        return this;
    }
}
