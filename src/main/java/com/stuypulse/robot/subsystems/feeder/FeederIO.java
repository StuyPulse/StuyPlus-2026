/************************* PROJECT RON *************************/
/* Copyright (c) 2026 StuyPulse Robotics. All rights reserved. */
/* Use of this source code is governed by an MIT-style license */
/* that can be found in the repository LICENSE file.           */
/***************************************************************/
package com.stuypulse.robot.subsystems.feeder;

import static edu.wpi.first.units.Units.*;

import com.stuypulse.robot.util.logged.LoggedTalonFX.TalonFXInputs;
import edu.wpi.first.units.measure.*;
import org.littletonrobotics.junction.AutoLog;
import org.littletonrobotics.junction.AutoLogOutput;

public interface FeederIO {
    @AutoLog
    public static class FeederIOInputs {
        public TalonFXInputs feederMotorInputs = new TalonFXInputs();
    }

    public default void updateInputs(FeederIOInputs inputs) {}
    ;

    public static enum FeederIOOutputMode {
        STOP,
        VOLTAGE
    }

    public static class FeederIOOutputs {
        @AutoLogOutput(key = "Feeder/Mode")
        public FeederIOOutputMode mode = FeederIOOutputMode.VOLTAGE;

        @AutoLogOutput(key = "Feeder/Target Voltage")
        public Voltage voltage = Volts.of(0);
    }

    public default void applyOutputs(FeederIOOutputs outputs) {}
}
