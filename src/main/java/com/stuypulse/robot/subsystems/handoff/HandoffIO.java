/************************* PROJECT RON *************************/
/* Copyright (c) 2026 StuyPulse Robotics. All rights reserved. */
/* Use of this source code is governed by an MIT-style license */
/* that can be found in the repository LICENSE file.           */
/***************************************************************/
package com.stuypulse.robot.subsystems.handoff;

import static edu.wpi.first.units.Units.*;

import com.stuypulse.robot.util.logged.LoggedTalonFX.TalonFXInputs;
import edu.wpi.first.units.measure.*;
import org.littletonrobotics.junction.AutoLog;
import org.littletonrobotics.junction.AutoLogOutput;

public interface HandoffIO {
    @AutoLog
    public static class HandoffIOInputs {
        public TalonFXInputs handoffMotorInputs = new TalonFXInputs();
    }

    public default void updateInputs(HandoffIOInputs inputs) {}
    ;

    public static enum HandoffIOOutputMode {
        STOP,
        VOLTAGE
    }

    public static class HandoffIOOutputs {
        @AutoLogOutput(key = "Handoff/Mode")
        public HandoffIOOutputMode mode = HandoffIOOutputMode.STOP;

        @AutoLogOutput(key = "Handoff/Target Voltage")
        public Voltage voltage = Volts.zero();
    }

    public default void applyOutputs(HandoffIOOutputs outputs) {}
    ;
}
