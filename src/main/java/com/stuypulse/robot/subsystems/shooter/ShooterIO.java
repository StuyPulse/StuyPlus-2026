/************************* PROJECT RON *************************/
/* Copyright (c) 2026 StuyPulse Robotics. All rights reserved. */
/* Use of this source code is governed by an MIT-style license */
/* that can be found in the repository LICENSE file.           */
/***************************************************************/
package com.stuypulse.robot.subsystems.shooter;

import static edu.wpi.first.units.Units.*;

import com.stuypulse.robot.util.logged.LoggedTalonFX.TalonFXInputs;
import edu.wpi.first.units.measure.*;
import org.littletonrobotics.junction.AutoLog;
import org.littletonrobotics.junction.AutoLogOutput;

public interface ShooterIO {
    @AutoLog
    public static class ShooterIOInputs {
        public TalonFXInputs shooterMotorLeftInputs = new TalonFXInputs();
        public TalonFXInputs shooterMotorRightInputs = new TalonFXInputs();
        public TalonFXInputs shooterMotorCenterInputs = new TalonFXInputs();
    }

    public default void updateInputs(ShooterIOInputs inputs) {}
    ;

    public static enum ShooterIOOutputMode {
        STOP,
        VELOCITY
    }

    public static class ShooterIOOutputs {
        @AutoLogOutput(key = "Shooter/Mode")
        public ShooterIOOutputMode mode = ShooterIOOutputMode.STOP;

        @AutoLogOutput(key = "Shooter/Target Velocity")
        public AngularVelocity targetVelocity = RPM.zero();

        @AutoLogOutput(key = "Shooter/Gain Slot")
        public int gainSlot = 0;
    }

    public default void applyOutputs(ShooterIOOutputs outputs) {}
}
