/************************* PROJECT RON *************************/
/* Copyright (c) 2026 StuyPulse Robotics. All rights reserved. */
/* Use of this source code is governed by an MIT-style license */
/* that can be found in the repository LICENSE file.           */
/***************************************************************/
package com.stuypulse.robot.subsystems.intake;

import static edu.wpi.first.units.Units.*;

import com.stuypulse.robot.util.logged.LoggedTalonFX.TalonFXInputs;
import edu.wpi.first.units.measure.*;
import org.littletonrobotics.junction.AutoLog;
import org.littletonrobotics.junction.AutoLogOutput;

public interface IntakeIO {
    @AutoLog
    public static class IntakeIOInputs {
        public boolean limitSwitchHit = false;

        // Pivot
        public TalonFXInputs pivotMotorInputs = new TalonFXInputs();

        // Roller
        public TalonFXInputs leftRollerMotorInputs = new TalonFXInputs();
        public TalonFXInputs rightRollerMotorInputs = new TalonFXInputs();
    }

    public enum IntakeIOPivotOutputMode {
        STOP,
        POSITION,
        VOLTAGE,
        TORQUE_CURRENT,
    }

    public enum IntakeIORollerOutputMode {
        STOP,
        DUTY_CYCLE
    }

    public static class IntakeIOOutputs {
        public IntakeIOPivotOutputs pivot = new IntakeIOPivotOutputs();
        public IntakeIORollerOutputs roller = new IntakeIORollerOutputs();

        public static class IntakeIOPivotOutputs {
            @AutoLogOutput(key = "Intake/Pivot/Output Mode")
            public IntakeIOPivotOutputMode outputMode = IntakeIOPivotOutputMode.STOP;

            @AutoLogOutput(key = "Intake/Pivot/Target Position")
            public Angle position = IntakeConstants.IntakeSettings.Pivot.INITIAL_ANGLE;

            @AutoLogOutput(key = "Intake/Pivot/Position Gains Slot")
            public int positionGainsSlot = 0;

            @AutoLogOutput(key = "Intake/Pivot/Pushdown Current")
            public Current pushdown = Amps.of(0.0);

            @AutoLogOutput(key = "Intake/Pivot/Homing Voltage")
            public Voltage homing = Volts.of(0.0);
        }

        public static class IntakeIORollerOutputs {
            @AutoLogOutput(key = "Intake/Roller/Output Mode")
            public IntakeIORollerOutputMode outputMode = IntakeIORollerOutputMode.STOP;

            @AutoLogOutput(key = "Intake/Roller/Target Duty Cycle")
            public double targetDutyCycle = 0.0;
        }
    }

    public default void updateInputs(IntakeIOInputs inputs) {}
    ;

    public default void applyOutputs(IntakeIOOutputs outputs) {}
    ;

    public default void seedPivotAngle(Angle angle) {}
    ;
}
