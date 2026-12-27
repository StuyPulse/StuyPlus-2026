/************************* PROJECT RON *************************/
/* Copyright (c) 2026 StuyPulse Robotics. All rights reserved. */
/* Use of this source code is governed by an MIT-style license */
/* that can be found in the repository LICENSE file.           */
/***************************************************************/
package com.stuypulse.robot.subsystems.intake;

import static edu.wpi.first.units.Units.Degrees;
import static edu.wpi.first.units.Units.KilogramSquareMeters;
import static edu.wpi.first.units.Units.Meters;
import static edu.wpi.first.units.Units.Radians;

import com.stuypulse.robot.constants.Settings;
import com.stuypulse.robot.util.talonfx.sim.SystemSim;
import com.stuypulse.robot.util.talonfx.sim.TalonFXSimulation;
import edu.wpi.first.math.system.plant.DCMotor;
import edu.wpi.first.math.system.plant.LinearSystemId;
import edu.wpi.first.units.measure.Angle;
import edu.wpi.first.wpilibj.simulation.DCMotorSim;
import edu.wpi.first.wpilibj.simulation.SingleJointedArmSim;

public class IntakeIOSim extends IntakeIOBase {
    private static final SystemSim<SingleJointedArmSim> pivotSim =
            SystemSim.of(
                    new SingleJointedArmSim(
                            LinearSystemId.createDCMotorSystem(
                                    DCMotor.getKrakenX60Foc(1),
                                    IntakeConstants.IntakeSettings.Pivot.MOI.in(
                                            KilogramSquareMeters),
                                    IntakeConstants.IntakeSettings.Pivot.GEAR_RATIO),
                            DCMotor.getKrakenX60Foc(1),
                            IntakeConstants.IntakeSettings.Pivot.GEAR_RATIO,
                            IntakeConstants.IntakeSettings.Pivot.PIVOT_ARM_LENGTH.in(Meters),
                            IntakeConstants.IntakeSimulationSettings.STOW_ANGLE.in(Radians),
                            IntakeConstants.IntakeSettings.Pivot.MAX_ANGLE.in(Radians),
                            true,
                            IntakeConstants.IntakeSettings.Pivot.INITIAL_ANGLE.in(Radians)));

    private static TalonFXSimulation getPivotMotor(int id) {
        final TalonFXSimulation pivotMotor =
                new TalonFXSimulation(
                        id, -IntakeConstants.IntakeSettings.Pivot.GEAR_RATIO, pivotSim);
        return pivotMotor;
    }

    private static final SystemSim<DCMotorSim> rollerSim =
            SystemSim.of(
                    new DCMotorSim(
                            LinearSystemId.createDCMotorSystem(
                                    DCMotor.getKrakenX60Foc(2),
                                    IntakeConstants.IntakeSettings.Roller.J.in(
                                            KilogramSquareMeters),
                                    IntakeConstants.IntakeSettings.Roller.GEAR_RATIO),
                            DCMotor.getKrakenX60Foc(2)));

    private static TalonFXSimulation getRollerMotor(int id) {
        final TalonFXSimulation rollerMotor =
                new TalonFXSimulation(
                        id, IntakeConstants.IntakeSettings.Roller.GEAR_RATIO, rollerSim);
        return rollerMotor;
    }

    private final TalonFXSimulation pivotMotor;

    private final TalonFXSimulation rollerMotorLeft;

    private final TalonFXSimulation rollerMotorRight;

    public IntakeIOSim() {
        this(
                getPivotMotor(IntakeConstants.IntakeDeviceIds.INTAKE_PIVOT_MOTOR),
                getRollerMotor(IntakeConstants.IntakeDeviceIds.INTAKE_ROLLER_MOTOR_LEFT),
                getRollerMotor(IntakeConstants.IntakeDeviceIds.INTAKE_ROLLER_MOTOR_RIGHT));
    }

    private IntakeIOSim(
            TalonFXSimulation pivotMotor,
            TalonFXSimulation rollerMotorLeft,
            TalonFXSimulation rollerMotorRight) {
        super(pivotMotor, rollerMotorLeft, rollerMotorRight);
        this.pivotMotor = pivotMotor;
        this.rollerMotorLeft = rollerMotorLeft;
        this.rollerMotorRight = rollerMotorRight;

        pivotMotor.refresh();
        pivotMotor.setPosition(IntakeConstants.IntakeSettings.Pivot.INITIAL_ANGLE);
        rollerMotorLeft.linkToReference(rollerMotorRight);
    }

    @Override
    public void applyOutputs(IntakeIOOutputs outputs) {
        Angle requestedPosition = outputs.pivot.position;
        if (outputs.pivot.outputMode == IntakeIOPivotOutputMode.POSITION
                && requestedPosition.isNear(
                        IntakeConstants.IntakeSettings.Pivot.STOW_ANGLE, Degrees.of(0.01))) {
            outputs.pivot.position = IntakeConstants.IntakeSimulationSettings.STOW_ANGLE;
            try {
                super.applyOutputs(outputs);
            } finally {
                outputs.pivot.position = requestedPosition;
            }
        } else {
            super.applyOutputs(outputs);
        }
    }

    @Override
    public void seedPivotAngle(Angle angle) {
        // Position is always correct in sim, so no need to seed.
    }

    @Override
    public void updateInputs(IntakeIOInputs inputs) {
        pivotSim.update(Settings.DT);
        pivotMotor.refresh();
        rollerSim.update(Settings.DT);
        rollerMotorLeft.refresh();
        rollerMotorRight.refresh();
        super.updateInputs(inputs);
        inputs.limitSwitchHit =
                pivotSim.getMechanismPosition().gte(IntakeConstants.IntakeSettings.Pivot.MAX_ANGLE);
    }
}
