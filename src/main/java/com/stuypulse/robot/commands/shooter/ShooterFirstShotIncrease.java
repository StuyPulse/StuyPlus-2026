/************************* PROJECT RON *************************/
/* Copyright (c) 2026 StuyPulse Robotics. All rights reserved. */
/* Use of this source code is governed by an MIT-style license */
/* that can be found in the repository LICENSE file.           */
/***************************************************************/
package com.stuypulse.robot.commands.shooter;

import static edu.wpi.first.units.Units.RPM;
import static edu.wpi.first.units.Units.Seconds;

import com.stuypulse.robot.constants.Settings;
import com.stuypulse.robot.subsystems.shooter.Shooter;
import com.stuypulse.robot.subsystems.shooter.ShooterConstants;
import edu.wpi.first.math.filter.Debouncer;
import edu.wpi.first.math.filter.Debouncer.DebounceType;
import edu.wpi.first.math.filter.LinearFilter;
import edu.wpi.first.wpilibj.Timer;
import edu.wpi.first.wpilibj2.command.Command;
import org.littletonrobotics.junction.Logger;

public class ShooterFirstShotIncrease extends Command {
    private final Shooter shooter;
    private final LinearFilter currentFilter;
    private final Debouncer shotFinished;
    private double previousCurrent;

    private final Timer timer;

    public ShooterFirstShotIncrease() {
        shooter = Shooter.getInstance();
        currentFilter = LinearFilter.singlePoleIIR(0.1, Settings.DT.in(Seconds));
        shotFinished =
                new Debouncer(
                        ShooterConstants.ShooterSettings.FIRST_SHOT_DEBOUNCE.in(Seconds),
                        DebounceType.kRising);
        previousCurrent = 0;

        timer = new Timer();
    }

    @Override
    public void initialize() {
        timer.restart();

        shooter.addToBonusVelocity(ShooterConstants.ShooterSettings.FIRST_SHOT_BONUS.get());
        shooter.setGainSlot(1);
    }

    private boolean currentDecreasing() {
        final double rawCurrent = Shooter.getInstance().getCurrentAngularVelocity().in(RPM);
        final double filteredCurrent = currentFilter.calculate(rawCurrent);

        final boolean decreasing = filteredCurrent < this.previousCurrent;

        this.previousCurrent = filteredCurrent;

        Logger.recordOutput("Shooter/First Shot/Raw Current", rawCurrent);
        Logger.recordOutput("Shooter/First Shot/Filtered Current", filteredCurrent);
        Logger.recordOutput("Shooter/First Shot/Is Decreasing", decreasing);

        return decreasing;
    }

    @Override
    public boolean isFinished() {
        return timer.hasElapsed(1);
        // return shotFinished.calculate(this.currentDecreasing());
    }

    @Override
    public void end(boolean interrupted) {
        shooter.resetBonusVelocity();
        shooter.setGainSlot(0);
    }
}
