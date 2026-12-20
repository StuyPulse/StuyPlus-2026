/************************* PROJECT RON *************************/
/* Copyright (c) 2026 StuyPulse Robotics. All rights reserved. */
/* Use of this source code is governed by an MIT-style license */
/* that can be found in the repository LICENSE file.           */
/***************************************************************/
package com.stuypulse.robot.commands.shooter;

import com.stuypulse.robot.subsystems.shooter.Shooter;
import edu.wpi.first.wpilibj2.command.InstantCommand;

public class ShooterSetGainSlot extends InstantCommand {
    private final Shooter shooter;
    private final int slot;

    public ShooterSetGainSlot(int slot) {
        this.shooter = Shooter.getInstance();
        this.slot = slot;
    }

    @Override
    public void initialize() {
        shooter.setGainSlot(slot);
    }
}
