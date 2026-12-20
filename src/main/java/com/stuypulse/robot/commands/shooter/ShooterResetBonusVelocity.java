/************************* PROJECT RON *************************/
/* Copyright (c) 2026 StuyPulse Robotics. All rights reserved. */
/* Use of this source code is governed by an MIT-style license */
/* that can be found in the repository LICENSE file.           */
/***************************************************************/
package com.stuypulse.robot.commands.shooter;

import com.stuypulse.robot.subsystems.shooter.Shooter;
import edu.wpi.first.wpilibj2.command.InstantCommand;

public class ShooterResetBonusVelocity extends InstantCommand {
    private final Shooter shooter;

    public ShooterResetBonusVelocity() {
        shooter = Shooter.getInstance();

        addRequirements(shooter);
    }

    @Override
    public void initialize() {
        shooter.resetBonusVelocity();
    }
}
