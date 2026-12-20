/************************* PROJECT RON *************************/
/* Copyright (c) 2026 StuyPulse Robotics. All rights reserved. */
/* Use of this source code is governed by an MIT-style license */
/* that can be found in the repository LICENSE file.           */
/***************************************************************/
package com.stuypulse.robot.commands.compound;

import com.stuypulse.robot.commands.feeder.FeederSetIdle;
import com.stuypulse.robot.commands.handoff.HandoffSetIdle;
import com.stuypulse.robot.commands.intake.IntakeResetLoadCount;
import com.stuypulse.robot.commands.intake.IntakeSetHomingDown;
import com.stuypulse.robot.commands.shooter.ShooterSetGainSlot;
import edu.wpi.first.wpilibj2.command.ParallelCommandGroup;

public class StopShooting extends ParallelCommandGroup {
    public StopShooting() {
        addCommands(
                new HandoffSetIdle(),
                new FeederSetIdle(),
                new IntakeSetHomingDown(),
                new ShooterSetGainSlot(0),
                new IntakeResetLoadCount());
    }
}
