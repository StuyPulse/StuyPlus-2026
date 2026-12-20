/************************* PROJECT RON *************************/
/* Copyright (c) 2026 StuyPulse Robotics. All rights reserved. */
/* Use of this source code is governed by an MIT-style license */
/* that can be found in the repository LICENSE file.           */
/***************************************************************/
package com.stuypulse.robot.commands.auton.bline;

import static edu.wpi.first.units.Units.Meters;

import com.stuypulse.robot.commands.compound.StopShooting;
import com.stuypulse.robot.commands.compound.TunableWaitCommand;
import com.stuypulse.robot.commands.feeder.FeederSetForward;
import com.stuypulse.robot.commands.handoff.HandoffSetForward;
import com.stuypulse.robot.commands.intake.IntakeAgitateFastOnce;
import com.stuypulse.robot.commands.intake.IntakeSetIntake;
import com.stuypulse.robot.commands.shooter.ShooterFirstShotIncrease;
import com.stuypulse.robot.commands.shooter.ShooterSetShoot;
import com.stuypulse.robot.commands.shooter.ShooterWaitForSpinUp;
import com.stuypulse.robot.commands.swerve.SwerveDriveXMode;
import com.stuypulse.robot.commands.swerve.driveAligned.SwerveDriveAlignToHub;
import edu.wpi.first.units.measure.Distance;
import edu.wpi.first.wpilibj2.command.ParallelDeadlineGroup;
import edu.wpi.first.wpilibj2.command.WaitCommand;
import frc.robot.lib.BLine.Path;

public class LBDumpyBLine extends BLineAuton {

    private final Distance HANDOFF_THRESHOLD_METERS = Meters.of(0.15);

    public LBDumpyBLine(Path... paths) {
        super(paths);

        addCommands(
                resetPoseAtStart(paths[0].getStartPose()),
                new TunableWaitCommand("LB Dumpy Delay"),
                new IntakeSetIntake(),
                followUntil(paths[0], HANDOFF_THRESHOLD_METERS),
                followUntil(paths[1], HANDOFF_THRESHOLD_METERS),
                followUntil(paths[2], HANDOFF_THRESHOLD_METERS),
                followUntil(paths[3], HANDOFF_THRESHOLD_METERS),
                new SwerveDriveAlignToHub(),
                new SwerveDriveXMode(),
                new ShooterWaitForSpinUp(),
                new ShooterSetShoot(),
                new HandoffSetForward(),
                new ParallelDeadlineGroup(
                        new WaitCommand(7),
                        new FeederSetForward(),
                        new IntakeAgitateFastOnce().repeatedly(),
                        new ShooterFirstShotIncrease()),
                new StopShooting(),
                new IntakeSetIntake());
    }
}
