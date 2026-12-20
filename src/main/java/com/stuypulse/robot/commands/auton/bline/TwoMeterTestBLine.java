/************************* PROJECT RON *************************/
/* Copyright (c) 2026 StuyPulse Robotics. All rights reserved. */
/* Use of this source code is governed by an MIT-style license */
/* that can be found in the repository LICENSE file.           */
/***************************************************************/
package com.stuypulse.robot.commands.auton.bline;

import frc.robot.lib.BLine.Path;

public class TwoMeterTestBLine extends BLineAuton {
    public TwoMeterTestBLine(Path... paths) {
        super(paths);

        addCommands(resetPoseAtStart(paths[0].getStartPose()), swerve.followBlinePath(paths[0]));
    }
}
