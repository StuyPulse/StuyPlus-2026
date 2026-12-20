/************************* PROJECT RON *************************/
/* Copyright (c) 2026 StuyPulse Robotics. All rights reserved. */
/* Use of this source code is governed by an MIT-style license */
/* that can be found in the repository LICENSE file.           */
/***************************************************************/
package com.stuypulse.robot.util.swerve;

import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Rotation2d;

public class AlignmentUtil {
    public static Rotation2d getTargetAlignmentAngle(Pose2d currentPose, Pose2d targetPose) {
        double atan =
                Math.atan2(
                        targetPose.getY() - currentPose.getY(),
                        targetPose.getX() - currentPose.getX());
        return new Rotation2d((atan));
    }
}
