/************************* PROJECT RON *************************/
/* Copyright (c) 2026 StuyPulse Robotics. All rights reserved. */
/* Use of this source code is governed by an MIT-style license */
/* that can be found in the repository LICENSE file.           */
/***************************************************************/
package com.stuypulse.robot.subsystems.shooter;

import com.stuypulse.robot.util.logged.LoggedTalonFX.LoggedTalonFX;

public class ShooterIOReal extends ShooterIOBase {
    public ShooterIOReal() {
        super(
                new LoggedTalonFX(ShooterConstants.ShooterDeviceIds.SHOOTER_MOTOR_RIGHT),
                new LoggedTalonFX(ShooterConstants.ShooterDeviceIds.SHOOTER_MOTOR_CENTER),
                new LoggedTalonFX(ShooterConstants.ShooterDeviceIds.SHOOTER_MOTOR_LEFT));
    }
}
