/************************* PROJECT RON *************************/
/* Copyright (c) 2026 StuyPulse Robotics. All rights reserved. */
/* Use of this source code is governed by an MIT-style license */
/* that can be found in the repository LICENSE file.           */
/***************************************************************/
package com.stuypulse.robot.util.swerve;

import static edu.wpi.first.units.Units.*;

import com.stuypulse.robot.constants.Settings;
import com.stuypulse.robot.subsystems.swerve.SwerveConstants.SwerveSettings;
import edu.wpi.first.math.MathUtil;
import edu.wpi.first.math.filter.LinearFilter;
import edu.wpi.first.units.measure.AngularVelocity;
import edu.wpi.first.wpilibj2.command.button.CommandXboxController;

/**
 *
 *
 * <h2>DriveTurnInputProcessor</h2>
 *
 * <p>Class for processing driver turn input for the drivetrain. It's intended to replace StuyLib's
 * IStream and Filters and use pure WPILib and Java.
 *
 * <p>This will be used to be as close as the original StuyLib implementation as possible It will be
 * used for
 *
 * <ul>
 *   <li>Applying deadbands
 *   <li>Applying power curves
 *   <li>Applying max angular velocity
 *   <li>Applying a low pass filter
 * </ul>
 *
 * <p>To use within a command, create an instance of this class and call the {@link #update()}
 * method in the start of the Command.
 *
 * <p>To get the processed speed, call the {@link #get()} method.
 *
 * @author Faizaan (https://github.com/Faizaan-J)
 */
public class DriveTurnInputProcessor {
    private final CommandXboxController controller;
    private final double deadband;
    private final double power;

    /** The max angular velocity in radians per second */
    private final AngularVelocity maxAngularVelocity;

    private final LinearFilter lowPassFilter;

    /** The processed angular velocity after the full processing and filtering. */
    private double processedAngularVelocity;

    /**
     *
     *
     * <h4>Constructor for the DriveInputProcessor</h4>
     *
     * <p>Creates a new DriveInputProcessor with the specified parameters processes the input
     * periodically.
     *
     * @param controller The CommandXboxController to get driver input from
     * @param deadband The deadband to apply to the input (0-1)
     * @param power The power to apply to the input
     * @param maxAngularVelocity The maximum angular velocity to scale the input to (radians/s)
     * @param rc The time constant for the low pass filter (seconds)
     */
    public DriveTurnInputProcessor(
            CommandXboxController controller,
            double deadband,
            double power,
            AngularVelocity maxAngularVelocity,
            double rc) {
        this.controller = controller;
        this.deadband = deadband;
        this.power = power;
        this.maxAngularVelocity = maxAngularVelocity;

        this.lowPassFilter = LinearFilter.singlePoleIIR(rc, Settings.DT.in(Seconds));

        this.processedAngularVelocity = 0;
    }

    /**
     * Gets the default DriveInputProcessor based on settings from DriverConstants ({@link
     * com.stuypulse.robot.constants.DriverConstants.Driver})
     *
     * @param controller Controller to read inputs from
     * @return a DriveInputProcessor with default settings
     */
    public static DriveTurnInputProcessor getDefaultProcessor(CommandXboxController controller) {
        return new DriveTurnInputProcessor(
                controller,
                Settings.Driver.Turn.DEADBAND,
                Settings.Driver.Turn.POWER,
                SwerveSettings.Constraints.MAX_ANGULAR_VEL,
                Settings.Driver.Turn.RC);
    }

    /**
     * Read the raw joystick axis value for the right X axis and store it in {@link
     * #processedAngularVelocity}
     *
     * @return This instance of the class
     */
    private DriveTurnInputProcessor getRightX() {
        this.processedAngularVelocity = controller.getRightX();
        return this;
    }

    /**
     * Applies a deadband to the current {@link #processedAngularVelocity} value.
     *
     * @return This instance of the class
     */
    private DriveTurnInputProcessor applyDeadband() {
        this.processedAngularVelocity =
                MathUtil.applyDeadband(this.processedAngularVelocity, deadband);
        return this;
    }

    /**
     * Apply a power curve to the current {@link #processedAngularVelocity} value.
     *
     * @return This instance of the class
     */
    private DriveTurnInputProcessor applyPowerCurve() {
        this.processedAngularVelocity =
                Math.pow(Math.abs(this.processedAngularVelocity), power)
                        * Math.signum(this.processedAngularVelocity);
        return this;
    }

    /**
     * Scale the {@link #processedAngularVelocity} value to the robot's maximum velocity.
     *
     * @return This instance of the class
     */
    private DriveTurnInputProcessor applyScalingToMaxAngularVelocity() {
        this.processedAngularVelocity =
                this.processedAngularVelocity * maxAngularVelocity.in(RadiansPerSecond);
        return this;
    }

    /**
     * Applies a low pass filter to {@link #processedAngularVelocity} using a {@link LinearFilter}.
     * This smooths out the input and reduces noise.
     *
     * @return This instance of the class
     */
    private DriveTurnInputProcessor applyLowPassFilter() {
        this.processedAngularVelocity = lowPassFilter.calculate(this.processedAngularVelocity);
        return this;
    }

    /**
     * Update method that processes all filters and updates the filtered angular velocity. This
     * should be called once per cycle in the Command using this processor, before retrieving the
     * processed angular velociy via {@link #get()}.
     */
    public void update() {
        getRightX()
                .applyDeadband()
                .applyPowerCurve()
                .applyScalingToMaxAngularVelocity()
                .applyLowPassFilter();
    }

    /**
     * Get the processed angular velocity
     *
     * @return The processed angular velocity
     */
    public AngularVelocity get() {
        return RadiansPerSecond.of(processedAngularVelocity);
    }
}
