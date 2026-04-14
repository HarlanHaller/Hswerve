// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package frc.robot;

import java.util.function.DoubleSupplier;

import edu.wpi.first.wpilibj.XboxController;
import edu.wpi.first.wpilibj2.command.button.JoystickButton;

import static frc.robot.RobotContainer.drivetrain;

/** This class contains all controller inputs */
public class OI {
    private static final XboxController driverController = new XboxController(0);
    // private static final XboxController manipulatorController = new XboxController(1);

    public static DoubleSupplier[] getDriveSuppliers() {
        return new DoubleSupplier[] {
            () -> -modifyAxis(driverController.getLeftX()),
            () -> -modifyAxis(driverController.getLeftX()),
            () -> -modifyAxis(driverController.getRightX())
        };
    }

    public void mapButtons() {
        new JoystickButton(driverController, XboxController.Button.kB.value).whenPressed(drivetrain::zeroGyroscope);
    }

    private static double deadband(double value, double deadband) {
        if (Math.abs(value) > deadband) {
          if (value > 0.0) {
            return (value - deadband) / (1.0 - deadband);
          } else {
            return (value + deadband) / (1.0 - deadband);
          }
        } else {
          return 0.0;
        }
    }
    
    private static double modifyAxis(double value) {
        // Deadband
        value = deadband(value, 0.05);
    
        // Square the axis
        value = Math.copySign(value * value, value);
    
        return value;
    }
}    
