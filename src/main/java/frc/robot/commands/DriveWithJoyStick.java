// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package frc.robot.commands;

import edu.wpi.first.math.kinematics.ChassisSpeeds;
import edu.wpi.first.wpilibj2.command.CommandBase;
import frc.robot.OI;

import static frc.robot.RobotContainer.drivetrain;

import java.util.function.DoubleSupplier;

public class DriveWithJoyStick extends CommandBase {
  private final DoubleSupplier translationXSupplier;
  private final DoubleSupplier translationYSupplier;
  private final DoubleSupplier rotationSupplier;

  public DriveWithJoyStick() {
    DoubleSupplier[] suppliers = OI.getDriveSuppliers();
    translationXSupplier=suppliers[0];
    translationYSupplier=suppliers[1];
    rotationSupplier=suppliers[2];

    addRequirements(drivetrain);
  }

  @Override
  public void execute() {
      // You can use `new ChassisSpeeds(...)` for robot-oriented movement instead of field-oriented movement
      // /*
      drivetrain.drive(
              ChassisSpeeds.fromFieldRelativeSpeeds(
                      translationXSupplier.getAsDouble(),
                      translationYSupplier.getAsDouble(),
                      rotationSupplier.getAsDouble(),
                      drivetrain.getGyroscopeRotation()
              )
      );
      //*/
      /*         
      m_drivetrain.drive(
              new ChassisSpeeds(
                      m_translationXSupplier.getAsDouble(),
                      m_translationYSupplier.getAsDouble(),
                      m_rotationSupplier.getAsDouble()
              )
      );
      //*/
  }

  @Override
  public void end(boolean interrupted) {
      drivetrain.drive(new ChassisSpeeds(0.0, 0.0, 0.0));
  }
}
