// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package frc.robot.subsystems;

import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.geometry.Translation2d;
import edu.wpi.first.math.kinematics.ChassisSpeeds;
import edu.wpi.first.math.kinematics.SwerveDriveKinematics;
import edu.wpi.first.math.kinematics.SwerveModuleState;
import edu.wpi.first.wpilibj2.command.SubsystemBase;
import edu.wpi.first.wpilibj.I2C;
import frc.robot.utilites.MotorModule;
import frc.robot.utilites.PIDConfig;

import static frc.robot.Constants.*;

import com.kauailabs.navx.frc.AHRS;

public class Drivetrain extends SubsystemBase {
  private final MotorModule frontLeft;
  private final MotorModule frontRight;
  private final MotorModule backLeft;
  private final MotorModule backRight;
  private final SwerveDriveKinematics kinematics;
  private ChassisSpeeds chassisSpeeds;
  private final MotorModule[] modules;
  private boolean isCalibrationMode = false;

  //  The formula for calculating the theoretical maximum velocity is:
  //   <Motor free speed RPM> / 60 * <Drive reduction> * <Wheel diameter meters> * pi
  //  By default this value is setup for a Mk3 standard module using Falcon500s to drive.
  //  An example of this constant for a Mk4 L2 module with NEOs to drive is:
  //   5880.0 / 60.0 / SdsModuleConfigurations.MK4_L2.getDriveReduction() * SdsModuleConfigurations.MK4_L2.getWheelDiameter() * Math.PI
  /**
   * The maximum velocity of the robot in meters per second.
   * <p>
   * This is a measure of how fast the robot should be able to drive in a straight line.
   */
  public static final double MAX_VELOCITY_METERS_PER_SECOND = 6380.0 / 60.0 / 8.41 * 0.09398 * Math.PI;

  private final AHRS navx;

  /** Creates a new Drivetrain. */
  public Drivetrain() {
    PIDConfig config = new PIDConfig(PID_KP, PID_KI, PID_KD, PID_TOLERANCE);
    chassisSpeeds = new ChassisSpeeds(0.0, 0.0, 0.0);
    navx = new AHRS(I2C.Port.kMXP, (byte) 200);

    kinematics = new SwerveDriveKinematics(
        // Front left
        new Translation2d(DRIVETRAIN_TRACKWIDTH_METERS / 2.0, DRIVETRAIN_WHEELBASE_METERS / 2.0),
        // Front right
        new Translation2d(DRIVETRAIN_TRACKWIDTH_METERS / 2.0, -DRIVETRAIN_WHEELBASE_METERS / 2.0),
        // Back left
        new Translation2d(-DRIVETRAIN_TRACKWIDTH_METERS / 2.0, DRIVETRAIN_WHEELBASE_METERS / 2.0),
        // Back right
        new Translation2d(-DRIVETRAIN_TRACKWIDTH_METERS / 2.0, -DRIVETRAIN_WHEELBASE_METERS / 2.0)
    );

    frontLeft = new MotorModule(
      FRONT_LEFT_MODULE_DRIVE_MOTOR, 
      FRONT_LEFT_MODULE_STEER_MOTOR, 
      FRONT_LEFT_MODULE_STEER_ENCODER, 
      FRONT_LEFT_MODULE_STEER_OFFSET, 
      config
    );

    frontRight = new MotorModule(
      FRONT_RIGHT_MODULE_DRIVE_MOTOR, 
      FRONT_RIGHT_MODULE_STEER_MOTOR, 
      FRONT_RIGHT_MODULE_STEER_ENCODER, 
      FRONT_RIGHT_MODULE_STEER_OFFSET, 
      config
    );

    backLeft = new MotorModule(
      BACK_LEFT_MODULE_DRIVE_MOTOR, 
      BACK_LEFT_MODULE_STEER_MOTOR, 
      BACK_LEFT_MODULE_STEER_ENCODER, 
      BACK_LEFT_MODULE_STEER_OFFSET, 
      config
    );

    backRight = new MotorModule(
      BACK_RIGHT_MODULE_DRIVE_MOTOR, 
      BACK_RIGHT_MODULE_STEER_MOTOR, 
      BACK_RIGHT_MODULE_STEER_ENCODER, 
      BACK_RIGHT_MODULE_STEER_OFFSET, 
      config
    );

    modules = new MotorModule[] {frontLeft, frontRight, backLeft, backRight};
  }

  public void drive(ChassisSpeeds chassisSpeeds) {
    this.chassisSpeeds = chassisSpeeds;
  }

  public void zeroGyroscope() {
    navx.zeroYaw();
   }

  public void zeroAll() {
    for (int i=0; i<4; i++) modules[i].zeroEncoder();
  }
 
  public Rotation2d getGyroscopeRotation() {
  if (navx.isMagnetometerCalibrated()) {
    // We will only get valid fused headings if the magnetometer is calibrated
    return Rotation2d.fromDegrees(navx.getFusedHeading());
  }
    // We have to invert the angle of the NavX so that rotating the robot counter-clockwise makes the angle increase.
    return Rotation2d.fromDegrees(360.0 - navx.getYaw());
  }

  public void toggleCalibrationMode() {
    if (isCalibrationMode) {
      isCalibrationMode = false;
      return;
    }
    isCalibrationMode = true;
  }

  @Override
  public void periodic() {
    // This method will be called once per scheduler run
    SwerveModuleState[] states = kinematics.toSwerveModuleStates(chassisSpeeds);
    SwerveModuleState[] optimizedStates = new SwerveModuleState[4];
    for (int i=0; i<4; i++) optimizedStates[i] = SwerveModuleState.optimize(states[i], Rotation2d.fromDegrees(modules[i].getAngle()));
    SwerveDriveKinematics.desaturateWheelSpeeds(optimizedStates, MAX_VELOCITY_METERS_PER_SECOND);

    if(!isCalibrationMode) {
      frontLeft.drive(optimizedStates[0].speedMetersPerSecond / MAX_VELOCITY_METERS_PER_SECOND, optimizedStates[0].angle.getDegrees());
      frontRight.drive(optimizedStates[1].speedMetersPerSecond / MAX_VELOCITY_METERS_PER_SECOND, optimizedStates[1].angle.getDegrees());
      backLeft.drive(optimizedStates[2].speedMetersPerSecond / MAX_VELOCITY_METERS_PER_SECOND, optimizedStates[2].angle.getDegrees());
      backRight.drive(optimizedStates[3].speedMetersPerSecond / MAX_VELOCITY_METERS_PER_SECOND, optimizedStates[3].angle.getDegrees());
      // for (int i=0; i<4; i++) modules[i].drive(optimizedStates[i].speedMetersPerSecond / MAX_VELOCITY_METERS_PER_SECOND, optimizedStates[i].angle.getDegrees());
    } else {
      for (int i=0; i<4; i++) modules[i].noAction();
    }
  }
}
