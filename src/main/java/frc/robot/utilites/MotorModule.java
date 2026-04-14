// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package frc.robot.utilites;

import com.ctre.phoenix.motorcontrol.TalonFXControlMode;
import com.ctre.phoenix.motorcontrol.can.TalonFX;
import com.ctre.phoenix.sensors.AbsoluteSensorRange;
import com.ctre.phoenix.sensors.CANCoder;
import com.ctre.phoenix.sensors.SensorInitializationStrategy;

import edu.wpi.first.math.controller.PIDController;

/** Add your docs here. */
public class MotorModule {

    private final TalonFX driveMotor;
    private final TalonFX steerMotor;
    private final CANCoder encoder;
    private final PIDController controller;
    private final PIDParser parser;

    public MotorModule(int driveMotorID, int steerMotorID, int encoderID, double steeringOffset, PIDConfig config) {
        driveMotor = new TalonFX(driveMotorID);
        steerMotor = new TalonFX(steerMotorID);
        encoder = new CANCoder(encoderID);
        encoder.configSensorDirection(false);
        encoder.configAbsoluteSensorRange(AbsoluteSensorRange.Signed_PlusMinus180);
        encoder.configSensorInitializationStrategy(SensorInitializationStrategy.BootToAbsolutePosition);
        parser = new PIDParser();
        controller = config.generatePID();
    }

    public void drive(double driveSpeed, double angle) {
        driveMotor.set(TalonFXControlMode.PercentOutput, driveSpeed);
        setAngle(angle);
    }

    public void noAction() {
        controller.calculate(0, 0);
        controller.reset();
    }

    public void zeroEncoder() {
        // encoder.setPosition(0);
        parser.zero(getAngle());
    }

    public double getAngle() {
        return encoder.getAbsolutePosition();
    }

    public TalonFX getDriveMotor() {
        return driveMotor;
    }

    public TalonFX getSteerMotor() {
        return steerMotor;
    }

    private void setAngle(double angle) {
        controller.setSetpoint(angle);
        if (controller.atSetpoint()) {
            controller.calculate(parser.Parse(getAngle()));
            controller.reset();
        } else {
            steerMotor.set(TalonFXControlMode.PercentOutput, controller.calculate(parser.Parse(getAngle())));
        } 
    }
}
