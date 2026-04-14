// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package frc.robot.utilites;

import edu.wpi.first.math.controller.PIDController;

/** Add your docs here. */
public class PIDConfig {

    private double kP;
    private double kI;
    private double kD;
    private double tolerance;

    public PIDConfig(double kP, double kI, double kD, double tolerance) {
        this.kP = kP;
        this.kI= kI;
        this.kD = kD;
        this.tolerance = tolerance;
    }

    public  PIDController generatePID() {
        PIDController controller = new PIDController(this.kP, this.kI, this.kD, 0.02);
        controller.setTolerance(this.tolerance);
        controller.enableContinuousInput(-180, 180);
        return controller;
    }
}