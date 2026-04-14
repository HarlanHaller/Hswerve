// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package frc.robot.utilites;

/** Add your docs here. */
public class PIDParser {
    private double proportion;
    private double offset;

    /**
     * Creates a PIDSourceParser helper which will parse encoder values for a PID loop
     * 
     * @param proportion a proportion to multiply by.
     * @param offset a offset to zero a given input (the offset is applied first)
     */
    public PIDParser(double proportion, double offset) {
        this.proportion = proportion;
        this.offset = offset;
    }

    /**
     * Creates a PIDSourceParser helper which will parse encoder values for a PID loop
     * 
     * @param proportion a proportion to multiply by.
     */
    public PIDParser(double proportion) {
        this(proportion, 0);
    }

    /**
     * Creates a PIDSourceParser helper which will parse encoder values for a PID loop
     */
    public PIDParser() {
        this(1, 0); 
    }

    /**
     *  Parses input
     * @param input the input to parse
     * @return the parsed input
     */
    public double Parse(double input) {
        return (input + offset) * proportion;
    }

    /**
     * Makes parser return 0 when the input is the current value.
     * @param current the value to be parsed to 0.
     * @return the new offset for continence.
     */
    public double zero(double current) {
        offset=-current;
        return offset;
    }
}
