// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package frc.robot.subsystems.elevator;

import org.littletonrobotics.junction.AutoLogOutput;
import org.littletonrobotics.junction.Logger;
import frc.robot.Constants;
import edu.wpi.first.math.filter.MedianFilter;
import edu.wpi.first.wpilibj.Alert;
import edu.wpi.first.wpilibj.Alert.AlertType;
import edu.wpi.first.wpilibj2.command.SubsystemBase;

public class Elevator extends SubsystemBase {
  private final ElevatorIO io;
  private final ElevatorIOInputsAutoLogged inputs = new ElevatorIOInputsAutoLogged();
  private final Alert elevatorDisconnectedAlert;

  private final MedianFilter positionFilter = new MedianFilter(3);

  public Elevator(ElevatorIO io) {
    this.io = io;
    elevatorDisconnectedAlert = new Alert("Elevator motor disconnected", AlertType.kError);
  }

  public void setElevatorSetpoint(double elevatorSetpoint) {
    io.setElevatorSetpoint(elevatorSetpoint);
  }

  public double elevatorSetpoint() {
    return inputs.elevatorSetpoint;
  }

  public double getElevatorPositionInches() {
    return positionFilter.calculate(getPositionFromAngles(inputs.cancoder1Deg, inputs.cancoder2Deg));
  }

  @AutoLogOutput
  public static double getPositionFromAngles(double deg1, double deg2) {
  deg1 = ((deg1 % 360.0) + 360.0) % 360.0; //does this instead of just deg1 % 360 to enforce positive output
  deg2 = ((deg2 % 360.0) + 360.0) % 360.0; //same thing

  double rawTeeth2 = (deg2 / 360.0) * Constants.ELEVATOR_CANCODER_2_TEETH; //doesn't round yet

  int teeth1 = (int) ((deg1 / 360.0) * Constants.ELEVATOR_CANCODER_1_TEETH + 0.5); //rounded value to get num teeth
  int teeth2 = (int) ((deg2 / 360.0) * Constants.ELEVATOR_CANCODER_2_TEETH + 0.5);

  if (teeth1 >= Constants.ELEVATOR_CANCODER_1_TEETH) teeth1 = 0;
  if (teeth2 >= Constants.ELEVATOR_CANCODER_2_TEETH) teeth2 = 0;

  teeth1 = (Constants.ELEVATOR_CANCODER_1_TEETH - teeth1) % Constants.ELEVATOR_CANCODER_1_TEETH; //inverted bc one is set as clockwise and the other is counterclockwise

  int val1 = teeth1 * Constants.ELEVATOR_CANCODER_1_KEY; // teeth1 * 19
  int val2 = teeth2 * Constants.ELEVATOR_CANCODER_2_KEY; // teeth2 * 324

  int totalSteps = (val1 + val2) % Constants.ELEVATOR_MAX_STEPS; 

  double fractionalTeeth = rawTeeth2 - Math.round(rawTeeth2);
  double exactSteps = totalSteps + fractionalTeeth;

  double inchesPerStep = Constants.ELEVATOR_MAX_RANGE / Constants.ELEVATOR_MAX_STEPS;

  double filteredInches = Constants.ELEVATOR_MAX_RANGE - (exactSteps * inchesPerStep);
  double scaledInches = (filteredInches * Constants.ELEVATOR_POSITION_SCALING_FACTOR) - Constants.ELEVATOR_ZERO_OFFSET_INCHES;

   return Math.max(0, scaledInches);
}


  @Override
  public void periodic() {
    io.updateInputs(inputs);

    Logger.processInputs("Elevator/Io", inputs);

    elevatorDisconnectedAlert.set(!inputs.elevatorMotor1Connected || !inputs.elevatorMotor2Connected);

    Logger.recordOutput("Elevator/AbsolutePositionInches", getElevatorPositionInches());

    double absoluteInches = getPositionFromAngles(inputs.cancoder1Deg, inputs.cancoder2Deg);
  }
}
