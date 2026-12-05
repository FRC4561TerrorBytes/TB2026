// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package frc.robot.subsystems.elevator;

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

  private final MedianFilter positionFilter = new MedianFilter(5);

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

  public static double getPositionFromAngles(double deg1, double deg2) {
  deg1 = ((deg1 % 360.0) + 360.0) % 360.0;
  deg2 = ((deg2 % 360.0) + 360.0) % 360.0;

  int r1 = (int) ((deg1 / 360.0) * Constants.ELEVATOR_CANCODER_1_TEETH);
  int r2 = (int) ((deg2 / 360.0) * Constants.ELEVATOR_CANCODER_2_TEETH);

  if (r1 >= Constants.ELEVATOR_CANCODER_1_TEETH) r1 = 0;
  if (r2 >= Constants.ELEVATOR_CANCODER_2_TEETH) r2 = 0;

  r1 = (Constants.ELEVATOR_CANCODER_1_TEETH - r1) % Constants.ELEVATOR_CANCODER_1_TEETH;

  int val1 = r1 * Constants.ELEVATOR_CANCODER_1_KEY; // r1 * 19
  int val2 = r2 * Constants.ELEVATOR_CANCODER_2_KEY; // r2 * 324

  int totalSteps = (val1 + val2) % Constants.ELEVATOR_MAX_STEPS;
  double inchesPerStep = Constants.ELEVATOR_MAX_RANGE / Constants.ELEVATOR_MAX_STEPS;

  double filteredInches = Constants.ELEVATOR_MAX_RANGE - (totalSteps * inchesPerStep);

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
    io.updateAbsolutePosition(absoluteInches);
  }
}
