package frc.robot.subsystems.elevator;

import org.littletonrobotics.junction.AutoLog;


/** Add your docs here. */
public interface ElevatorIO {
    @AutoLog
    public static class ElevatorIOInputs {
        public double elevator1Position = 0.0;
        public double elevator2Position = 0.0;
        public double elevatorSetpoint = 0.0;
        public double elevator1StatorCurrent = 0.0;
        public double elevator1SupplyCurrent = 0.0;
        public double elevator1Voltage = 0.0;
        public double elevator1MotorTemp = 0.0;
        public double elevator2StatorCurrent = 0.0;
        public double elevator2SupplyCurrent = 0.0;
        public double elevator2Voltage = 0.0;
        public double elevator2MotorTemp = 0.0;
        public boolean elevatorMotor1Connected = false;
        public boolean elevatorEncoder1Connected = false;
        public boolean elevatorMotor2Connected = false;
        public boolean elevatorEncoder2Connected = false;
        public boolean elevatorMotorConnected = false;
        public double cancoder1Deg = 0.0;
        public double cancoder2Deg = 0.0;
        public double elevatorSpeed = 0.0;
        public double elevatorAngle = 0.0;
    }
    public default void updateInputs(ElevatorIOInputs inputs) {}

    public default void setElevatorSetpoint(double position) {}

    public default void updateAbsolutePosition(double absoluteInches) {}
    
} 