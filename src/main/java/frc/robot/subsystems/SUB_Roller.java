package frc.robot.subsystems;

import com.ctre.phoenix6.configs.TalonFXConfiguration;
import com.ctre.phoenix6.hardware.TalonFX;
import com.ctre.phoenix6.signals.InvertedValue;
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import edu.wpi.first.wpilibj2.command.SubsystemBase;
import frc.robot.Constants;
import frc.robot.RobotContainer;
import frc.robot.utils.Alert;

public class SUB_Roller extends SubsystemBase {
    // Initiliazes values and objects used in subsystem
    private TalonFX roller;
    private static SUB_Roller INSTANCE = null;
    public static SUB_Roller getInstance (){
        if (INSTANCE == null) {
            INSTANCE = new SUB_Roller();
        } 
        return INSTANCE;
    }

    private SUB_Roller () {
        //Defines motors with IDs and what controller
        roller = new TalonFX(Constants.Roller.kINTAKE_MOTOR_CANID);
        configureMotors();
    }

    private void configureMotors(){
        //Creates config for motors
        TalonFXConfiguration talonConfig = new TalonFXConfiguration(); //Creates new TalonFX Config
        // Roller Kraken targets:
        // - Stator: 50-60A
        // - Supply: 45-50A
        // - Lower: 30-35A
        // - Ramp: 0.2-0.4s
        // Start in the middle so the roller still bites notes quickly without pulling hard sustained current.
        talonConfig.CurrentLimits.StatorCurrentLimitEnable = true;
        talonConfig.CurrentLimits.StatorCurrentLimit = 55;
        talonConfig.CurrentLimits.SupplyCurrentLimitEnable = true; // Battery-side protection
        talonConfig.CurrentLimits.SupplyCurrentLimit = 48;
        talonConfig.CurrentLimits.SupplyCurrentLowerLimit = 32;
        talonConfig.CurrentLimits.SupplyCurrentLowerTime = 1.0;
        // Small ramps reduce inrush current while keeping intake response fast.
        talonConfig.OpenLoopRamps.VoltageOpenLoopRampPeriod = 0.2;
        talonConfig.OpenLoopRamps.DutyCycleOpenLoopRampPeriod = 0.2;
        talonConfig.ClosedLoopRamps.VoltageClosedLoopRampPeriod = 0.2;
        talonConfig.ClosedLoopRamps.DutyCycleClosedLoopRampPeriod = 0.2;
        talonConfig.ClosedLoopRamps.TorqueClosedLoopRampPeriod = 0.2;
        talonConfig.MotorOutput.Inverted = InvertedValue.CounterClockwise_Positive; // Makes it so positive values make the motor spin CC
        roller.getConfigurator().apply(talonConfig); //Applies Config to the intake roller
    }


    //Sets voltage of intake roller
    public void setVolts(double speed){
        roller.setVoltage(speed);
    }

    //Sets speed of intake roller
    public void set(double speed){
        roller.set(speed);
    }
    //Returns RPM of intake roller
    public double rollerRPM(){
        return roller.getVelocity().getValue().baseUnitMagnitude();
    }

    // Logs everything every periodic
    public void periodic() {
        if (RobotContainer.highShouldAlert) {
            SmartDashboard.putNumber("Roller/RollerRPM", rollerRPM()); //puts roller motor RPM into Smart Dashboard

            
            SmartDashboard.putNumber("Roller/Roller Encoder Pos", roller.getPosition().getValueAsDouble());


            SmartDashboard.putNumber("Roller/Roller Stator Current", roller.getStatorCurrent().getValueAsDouble()); //Return stator current of intake roller
            SmartDashboard.putNumber("Roller/Roller Supply Current", roller.getSupplyCurrent().getValueAsDouble());
            
            SmartDashboard.putNumber("Roller/Roller Motor Voltage", roller.getMotorVoltage().getValueAsDouble());

            Alert.alertKraken(roller);
        }
        if (RobotContainer.slowShouldAlert) {
            SmartDashboard.putNumber("Roller/Roller Torque Current", roller.getTorqueCurrent().getValueAsDouble());
            SmartDashboard.putNumber("Roller/Roller Device Temp", roller.getDeviceTemp().getValueAsDouble());
            SmartDashboard.putNumber("Roller/Roller Processor Temp", roller.getProcessorTemp().getValueAsDouble());
            SmartDashboard.putNumber("Roller/Roller Supply Voltage", roller.getSupplyVoltage().getValueAsDouble());
        }
    }

    
}
