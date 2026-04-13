package frc.robot.subsystems;

import com.revrobotics.spark.SparkLowLevel.MotorType;
import com.revrobotics.spark.SparkMax;
import com.revrobotics.spark.config.SparkMaxConfig;

import edu.wpi.first.math.controller.PIDController;
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import edu.wpi.first.wpilibj2.command.SubsystemBase;
import frc.robot.Constants;
import frc.robot.RobotContainer;

public class SUB_Arm extends SubsystemBase {
    private enum ArmMode {
        IDLE,
        MOVING_DOWN,
        HOLDING_DOWN,
        MOVING_UP
    }

    // Initiliazes values and objects used in subsystem
    public static boolean extended;
    // Mr Lange said to increase pid from .001 to .01
    private PIDController controller = new PIDController(0.005, 0, 0);
    private SparkMax arm;
    private SparkMax armFollower;
    private boolean stickUp = false;
    private boolean stickDown = false;
    private int periodicCountFault = 0;
    private static SUB_Arm INSTANCE = null;
    private boolean intakeArmAndRollersUntil = false;
    private ArmMode armMode = ArmMode.IDLE;
    // Use the smallest hold output that keeps the arm planted on the note.
    // If the arm still lifts during intake, increase the magnitude in small steps:
    // -0.04 -> -0.05 -> -0.06.
    private static final double kHoldDownOutput = -0.04;
    // Enter hold mode once we are close to the bottom or see the arm load up there.
    private static final double kDownDetectToleranceDeg = 4.0;
    private static final double kDownCurrentDetectAmps = 20.0;

    public static SUB_Arm getInstance (){
        if (INSTANCE == null) {
            INSTANCE = new SUB_Arm();
        } 
        return INSTANCE;
    }

    private SUB_Arm () {
        //Defines motors with IDs and what controller
        arm = new SparkMax(Constants.Arm.kARM_MOTOR_CANID, MotorType.kBrushless);
        armFollower = new SparkMax(Constants.Arm.kARM_FOLLOWER_MOTOR_CANID, MotorType.kBrushless);
        configureMotors();
    }

    private void configureMotors(){
        //Creates config for motors
        SparkMaxConfig config = new SparkMaxConfig();
        config.encoder.positionConversionFactor(360.0 / 23); // Converts rotations to degrees, Thrifty bot cycloial gearbox 23:1
        config.encoder.velocityConversionFactor((360.0 / 23) / 60.0); // Converts RPM to deg/sec
        // Arm Sparks: 30-35A is a good target range. Start at 30A to reduce brownout risk.
        // If the arm struggles to recover upward, raise carefully toward 35A.
        config.smartCurrentLimit(30); // Sets stall limit for motor in amps
        config.inverted(true); //Inverts motor
        arm.configure(config, SparkMax.ResetMode.kResetSafeParameters, SparkMax.PersistMode.kPersistParameters); //Sets persist parameters
        SparkMaxConfig followerConfig = new SparkMaxConfig(); //Creates follower spark max config
        followerConfig.follow(arm, true); // Makes follower opposite compared to leader
        followerConfig.smartCurrentLimit(30); // Match leader current limit
        armFollower.configure(followerConfig, SparkMax.ResetMode.kResetSafeParameters, SparkMax.PersistMode.kPersistParameters);  //Sets persist parameters
    }



    // Logs everything every periodic
    public void periodic() {
        if (RobotContainer.highShouldAlert) {
            
            SmartDashboard.putNumber("Arm/Arm Encoder Pos", arm.getEncoder().getPosition()); //Returns angle of intake arm

            SmartDashboard.putNumber("Arm/Arm Output Current", arm.getOutputCurrent()); //Returns how much current is going into the intake arm motors

            SmartDashboard.putBoolean("Arm/Stick Up", stickUp);  
            SmartDashboard.putBoolean("Arm/Stick Down", stickDown);
        }
        if (RobotContainer.slowShouldAlert) {
            SmartDashboard.putNumber("Arm/Arm Bus Voltage", arm.getBusVoltage());

            SmartDashboard.putNumber("Arm/Arm Motor Temp", arm.getMotorTemperature());
        }
        if (periodicCountFault > 0) {
            periodicCountFault--;
        }
    }

    //sets arm to speed put in method
    public void setArm(double speed) {
        armMode = ArmMode.IDLE;
        if (arm.getOutputCurrent() > Constants.Arm.kARM_FAULT_AMPS) {
            periodicCountFault+=2;
        }
        if (periodicCountFault > 12) {
            //if speed is going up when faults are high the arm is up
            if (speed > 0) {
                stickUp = true;
                stickDown = false;
                arm.getEncoder().setPosition(Constants.Arm.kARM_TOP_SETPOINT);
            //If speed is negative when faults are high the arm is down
            } else if (speed < 0) {
                stickUp = false;
                stickDown = true;
                arm.getEncoder().setPosition(Constants.Arm.kARM_BOTTOM_SETPOINT);
            }
            speed = 0;
        }
        //if arm is up and it moves down then it is set to no longer being up
        if (stickUp) {
            if (speed < 0) {
                stickUp = false;
            } else {
                speed = 0;
            }
        }
        //if arm is down and it moves up then it is set to being no longer down.
        if (stickDown) {
            if (speed > 0) {
                stickDown = false;
            } else {
                speed = 0;
            }
        }
        //sets speed of arm motor
        arm.set(speed);
        
    }


    //sets arm to speed put in method
    public void setArmSlick(double speed) {
        armMode = ArmMode.IDLE;
        if (arm.getOutputCurrent() > Constants.Arm.kARM_FAULT_AMPS) {
            periodicCountFault+=2;
        }
        if (periodicCountFault > 12) {
            //if speed is going up when faults are high the arm is up
            if (speed > 0) {
                stickUp = true;
                stickDown = false;
                arm.getEncoder().setPosition(Constants.Arm.kARM_TOP_SETPOINT);
            //If speed is negative when faults are high the arm is down
            } else if (speed < 0) {
                stickUp = false;
                stickDown = true;
                arm.getEncoder().setPosition(Constants.Arm.kARM_BOTTOM_SETPOINT);
            }
            speed = 0;
        }
        //sets speed of arm motor
        arm.set(speed);
        
    }

    //Retuns if arm is extended
    public boolean isExtended() {
        return extended;
    }

    private boolean shouldEnterHoldDown() {
        boolean nearBottom = Math.abs(arm.getEncoder().getPosition() - Constants.Arm.kARM_BOTTOM_SETPOINT)
                < kDownDetectToleranceDeg;
        boolean loadedAtBottom = arm.getOutputCurrent() > kDownCurrentDetectAmps;
        return nearBottom || loadedAtBottom;
    }

    //Makes arm go down based on PID
    public void intakeArmDown() {
        // Two-stage intake arm control:
        // 1. Drive down normally until the arm reaches the floor/stop.
        // 2. Switch to a tiny hold output so we keep the arm down without burning 30A.
        if (armMode != ArmMode.HOLDING_DOWN) {
            armMode = ArmMode.MOVING_DOWN;
        }

        if (armMode == ArmMode.MOVING_DOWN) {
            double output = controller.calculate(arm.getEncoder().getPosition(), Constants.Arm.kARM_BOTTOM_SETPOINT);
            setArmSlick(output);
            armMode = ArmMode.MOVING_DOWN;

            if (shouldEnterHoldDown()) {
                stickUp = false;
                stickDown = true;
                armMode = ArmMode.HOLDING_DOWN;
            }
        } else if (armMode == ArmMode.HOLDING_DOWN) {
            arm.set(kHoldDownOutput);
        }
    }
    public void intakeArmTest() {
        armMode = ArmMode.IDLE;
        arm.set(-.6);
    }

    //Makes arm go up based on PID
    public void intakeArmUp() {
        armMode = ArmMode.MOVING_UP;
        setArm(controller.calculate(arm.getEncoder().getPosition(), Constants.Arm.kARM_TOP_SETPOINT)); 
    }

    //Returns if arm is down
    public boolean isArmDownReached() {
        return Math.abs(arm.getEncoder().getPosition() - Constants.Arm.kARM_BOTTOM_SETPOINT) < 3.0;
    }

    //Returns if arm is up
    public boolean isArmUpReached() {
        return Math.abs(arm.getEncoder().getPosition() - Constants.Arm.kARM_TOP_SETPOINT) < 3.0;
    }
}
