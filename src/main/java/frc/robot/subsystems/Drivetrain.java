package frc.robot.subsystems;

import java.util.function.DoubleSupplier;

import com.ctre.phoenix6.configs.TalonFXConfiguration;
import com.ctre.phoenix6.hardware.TalonFX;
import com.ctre.phoenix6.signals.InvertedValue;
import com.ctre.phoenix6.signals.NeutralModeValue;

import edu.wpi.first.wpilibj.drive.DifferentialDrive;
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.SubsystemBase;

public class Drivetrain extends SubsystemBase {
    
    public static final class Constants {

        public static final int LEFT_MOTOR_ID = 2;
        public static final int RIGHT_MOTOR_ID = 1;

        public static final double LEFT_CURRENT_LIMIT = 25.0;
        public static final double RIGHT_CURRENT_LIMIT = 25.0;

        public static final InvertedValue LEFT_MOTOR_INVERTED = InvertedValue.CounterClockwise_Positive;
        public static final InvertedValue RIGHT_MOTOR_INVERTED = InvertedValue.Clockwise_Positive;
    }

    private TalonFX leftMotor = new TalonFX(Constants.LEFT_MOTOR_ID);
    private TalonFX rightMotor = new TalonFX(Constants.RIGHT_MOTOR_ID);

    private TalonFXConfiguration leftConfig = new TalonFXConfiguration();
    private TalonFXConfiguration rightConfig = new TalonFXConfiguration();


    public Drivetrain() {
        leftConfig.MotorOutput
                .withInverted(Constants.LEFT_MOTOR_INVERTED)
                .withNeutralMode(NeutralModeValue.Brake);
        leftConfig.CurrentLimits
                .withStatorCurrentLimit(Constants.LEFT_CURRENT_LIMIT)
                .withStatorCurrentLimitEnable(true);

        leftMotor.getConfigurator().apply(leftConfig);

        rightConfig.MotorOutput
                .withInverted(Constants.RIGHT_MOTOR_INVERTED)
                .withNeutralMode(NeutralModeValue.Brake);
        rightConfig.CurrentLimits
                .withStatorCurrentLimit(Constants.RIGHT_CURRENT_LIMIT)
                .withStatorCurrentLimitEnable(true);

        rightMotor.getConfigurator().apply(rightConfig);

        System.out.println("Drivetrain initialized");
    }
    private DifferentialDrive drivetrain = new DifferentialDrive(
        x -> leftMotor.setVoltage(x * 12), // Set voltage instead of speed to prevent
        x -> rightMotor.setVoltage(x * 12) // issues when battery voltage drops
    );

    public Command tankDrive(DoubleSupplier left, DoubleSupplier right){
        return run(() -> 
            drivetrain.arcadeDrive(
                left.getAsDouble(),
                right.getAsDouble()
            )
    ).withName("drivetrain.tankDrive");
    }

    public Command stopDrivetrain(){
        return run(() -> drivetrain.tankDrive(
                0,0
            )).withName("drivetrain.stop");
    }
    public void periodic(){
        SmartDashboard.putNumber("leftMotor/MotorVoltage", leftMotor.getMotorVoltage().getValueAsDouble());
        SmartDashboard.putNumber("rightMotor/MotorVoltage", rightMotor.getMotorVoltage().getValueAsDouble());
    }
}
