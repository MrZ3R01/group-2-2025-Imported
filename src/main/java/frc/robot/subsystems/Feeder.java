package frc.robot.subsystems;

import com.ctre.phoenix6.configs.TalonFXConfiguration;
import com.ctre.phoenix6.hardware.TalonFX;
import com.ctre.phoenix6.signals.InvertedValue;
import com.ctre.phoenix6.signals.NeutralModeValue;

import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.SubsystemBase;

public class Feeder extends SubsystemBase {

    public static final class Constants {
        public static final int FEEDER_MOTOR_ID = 5; // Intake motor ID
        public static final double FEEDER_CURRENT_LIMIT = 30; // Current limit for intake motor
        public static final InvertedValue FEEDER_MOTOR_INVERTED = InvertedValue.CounterClockwise_Positive; // Motor inversion
    }

    private TalonFX feederMotor = new TalonFX(Constants.FEEDER_MOTOR_ID);

    public Feeder() {
        TalonFXConfiguration intakeConfig = new TalonFXConfiguration();
        intakeConfig.MotorOutput
                .withInverted(Constants.FEEDER_MOTOR_INVERTED)
                .withNeutralMode(NeutralModeValue.Brake);
        intakeConfig.CurrentLimits
                .withStatorCurrentLimit(Constants.FEEDER_CURRENT_LIMIT)
                .withStatorCurrentLimitEnable(true);

        feederMotor.getConfigurator().apply(intakeConfig);
        
        System.out.println("Intake initialized");
    }

    public Command runFeeder() {
        return this.run(() -> 
            feederMotor.setVoltage(6.0)
        );
    }

    public Command stopFeeder() {
        return this.run(() -> 
            feederMotor.setVoltage(0.0)
        );
    }
    
    public void periodic(){
    SmartDashboard.putNumber("Feeder/MotorVoltage", feederMotor.getMotorVoltage().getValueAsDouble());
}
}
