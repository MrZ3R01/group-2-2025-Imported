package frc.robot.subsystems;

import com.ctre.phoenix6.configs.TalonFXConfiguration;
import com.ctre.phoenix6.hardware.TalonFX;
import com.ctre.phoenix6.signals.InvertedValue;
import com.ctre.phoenix6.signals.NeutralModeValue;

import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.SubsystemBase;

public class Intake extends SubsystemBase {

    public static final class Constants {
        public static final int INTAKE_MOTOR_ID = 3; // Intake motor ID
        public static final double INTAKE_CURRENT_LIMIT = 30; // Current limit for intake motor
        public static final InvertedValue INTAKE_MOTOR_INVERTED = InvertedValue.CounterClockwise_Positive; // Motor inversion
    }

    private TalonFX intakeMotor = new TalonFX(Constants.INTAKE_MOTOR_ID);

    public Intake() {
        TalonFXConfiguration intakeConfig = new TalonFXConfiguration();
        intakeConfig.MotorOutput
                .withInverted(Constants.INTAKE_MOTOR_INVERTED)
                .withNeutralMode(NeutralModeValue.Brake);
        intakeConfig.CurrentLimits
                .withStatorCurrentLimit(Constants.INTAKE_CURRENT_LIMIT)
                .withStatorCurrentLimitEnable(true);

        intakeMotor.getConfigurator().apply(intakeConfig);
        
        System.out.println("Intake initialized");
    }

    public Command runIntake() {
        return this.run(() -> 
            intakeMotor.setVoltage(3.0)
        );
    }

    public Command stopIntake() {
        return this.run(() -> 
            intakeMotor.setVoltage(0.0)
        );
    }

    public void periodic(){
    SmartDashboard.putNumber("Intake/MotorVoltage", intakeMotor.getMotorVoltage().getValueAsDouble());
}
}
