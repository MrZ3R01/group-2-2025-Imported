package frc.robot.subsystems;

import static edu.wpi.first.units.Units.RotationsPerSecond;
import static edu.wpi.first.units.Units.Second;
import static edu.wpi.first.units.Units.Volts;

import java.util.function.DoubleSupplier;

import com.ctre.phoenix6.SignalLogger;
import com.ctre.phoenix6.configs.TalonFXConfiguration;
import com.ctre.phoenix6.controls.MotionMagicVelocityVoltage;
import com.ctre.phoenix6.controls.VoltageOut;
import com.ctre.phoenix6.hardware.TalonFX;
import com.ctre.phoenix6.signals.InvertedValue;

import edu.wpi.first.math.MathUtil;
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.SubsystemBase;
import edu.wpi.first.wpilibj2.command.sysid.SysIdRoutine;

public class Shooter extends SubsystemBase {
    public static final class Constants {
        public static final int SHOOTER_MOTOR_ID = 4; // Shooter motor ID
        public static final double SHOOTER_CURRENT_LIMIT = 30; // Current limit for shooter motor
        public static final InvertedValue SHOOTER_MOTOR_INVERTED = InvertedValue.CounterClockwise_Positive; // Motor inversion

        // PID Speed Setpoints 
        public static final double SHOOTER_IDLE_SPEED = 10; // Idle speed
        public static final double SHOOTER_SHOOTING_SPEED = 30; // Shooting speed


        public static final double MOTOR_TO_MECHANISM_RADIANS = Math.PI; // Conversion factor from encoder rotations to mechanism rotations

        public static final double kS = 0.11791;
        public static final double kV = 0.29201;
        public static final double kA = 0.0069899;
        public static final double kP = 0.3878;
        public static final double kI = 0.0;
        public static final double kD = 0.0;
        public static final double MAX_ACCELERATION = 50.0;
        public static final double MAX_JERK = 35.0;

        public static final double SPEED_TOLERANCE = 1; // Tolerance for speed control in Radians per second
    }

    private TalonFX shooterMotor = new TalonFX(Constants.SHOOTER_MOTOR_ID);
    private final VoltageOut voltageControl = new VoltageOut(0.0).withEnableFOC(true);

    private MotionMagicVelocityVoltage shooterControl = new MotionMagicVelocityVoltage(0);

    public Shooter() {
        // Initialize shooter motor
        TalonFXConfiguration shooterConfig = new TalonFXConfiguration();

        shooterConfig.MotorOutput
                .withInverted(Constants.SHOOTER_MOTOR_INVERTED);
        shooterConfig.CurrentLimits
                .withStatorCurrentLimit(Constants.SHOOTER_CURRENT_LIMIT)
                .withStatorCurrentLimitEnable(true);

        shooterConfig.Feedback.SensorToMechanismRatio = Constants.MOTOR_TO_MECHANISM_RADIANS;
        
        shooterConfig.Slot0.kS = Constants.kS;
        shooterConfig.Slot0.kV = Constants.kV;
        shooterConfig.Slot0.kA = Constants.kA;
        shooterConfig.Slot0.kP = Constants.kP;
        shooterConfig.Slot0.kI = Constants.kI;
        shooterConfig.Slot0.kD = Constants.kD;
        shooterConfig.MotionMagic.MotionMagicAcceleration = Constants.MAX_ACCELERATION;
        shooterConfig.MotionMagic.MotionMagicJerk = Constants.MAX_JERK;

        shooterMotor.getConfigurator().apply(shooterConfig);

        System.out.println("Shooter initialized");
    }

    public Command spinShooter3V() {
        return this.run(() -> 
            shooterMotor.setVoltage(3.0)
        );
    }


    public Command runShooterAtSpeed(DoubleSupplier speed){
        return this.run(() -> {
            shooterMotor.setControl(shooterControl.withVelocity(speed.getAsDouble()));
        });
    }

    public boolean atSpeed(){
        return Math.abs(shooterControl.getVelocityMeasure().in(RotationsPerSecond) -shooterMotor.getVelocity().getValueAsDouble()) <= Constants.SPEED_TOLERANCE;
    }


    public void runShooter(double voltage){
        shooterMotor.setControl(voltageControl.withOutput(MathUtil.clamp(voltage, -12.0, 12.0)));
    }

    private SysIdRoutine sysIdRoutine = new SysIdRoutine(
        new SysIdRoutine.Config(
             null,
            Volts.of(4),
            Second.of(5),
            (state) -> SignalLogger.writeString("state", state.toString())
        ),
        new SysIdRoutine.Mechanism(
            voltage -> runShooter(voltage.magnitude()),
            null,
            this
        )
    );

    public Command sysIdQuasistatic(SysIdRoutine.Direction direction) {
        return sysIdRoutine.quasistatic(direction);
     }

     public Command sysIdDynamic(SysIdRoutine.Direction direction) {
        return sysIdRoutine.dynamic(direction);
     }


    public void periodic(){
    SmartDashboard.putNumber("Shooter/Velocity", shooterMotor.getVelocity().getValueAsDouble());
    SmartDashboard.putNumber("Shooter/MotorVoltage", shooterMotor.getMotorVoltage().getValueAsDouble());
}



}


