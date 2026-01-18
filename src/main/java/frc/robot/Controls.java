package frc.robot;

import com.ctre.phoenix6.SignalLogger;

import edu.wpi.first.wpilibj2.command.Commands;
import edu.wpi.first.wpilibj2.command.button.CommandXboxController;
import edu.wpi.first.wpilibj2.command.sysid.SysIdRoutine.Direction;
import frc.robot.subsystems.Drivetrain;
import frc.robot.subsystems.Feeder;
import frc.robot.subsystems.Intake;
import frc.robot.subsystems.Shooter;


public class Controls {
    public static void configureControls(Drivetrain drivetrain,Feeder feeder,Shooter shooter,Intake intake) {
        CommandXboxController controller = new CommandXboxController(0);
        // Configure controls here
        drivetrain.setDefaultCommand(drivetrain.tankDrive(() -> controller.getLeftY(), () -> controller.getRightX()*-1));
        
        feeder.setDefaultCommand(feeder.stopFeeder());
        controller.x().whileTrue(feeder.runFeeder());

        shooter.setDefaultCommand(shooter.runShooterAtSpeed(() -> Shooter.Constants.SHOOTER_IDLE_SPEED));
         controller.y().whileTrue(Commands.either(
            Commands.parallel(
                shooter.runShooterAtSpeed(() -> Shooter.Constants.SHOOTER_SHOOTING_SPEED),
                feeder.runFeeder(),
                intake.runIntake()),
            shooter.runShooterAtSpeed(() -> Shooter.Constants.SHOOTER_SHOOTING_SPEED),
            () -> shooter.atSpeed()));

        controller.y().whileTrue(shooter.runShooterAtSpeed(() -> Shooter.Constants.SHOOTER_SHOOTING_SPEED));

        intake.setDefaultCommand(intake.stopIntake());
        controller.a().whileTrue(intake.runIntake());
    }

    public static void shooterSysID(Shooter shooter){
        CommandXboxController controller = new CommandXboxController(0);

        controller.a().whileTrue(shooter.sysIdQuasistatic(Direction.kForward));
        controller.b().whileTrue(shooter.sysIdQuasistatic(Direction.kReverse));
        controller.x().whileTrue(shooter.sysIdDynamic(Direction.kForward));
        controller.y().whileTrue(shooter.sysIdDynamic(Direction.kReverse));

        controller.leftBumper().onTrue(Commands.runOnce(SignalLogger::start));
        controller.rightBumper().onTrue(Commands.runOnce(SignalLogger::stop));

    }
}
