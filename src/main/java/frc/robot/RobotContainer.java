// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package frc.robot;

import static edu.wpi.first.units.Units.MetersPerSecond;
import static edu.wpi.first.units.Units.RadiansPerSecond;
import static edu.wpi.first.units.Units.RotationsPerSecond;

import com.ctre.phoenix6.swerve.SwerveModule.DriveRequestType;
import com.ctre.phoenix6.swerve.SwerveRequest;

import edu.wpi.first.math.MathUtil;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.Commands;
import edu.wpi.first.wpilibj2.command.InstantCommand;
import edu.wpi.first.wpilibj2.command.button.CommandXboxController;
import edu.wpi.first.wpilibj2.command.button.JoystickButton;
import edu.wpi.first.wpilibj2.command.button.RobotModeTriggers;
import frc.robot.Constants.ControllerConstants;
import frc.robot.generated.TunerConstants;
import frc.robot.subsystems.CommandSwerveDrivetrain;
import frc.robot.subsystems.Shooter;

public class RobotContainer {
    private double MaxSpeed = 1.0 * TunerConstants.kSpeedAt12Volts.in(MetersPerSecond); // kSpeedAt12Volts desired top speed
    private double MaxAngularRate = RotationsPerSecond.of(0.75).in(RadiansPerSecond); // 3/4 of a rotation per second max angular velocity

    /* Setting up bindings for necessary control of the swerve drive platform */
    private final SwerveRequest.FieldCentric drive = new SwerveRequest.FieldCentric()
            .withDeadband(MaxSpeed * 0.1).withRotationalDeadband(MaxAngularRate * 0.1) // Add a 10% deadband
            .withDriveRequestType(DriveRequestType.OpenLoopVoltage); // Use open-loop control for drive motors
    private final SwerveRequest.SwerveDriveBrake brake = new SwerveRequest.SwerveDriveBrake();
    private final SwerveRequest.PointWheelsAt point = new SwerveRequest.PointWheelsAt();

    private final Telemetry logger = new Telemetry(MaxSpeed);

    private final CommandXboxController m_driverController = new CommandXboxController(ControllerConstants.k_driverControllerPort);
    public final CommandSwerveDrivetrain drivetrain = TunerConstants.createDrivetrain();

    private final Shooter m_shooterSubsystem = new Shooter();

    public RobotContainer() {
        configureBindings();
    }

    private void configureBindings() {
        // Note that X is defined as forward according to WPILib convention,
        // and Y is defined as to the left according to WPILib convention.
        drivetrain.setDefaultCommand(
            // Drivetrain will execute this command periodically
            drivetrain.applyRequest(() ->
                drive.withVelocityX(MathUtil.applyDeadband(m_driverController.getLeftY(),ControllerConstants.k_controllerDeadband) * MaxSpeed) // Drive forward with negative Y (forward)
                    .withVelocityY(MathUtil.applyDeadband(m_driverController.getLeftX(),ControllerConstants.k_controllerDeadband) * MaxSpeed) // Drive left with negative X (left)
                    .withRotationalRate(MathUtil.applyDeadband(-m_driverController.getRightX(), ControllerConstants.k_controllerDeadband) * MaxAngularRate) // Drive counterclockwise with negative X (left)
            )
        );

        // Zero NavX, start on driver
		  new JoystickButton(m_driverController.getHID(), ControllerConstants.k_Start)
        .onTrue(
          new InstantCommand(() -> drivetrain.resetGyro(),drivetrain)
        );


     
      // Idle while the robot is disabled. This ensures the configured
      // neutral mode is applied to the drive motors while disabled.
      final var idle = new SwerveRequest.Idle();
      RobotModeTriggers.disabled().whileTrue(
          drivetrain.applyRequest(() -> idle).ignoringDisable(true)
        );

        
      //X wheels
      m_driverController.b().whileTrue(drivetrain.XWheels());
        

      new JoystickButton(m_driverController.getHID(), ControllerConstants.k_leftBumper)
        .whileTrue(
            Commands.startEnd(m_shooterSubsystem::index, m_shooterSubsystem::stopIndexing, m_shooterSubsystem)
          );

      new JoystickButton(m_driverController.getHID(), ControllerConstants.k_rightBumper)
        .whileTrue(
            Commands.startEnd(m_shooterSubsystem::shoot, m_shooterSubsystem::stopShooting, m_shooterSubsystem)
          );

      drivetrain.registerTelemetry(logger::telemeterize);
    }

    public Command getAutonomousCommand() {
      return Commands.none();
    }
}
