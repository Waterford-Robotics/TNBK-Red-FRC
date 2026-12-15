// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package frc.robot.subsystems;

import edu.wpi.first.wpilibj.motorcontrol.Talon;
import edu.wpi.first.wpilibj2.command.SubsystemBase;
import frc.robot.Constants.ShooterConstants;

public class Shooter extends SubsystemBase {

  private Talon m_indexer = new Talon(ShooterConstants.k_indexerMotorID);
  private Talon m_shooter = new Talon(ShooterConstants.k_shooterMotorID);
  /** Creates a new ExampleSubsystem. */
  public Shooter() {}

  @Override
  public void periodic() {
    // This method will be called once per scheduler run
  }

  @Override
  public void simulationPeriodic() {
    // This method will be called once per scheduler run during simulation
  }
  public void index() {
    m_indexer.set(ShooterConstants.k_indexerRunSpeed);
  }

  public void reverseIndex() {
    m_indexer.set(-ShooterConstants.k_indexerRunSpeed);
  }

  public void shoot() {
    m_shooter.set(ShooterConstants.k_shooterRunSpeed);
  }

  public void reverseShooter() {
    m_shooter.set(-ShooterConstants.k_shooterRunSpeed);
  }

  public void stopIndexing() {
    m_indexer.stopMotor();
  }

  public void stopShooting() {
    m_shooter.stopMotor();
  }
}
