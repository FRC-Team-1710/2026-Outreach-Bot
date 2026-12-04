// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package frc.robot.subsystems.indexer;

import com.ctre.phoenix6.controls.DutyCycleOut;
import com.ctre.phoenix6.controls.PositionVoltage;
import com.ctre.phoenix6.hardware.TalonFX;

import edu.wpi.first.wpilibj2.command.SubsystemBase;

public class IndexerIOCTRE extends SubsystemBase {
  /** Creates a new IndexerIOCTRE. */
  public IndexerIOCTRE() {}

  private final TalonFX indexerMotor = new TalonFX(0);
  public void setSpeed(double speed) {
    indexerMotor.set(speed);
  }
}
