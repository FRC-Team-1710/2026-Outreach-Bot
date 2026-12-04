// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package frc.robot.subsystems.intake;


import com.revrobotics.spark.SparkMax;
import com.revrobotics.spark.SparkLowLevel.MotorType;

import frc.robot.Constants;

public class IntakeIOCTRE implements IntakeIO {
 
  private final SparkMax m_intakeA;
  private final SparkMax m_intakeB;
  public IntakeIOCTRE(){
    this.m_intakeA = new SparkMax(Constants.MotorIDs.IntakeID_A, MotorType.kBrushless);
    this.m_intakeB = new SparkMax(Constants.MotorIDs.IntakeID_B, MotorType.kBrushless);
  }

  @Override
  public void updateInputs(ShooterIOInputs input) {}

  public void stopMotor(){
    m_intakeA.set(0);
    m_intakeB.set(0);
  }
	public void moveMotors(double speed){
    m_intakeA.set(speed);
    m_intakeB.set(speed);
  }



  


}

