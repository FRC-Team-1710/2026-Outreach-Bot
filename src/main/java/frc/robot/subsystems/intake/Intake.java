// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package frc.robot.subsystems.intake;


import frc.robot.Constants;
import edu.wpi.first.wpilibj2.command.SubsystemBase;
import frc.robot.subsystems.intake.IntakeIO.Intake_State;

public class Intake extends SubsystemBase {

	private Intake_State m_state;
	private final IntakeIO m_IntakeIO;
	

	public Intake(IntakeIO io) {
		this.m_state = Intake_State.IDLE;
		this.m_IntakeIO = io;
	}

	public void intake(){
		m_IntakeIO.moveMotors(Constants.Intake.INTAKE_DEFAULT_SPEED);
	}

	public void outtake(){
		m_IntakeIO.moveMotors(Constants.Intake.OUTTAKE_DEFAULT_SPEED);
	}


	


	public void periodic()
	{
		switch (this.m_state) {
			case IDLE: {
				m_IntakeIO.stopMotor();
				break;
			}

			case INTAKING: {
				intake();
				break;
			}

			case OUTTAKING: {
				outtake();
				break;
			}
		}
	}


	public Intake_State getState()
	{
		return this.m_state;
	}

	public void setState(Intake_State state)
	{
		this.m_state = state;
	}


}
