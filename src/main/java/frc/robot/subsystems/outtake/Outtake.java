// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package frc.robot.subsystems.outtake;

import edu.wpi.first.wpilibj2.command.SubsystemBase;
import frc.robot.subsystems.outtake.OuttakeIO.Outtake_State;

public class Outtake extends SubsystemBase {

	private Outtake_State m_state;

	public Outtake() {
		this.m_state = Outtake_State.IDLE;
	}


	public void periodic()
	{
		switch (this.m_state) {
			case IDLE: {
				break;
			}

			case INTAKING: {
				break;
			}

			case OUTTAKING: {
				break;
			}
		}
	}


	public Outtake_State getState()
	{
		return this.m_state;
	}

	public void setState(Outtake_State state)
	{
		this.m_state = state;
	}
}
