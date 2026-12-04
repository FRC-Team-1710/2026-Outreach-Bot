// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package frc.robot.subsystems.indexer;

import com.ctre.phoenix6.hardware.TalonFX;

import edu.wpi.first.wpilibj2.command.SubsystemBase;
import frc.robot.Constants;
import frc.robot.subsystems.indexer.IndexerIO.Indexer_State;

public class Indexer extends SubsystemBase {
	private final IndexerIO m_io;
	private final TalonFX m_flyWheel;

	private Indexer_State m_state;

	public Indexer(IndexerIO io) {
		this.m_io = io;
		this.m_state = Indexer_State.IDLE;
		this.m_flyWheel = new TalonFX(Constants.MotorIDs.FlyWheelID);
	}

  public void setRandom() {
    m_io.setSpeed(Math.random());
  }


	public void periodic()
	{
		switch (this.m_state) {
			case IDLE: {
				break;
			}

			case INATKING: {

				break;
			}

			case INDEXING: {

				break;
			}
		}
	}


	public Indexer_State getState()
	{
		return this.m_state;
	}

	public void setState(Indexer_State state)
	{
		if (this.m_state == Indexer_State.INDEXING) return;
		
		this.m_state = state;
	}
}
