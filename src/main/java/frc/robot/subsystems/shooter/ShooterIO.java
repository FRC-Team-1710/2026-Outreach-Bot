package frc.robot.subsystems.shooter;

public interface ShooterIO {
	
	public enum Shooter_State
	{
		IDLE,
		REV,
		RPMHIGH,
		RPMLOW
	}

  public default void setSpeed(double speed){
    
  } 

}