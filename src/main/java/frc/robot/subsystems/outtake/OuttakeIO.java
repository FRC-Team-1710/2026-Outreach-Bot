package frc.robot.subsystems.outtake;

public interface OuttakeIO {
	
	public enum Outtake_State
	{
		IDLE,
		INTAKING,
		OUTTAKING
	}

	class OuttakeIOInputs {
		public Outtake_State state;
	}

	public void updateInputs(OuttakeIOInputs input);
}