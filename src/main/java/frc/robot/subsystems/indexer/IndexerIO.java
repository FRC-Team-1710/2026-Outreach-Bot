package frc.robot.subsystems.indexer;

public interface IndexerIO {

	public enum Indexer_State
	{
		IDLE,
		INATKING,
		INDEXING
	}

	  public default void setSpeed(double speed){
	  }
	  	
}