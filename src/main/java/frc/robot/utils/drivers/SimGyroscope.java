package frc.robot.utils.drivers;

import frc.robot.utils.math.Rotation2;

public final class SimGyroscope extends Gyroscope {
	@Override
	public void calibrate() {}

	@Override
	public Rotation2 getUnadjustedAngle() {
		return Rotation2.ZERO;
	}

	@Override
	public double getUnadjustedRate() {
		return 0.0;
	}
}