// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package frc.robot;

/**
 * The Constants class provides a convenient place for teams to hold robot-wide numerical or boolean
 * constants. This class should not be used for any other purpose. All constants should be declared
 * globally (i.e. public static). Do not put anything functional in this class.
 *
 * <p>It is advised to statically import this class (or one of its inner classes) wherever the
 * constants are needed, to reduce verbosity.
 */
public final class Constants {

	public static final class Drivers
	{
		public static enum Modes
		{
			ONE_BUTTON_SHOOT,
			TWO_BUTTON_SHOOT
		};

		public static final Modes Shoot_Mode = Modes.TWO_BUTTON_SHOOT;
	}

	public static final class MotorIDs
	{
		public static final int FlyWheelID = 31;
		public static final int IntakeID_A = 1;
		public static final int IntakeID_B = 2;

	}

	public static final class Swerve {
		public static final double DRIVETRAIN_MAX_SPEED = 1;
		public static final double DRIVETRAIN_SLOW_SPEED = 0.5;
	
		public static final int DRIVETRAIN_FRONT_RIGHT_ANGLE_MOTOR = 2;
		public static final int DRIVETRAIN_FRONT_RIGHT_ANGLE_ENCODER = 0;
		public static final int DRIVETRAIN_FRONT_RIGHT_DRIVE_MOTOR = 3;
		public static final double FLOffset = 0;
	
		public static final int DRIVETRAIN_FRONT_LEFT_ANGLE_MOTOR = 4;
		public static final int DRIVETRAIN_FRONT_LEFT_ANGLE_ENCODER = 1;
		public static final int DRIVETRAIN_FRONT_LEFT_DRIVE_MOTOR = 5;
		public static final double FROffset = 0;
	
		public static final int DRIVETRAIN_BACK_LEFT_ANGLE_MOTOR = 6;
		public static final int DRIVETRAIN_BACK_LEFT_ANGLE_ENCODER = 2;
		public static final int DRIVETRAIN_BACK_LEFT_DRIVE_MOTOR = 7;
		public static final double BLOffset = 0;
	
		public static final int DRIVETRAIN_BACK_RIGHT_ANGLE_MOTOR = 8;
		public static final int DRIVETRAIN_BACK_RIGHT_ANGLE_ENCODER = 3;
		public static final int DRIVETRAIN_BACK_RIGHT_DRIVE_MOTOR = 9;
		public static final double BROffset = 0;
	  }

	public static final class Intake{
		public static final double INTAKE_DEFAULT_SPEED = .1;
		public static final double OUTTAKE_DEFAULT_SPEED = -.1;
	}
}
