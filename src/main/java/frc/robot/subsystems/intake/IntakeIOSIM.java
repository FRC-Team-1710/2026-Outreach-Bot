// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package frc.robot.subsystems.intake;

// import edu.wpi.first.wpilibj.smartdashboard.Mechanism2d;
// import edu.wpi.first.wpilibj.smartdashboard.MechanismLigament2d;
// import edu.wpi.first.wpilibj.smartdashboard.MechanismRoot2d;
import frc.robot.utils.MechanismUtil.IntakeVisualSim;
import frc.robot.utils.MechanismUtil;

public class IntakeIOSIM implements IntakeIO {
  /** Creates a new IntakeIOSIM. */
  //Mechanism2d m_intake = new Mechanism2d(3, 3);
 // MechanismRoot2d m_root = m_intake.getRoot("intake", 1, 1);
  private final IntakeVisualSim m_intakeVisualSim;
  
  
  //MechanismLigament2d m_ligament = m_root.append(new MechanismLigament2d("roller", 2, 4));
  public IntakeIOSIM() {
    m_intakeVisualSim = new MechanismUtil().new IntakeVisualSim("intake", .25, .125);
  }
  
  

  @Override
  public void updateInputs(ShooterIOInputs input) {}

  public void stopMotor(){
    m_intakeVisualSim.updateRoller(0);
  }
	public void moveMotors(double speed){
    m_intakeVisualSim.updateRoller(speed);
  }
	
}
