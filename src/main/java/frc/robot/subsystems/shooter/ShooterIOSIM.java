// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package frc.robot.subsystems.shooter;

import edu.wpi.first.math.system.plant.DCMotor;
import edu.wpi.first.wpilibj.simulation.FlywheelSim;
import edu.wpi.first.wpilibj.smartdashboard.Mechanism2d;
import edu.wpi.first.wpilibj.smartdashboard.MechanismLigament2d;
import edu.wpi.first.wpilibj.smartdashboard.MechanismRoot2d;
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import edu.wpi.first.wpilibj2.command.SubsystemBase;

public class ShooterIOSIM implements ShooterIO {

  private Mechanism2d m_mech;
  private MechanismRoot2d m_root;
  private MechanismLigament2d m_armligament;
  /** Creates a new SubsystemIOSIM. */
  public ShooterIOSIM() {
    m_mech = new Mechanism2d(0, 0);
    m_root = m_mech.getRoot("", 0, 0);
    m_armligament = m_root.append(new MechanismLigament2d(null, 0, 0));
  }


  public void setSpeed(double speed) {
    m_armligament.setAngle(m_armligament.getAngle() + speed);

    SmartDashboard.putData("", m_mech);
  }
}
