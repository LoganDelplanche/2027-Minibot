// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package frc.robot;

import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.sysid.SysIdRoutine.Direction;
import edu.wpi.first.wpilibj.smartdashboard.SendableChooser;
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import edu.wpi.first.wpilibj2.command.button.CommandXboxController;
import frc.robot.Constants.OperatorConstants;
import frc.robot.subsystems.ArmSubsystem;
import frc.robot.subsystems.DriveSubsystem;
import frc.robot.subsystems.DriveSubsystem.SysIdSide;

public class RobotContainer {
  private final DriveSubsystem m_drive = new DriveSubsystem();
  private final ArmSubsystem m_arm = new ArmSubsystem();

  private final CommandXboxController m_driver =
      new CommandXboxController(OperatorConstants.kDriverControllerPort);
  
      private final SendableChooser<Command> m_chooser = new SendableChooser<>();

  public RobotContainer() {
    m_drive.setDefaultCommand(
        m_drive.arcadeDriveClosedLoopCommand(() -> -m_driver.getLeftY(), () -> -m_driver.getRightX()));

    m_driver.a().onTrue(m_arm.goToCommand(0.0, 0.0));
    m_driver.y().onTrue(m_arm.goToRetractFirstCommand(80.0, 0.55));
    m_driver.start().onTrue(m_arm.homeElevatorCommand());
    m_driver.leftBumper().whileTrue(
        m_arm.manualControlCommand(
            () -> -m_driver.getLeftY(), () -> -m_driver.getRightY()));

    // m_driver.a().whileTrue(m_drive.tankDriveOpenLoopCommand(
    //     () -> -m_driver.getLeftY(), () -> -m_driver.getRightY()));
    // m_driver.b().whileTrue(m_drive.tankDriveClosedLoopCommand(
    //     () -> -m_driver.getLeftY(), () -> -m_driver.getRightY()));
    // m_driver.x().whileTrue(m_drive.arcadeDriveOpenLoopCommand(
    //     () -> -m_driver.getLeftY(), () -> -m_driver.getRightX()));

    // SysId tests
    for (SysIdSide side : SysIdSide.values()) {
      String n = side.name().substring(1); // Left / Right / Both
      m_chooser.addOption(n + " Quasistatic Fwd", m_drive.sysIdQuasistatic(side, Direction.kForward));
      m_chooser.addOption(n + " Quasistatic Rev", m_drive.sysIdQuasistatic(side, Direction.kReverse));
      m_chooser.addOption(n + " Dynamic Fwd", m_drive.sysIdDynamic(side, Direction.kForward));
      m_chooser.addOption(n + " Dynamic Rev", m_drive.sysIdDynamic(side, Direction.kReverse));
    }
    SmartDashboard.putData("Auto Chooser", m_chooser);
  }

  public Command getAutonomousCommand() {
    return m_chooser.getSelected();
  }
}