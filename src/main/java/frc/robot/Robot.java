// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package frc.robot;

import edu.wpi.first.util.sendable.Sendable;
import edu.wpi.first.util.sendable.SendableBuilder;
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.CommandScheduler;
import edu.wpi.first.wpilibj2.command.Commands;
import edu.wpi.first.wpilibj2.command.button.RobotModeTriggers;
import org.littletonrobotics.junction.LoggedRobot;

public class Robot extends LoggedRobot implements Sendable {
    private RobotContainer m_robotContainer;
    private Command m_autonomousCommand;

    @Override
    public void robotInit() {
        m_robotContainer = new RobotContainer();
        SmartDashboard.putData("Robot Lifecycle", this);
    }

    @Override
    public void robotPeriodic() {
        m_robotContainer.updateTelemetry();

        if (isEnabled()) {
            CommandScheduler.getInstance().schedule(m_robotContainer.runAutomaticTargeting());
        }
        
        CommandScheduler.getInstance().run();
        
        if (isEnabled()) {
            m_robotContainer.handleTrenchStow();
        }
    }

    @Override
    public void autonomousInit() {
        m_autonomousCommand = m_robotContainer.getAutonomousCommand();
        if (m_autonomousCommand != null) {
            CommandScheduler.getInstance().schedule(m_autonomousCommand);
            SmartDashboard.putData("Running Auto Command", m_autonomousCommand);
            RobotModeTriggers.autonomous().onFalse(Commands.runOnce(m_autonomousCommand::cancel));
        }
    }

    @Override
    public void autonomousPeriodic() {}

    @Override
    public void teleopInit() {
        if (m_autonomousCommand != null) {
            m_autonomousCommand.cancel();
        }
    }

    @Override
    public void teleopPeriodic() {}

    @Override
    public void disabledInit() {}

    @Override
    public void disabledPeriodic() {}

    @Override
    public void testInit() {
        CommandScheduler.getInstance().cancelAll();
    }

    @Override
    public void testPeriodic() {}

    @Override
    public void simulationInit() {}

    @Override
    public void simulationPeriodic() {}

    @Override
    public void initSendable(SendableBuilder builder) {}
}