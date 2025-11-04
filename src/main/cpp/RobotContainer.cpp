// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

#include "RobotContainer.h"

#include <frc2/command/button/Trigger.h>
//#include <frc2/command/CommandJoystick.h>
#include "commands/Autos.h"
//#include "commands/ExampleCommand.h"
#include <frc2/command/button/CommandXboxController.h>
//frc2::CommandJoystick.h
#include <frc2/command/button/CommandJoystick.h>
#include <frc2/command/InstantCommand.h>

RobotContainer::RobotContainer() {
  // Initialize all of your commands and subsystems here

  // Configure the button bindings
  //ConfigureBindings();
}

void RobotContainer::ConfigureBindings() {
  // Configure your trigger bindings here

  // Schedule `ExampleCommand` when `exampleCondition` changes to `true`
  /*frc2::Trigger([this] {
    return m_subsystem.ExampleCondition();
  }).OnTrue(ExampleCommand(&m_subsystem).ToPtr()); */

  // Schedule `ExampleMethodCommand` when the Joystick's B button is
  // pressed, cancelling on release.
  //m_driverController.Button().WhileTrue(m_subsystem.ExampleMethodCommand());
}
//For auto use this fuction 

//frc2::CommandPtr RobotContainer::GetAutonomousCommand() {
  // An example command will be run in autonomous
  //return autos::ExampleAuto(&m_subsystem);
//}
