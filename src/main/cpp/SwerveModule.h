// src/main/include/SwerveModule.h


#pragma once
#include "ctre/phoenix6/controls/DutyCycleOut.hpp"
//#include <ctre/phoenix6/hardware/TalonFX.hpp>
#include <ctre/phoenix6/TalonFX.hpp>
#include <ctre/phoenix6/CANcoder.hpp>
//ctre::phoenix6::hardware::CANcoder
#include <ctre/phoenix6/hardware/DeviceIdentifier.hpp>
#include "ctre/phoenix6/TalonFX.hpp"
#include <hal/DriverStationTypes.h>
#include <frc/geometry/Rotation2d.h>
#include <frc/kinematics/SwerveModuleState.h>
#include <frc/controller/PIDController.h>
#include "Constants.h"
//#include <ctre/Phoenix.h>
#include <frc2/command/Command.h>
#include <memory>
#include "ctre/phoenix6/TalonFX.hpp"
#include "ctre/phoenix6/CANcoder.hpp"
//#include "ctre/phoenix6/configs/TalonFXConfiguration.hpp" issue
//#include "ctre/phoenix6/configs/CANcoderConfiguration.hpp" issue
//#include "ctre/phoenix6/signals/Signals.hpp" issue
#include "ctre/phoenix6/Pigeon2.hpp"


frc::SwerveModuleState GetState();
//ctre::phoenix6::hardware::CANcoder m_cancoder;


class SwerveModule {
public:
  SwerveModule(int driveCanId, int steerCanId, int cancoderId, double angleOffsetDeg);
  
    frc::SwerveModuleState GetDistance();
    frc::SwerveModuleState GetState();
    double GetAbsolutePositionDegrees();
double absPos = GetAbsolutePositionDegrees();

    void SetDesiredState(double speedMetersPerSecond, double angleDeg);
    // frc::SwerveModuleState GetState() const;
    void ResetToAbsolute(); // call at robot init - aligns internal sensor with CANCoder

private:
  // hardware
  ctre::phoenix6::hardware::TalonFX m_driveMotor; // error: no matching function for call to 'ctre::phoenix6::hardware::TalonFX::TalonFX()' 11 | ctre::phoenix6::hardware::TalonFX m_driveMotor;
  ctre::phoenix6::hardware::TalonFX m_steerMotor;
  ctre::phoenix6::hardware::CANcoder m_cancoder;

  // steering controller (software PID driving steer motor percent output)
  frc::PIDController m_turnPID;

  // config
  double m_angleOffsetDeg; // to convert CANcoder absolute -> module zero
};
/*// src/main/include/SwerveModule.h
#pragma once
#include <frc/kinematics/SwerveModuleState.h>
#include <frc/controller/PIDController.h>
#include <ctre/phoenix6/hardware/TalonFX.hpp>
#include <ctre/phoenix6/hardware/CANcoder.hpp>
#include "Constants.h"

class SwerveModule {
public:
    SwerveModule(int driveCanId, int steerCanId, int cancoderId, double angleOffsetDeg);
    frc::SwerveModuleState GetState();  // Current state (speed, angle)
    void SetDesiredState(double speedMetersPerSecond, double angleDeg);
    void ResetToAbsolute();  // Align steer motor with CANCoder at init

private:
    // Hardware
    ctre::phoenix6::hardware::TalonFX m_driveMotor;
    ctre::phoenix6::hardware::TalonFX m_steerMotor;
    ctre::phoenix6::hardware::CANcoder m_cancoder;
    // Steering controller (software PID for steer motor)
    frc::PIDController m_turnPID{Constants::kSteerP, Constants::kSteerI, Constants::kSteerD};
    // Config
    double m_angleOffsetDeg;  // CANCoder offset to module's zero
};





*/