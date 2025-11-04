// src/main/cpp/SwerveModule.cpp
//wpi::math::MathUsageId
//package frc.robot.DriveSystem;
#include "SwerveModule.h"
#include <frc/geometry/Rotation2d.h>
#include <algorithm>
#include <cmath>
//#include "ctre/phoenix/motorcontrol/can/WPI_TalonSRX.h"
//#include "ctre/phoenix/motorcontrol/ControlMode.h"
//mutable ctre::phoenix6::hardware::core::CoreCANcoder m_cancoder;
//ctre::phoenix6::hardware::TalonFX m_driveMotor; //error: no matching function for call to 'ctre::phoenix6::hardware::TalonFX::TalonFX()' 11 | ctre::phoenix6::hardware::TalonFX m_driveMotor;
  //ctre::phoenix6::hardware::TalonFX m_steerMotor; //no matching function for call to 'ctre::phoenix6::hardware::TalonFX::TalonFX()' 12 |   ctre::phoenix6::hardware::TalonFX m_steerMotor;
  //ctre::phoenix6::hardware::CANcoder m_cancoder; // error: no matching function for call to 'ctre::phoenix6::hardware::CANcoder::CANcoder()'13 |   ctre::phoenix6::hardware::CANcoder m_cancoder;

double SwerveModule::GetAbsolutePositionDegrees() {
    // your implementation
}

static double NormalizeAngleDeg(double angle) {
  // normalize to [-180, 180)
  while (angle >= 180.0) angle -= 360.0;
  while (angle < -180.0) angle += 360.0;
  return angle;
  //this is used for wheel turning 
}

SwerveModule::SwerveModule(int driveCanId, int steerCanId, int cancoderId, double angleOffsetDeg)
  : m_driveMotor(driveCanId),
    m_steerMotor(steerCanId),
    m_cancoder(cancoderId),
    m_turnPID(Constants::kSteerP, Constants::kSteerI, Constants::kSteerD),
    m_angleOffsetDeg(angleOffsetDeg)
    {
  
 //m_driveMotor.ConfigFactoryDefault(0,0,0);
 // m_steerMotor.ConfigFactoryDefault(0,0,0);
  //m_cancoder.ConfigFactoryDefault(1,0,0);

  // Optional: tune motor inverts here (depends on wiring)              Don't need currently
  // m_driveMotor.SetInverted(...);           Don't need currently
  // m_steerMotor.SetInverted(...);           Don't need currently

  // Configure CANCoder (units = degrees)
  //ctre::phoenix6::hardware::CANcoderConfiguration cfg;
  //cfg.magnetOffsetDegrees = 0.0; // keep as 0 
  //m_cancoder.ConfigAllSettings(cfg);

  // Turn PID: make angle wrap-around behave correctly
  m_turnPID.EnableContinuousInput(-180.0, 180.0);

  // Optional soft limits & ramp rates can be configured here via Talon API
  // e.g. m_driveMotor.ConfigOpenloopRamp(0.2);
}
  frc::SwerveModuleState SwerveModule::GetDistance() {
    double angleDeg = m_cancoder.GetAbsolutePosition().GetValue().value() - m_angleOffsetDeg;
    angleDeg = NormalizeAngleDeg(angleDeg);
    return {0_mps, frc::Rotation2d{units::degree_t{angleDeg}}};
} 

///*
frc::SwerveModuleState SwerveModule::GetState()  {
  //ctre::phoenix6::hardware::core::CoreCANcoder m_cancoder; // not const

// Just fixing complier erros this need later units::degree_t angle = m_cancoder.GetAbsolutePosition().GetValue() - units::degree_t{m_angleOffsetDeg};
 double angleDeg;
  //angleDeg = NormalizeAngleDeg(angleDeg);
  

  // So return zero for speed here (or read the Falcon if you set up sensor conversions).
  return {units::meters_per_second_t{0.0}, frc::Rotation2d(units::degree_t(angleDeg))};
} //*/

//void SwerveModule::GetAbsolutePosition().GetValue() {
  //double absPos = GetAbsolutePositionDegrees();

//double GetAbsolutePositionDegrees();

  // If you want the Talon integrated sensor to match the CANCoder, do the math here
  // (requires correct steering gear ratio). If you don't use the Talon's integrated sensor
  // for steering closed-loop, this can be left empty.
  //
  // Example (if you decided to sync Talon sensor):
  // double absoluteDeg = m_cancoder.GetAbsolutePosition() - m_angleOffsetDeg;
  // double motorRotations = absoluteDeg / 360.0 * Constants::kSteerMotorToWheelRatio;
  // double ticks = motorRotations * Constants::kFalconTicksPerRev;
   //m_steerMotor.SetSelectedSensorPosition((int)ticks);
//}

void SwerveModule::SetDesiredState(double speedMetersPerSecond, double angleDeg) {
  // Read current absolute module angle (deg)
  double currentAngleDeg = m_cancoder.GetAbsolutePosition().GetValue().value() - m_angleOffsetDeg;

  currentAngleDeg = NormalizeAngleDeg(currentAngleDeg);

  // First, choose the shortest way to achieve the requested angle:

  double delta = NormalizeAngleDeg(angleDeg - currentAngleDeg);

  // If rotating more than 90°, it's shorter to reverse wheel direction and add/subtract 180°
  if (std::abs(delta) > 90.0) {
    // flip
     if (delta > 0.0) angleDeg -= 180.0;
    else angleDeg += 180.0;
    speedMetersPerSecond = -speedMetersPerSecond;
    // re-normalize
    angleDeg = NormalizeAngleDeg(angleDeg);
    delta = NormalizeAngleDeg(angleDeg - currentAngleDeg);
  }

  // Steering: run software PID (input in degrees) -> output [-kSteerMaxOutput, kSteerMaxOutput]
  double turnOutput = m_turnPID.Calculate(currentAngleDeg, angleDeg);
  // clamp
   if (turnOutput > Constants::kSteerMaxOutput) turnOutput = Constants::kSteerMaxOutput;
   if (turnOutput < -Constants::kSteerMaxOutput) turnOutput = -Constants::kSteerMaxOutput;

  // Send outputs to hardware
  // Drive: map speed->percent output (open-loop)
  double out = 0.0;
  // guard small deadband
  if (std::abs(speedMetersPerSecond) < Constants::kDriveDeadband) {
    out = 0.0;
  } else {
  units::meters_per_second_t speedMetersPerSecond = 4.0_mps;  // Example desired speed
constexpr units::meters_per_second_t kMaxSpeedMetersPerSecond = 5.0_mps;

double normalizedOutput = (speedMetersPerSecond / kMaxSpeedMetersPerSecond).value();

// Clamp to [-1, 1]
if (normalizedOutput > 1.0) normalizedOutput = 1.0;
if (normalizedOutput < -1.0) normalizedOutput = -1.0;

// Convert to voltage
units::volt_t voltageOutput = normalizedOutput * 12_V;

// Send to motor
m_driveMotor.SetVoltage(voltageOutput);

  double out = speedMetersPerSecond / Constants::kMaxSpeedMetersPerSecond;
    // clamp to [-1,1]
   if (out > 1.0) out = 1.0;
   if (out < -1.0) out = -1.0;
  }
  ctre::phoenix6::controls::DutyCycleOut driveRequest(out);
ctre::phoenix6::controls::DutyCycleOut steerRequest(turnOutput);

m_driveMotor.SetControl(driveRequest);
m_steerMotor.SetControl(steerRequest);


          //m_driveMotor.Set(ctre::phoenix::motorcontrol::ControlMode::PercentOutput); out;                   //FIX LATER
          //m_steerMotor.Set(ctre::phoenix::motorcontrol::ControlMode::PercentOutput); turnOutput;
}
