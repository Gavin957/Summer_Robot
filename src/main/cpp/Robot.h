#include <array>
// src/main/include/Robot.h
#pragma once
#include "units/length.h"
#include <frc/TimedRobot.h>
#include <frc/Joystick.h>
#include <frc/kinematics/SwerveDriveKinematics.h>
#include <frc/geometry/Translation2d.h>
#include <array>
#include <memory>
#include "SwerveModule.h"

class Robot : public frc::TimedRobot {
public:
  Robot() = default;
  void RobotInit() override;
  void TeleopPeriodic() override;
ctre::phoenix6::hardware::Pigeon2 m_pigeon{11, "Pigeon2"};  // CAN ID 11; adjust as needed
private:
  // Joysticks
  frc::Joystick m_moveStick{0};   // joystick index 0 for translation
  frc::Joystick m_turnStick{1};   // joystick index 1 for rotation

  // Pigeon2 (gyro)
  //ctre::phoenix6::hardware::Pigeon2 m_pigeon{Constants::kPigeonId};

  // Swerve kinematics (4 modules)
  frc::SwerveDriveKinematics<4> m_kinematics {
    /*frc::Translation2d( Constants::kWheelBaseMeters / 2.0,Constants::kTrackWidthMeters / 2.0;*/
                                                             /*frc::Translation2d(Constants::kWheelBaseMeters/2.0,  Constants::kTrackWidthMeters/2.0),   // front-left
                                                               frc::Translation2d(Constants::kWheelBaseMeters/2.0, -Constants::kTrackWidthMeters/2.0),   // front-right
                                            //Uh               frc::Translation2d(-Constants::kWheelBaseMeters/2.0,  Constants::kTrackWidthMeters/2.0),  // rear-left
                                                               frc::Translation2d(-Constants::kWheelBaseMeters/2.0, -Constants::kTrackWidthMeters/2.0)   // rear-right */
      #include <frc/geometry/Translation2d.h>
#include <units/length.h>

frc::Translation2d(
    units::meter_t{Constants::kWheelBaseMeters / 2.0},
    units::meter_t{Constants::kTrackWidthMeters / 2.0}
), // front-left

frc::Translation2d(
    units::meter_t{Constants::kWheelBaseMeters / 2.0},
    units::meter_t{-Constants::kTrackWidthMeters / 2.0}
), // front-right

frc::Translation2d(
    units::meter_t{-Constants::kWheelBaseMeters / 2.0},
    units::meter_t{Constants::kTrackWidthMeters / 2.0}
), // rear-left

frc::Translation2d(
    units::meter_t{-Constants::kWheelBaseMeters / 2.0},
    units::meter_t{-Constants::kTrackWidthMeters / 2.0}
) // rear-right
  };

  // Modules (order matches kinematics constructor order)
  SwerveModule m_frontLeft  {Constants::kFrontLeftDriveCan,  Constants::kFrontLeftSteerCan,  Constants::kFrontLeftCancoder,  Constants::kFrontLeftAngleOffsetDeg};
  SwerveModule m_frontRight {Constants::kFrontRightDriveCan, Constants::kFrontRightSteerCan, Constants::kFrontRightCancoder, Constants::kFrontRightAngleOffsetDeg};
  SwerveModule m_rearLeft   {Constants::kRearLeftDriveCan,   Constants::kRearLeftSteerCan,   Constants::kRearLeftCancoder,   Constants::kRearLeftAngleOffsetDeg};
  SwerveModule m_rearRight  {Constants::kRearRightDriveCan,  Constants::kRearRightSteerCan,  Constants::kRearRightCancoder,  Constants::kRearRightAngleOffsetDeg};

  //array<SwerveModule*,4> m_modules { &m_frontLeft, &m_frontRight, &m_rearLeft, &m_rearRight }; CHECK LATER
};
