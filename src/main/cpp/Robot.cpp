#include "Robot.h"
#include "Constants.h"
#include <frc/kinematics/ChassisSpeeds.h>
#include <frc/kinematics/SwerveModuleState.h>
#include <frc/geometry/Rotation2d.h>
#include <frc2/command/button/CommandJoystick.h>  // If command-based; otherwise, use Joystick
#include <units/angle.h>  // For degree_t, radian_t
#include <frc/smartdashboard/SmartDashboard.h>  // For logging
#include <frc/Timer.h>  // For Wait
#include <algorithm>  // For std::abs, std::clamp
#include <ctre/phoenix6/Pigeon2.hpp>  // Core Pigeon2 class
#include <units/angle.h>                       // For units::degree_t (0_deg)
//#include ctre::phoenix6::StatusCode;
#include <string>  // For std::string in errorMsg
#include <array>   // Optional, if configuring signals in RobotInit()
//#include <ctre/phoenix6/hardware/Pigeon2.hpp>  // For Pigeon2
#include <units/velocity.h>  // For meters_per_second_t
#include <units/angular_velocity.h>  // For radians_per_second_t
#include <frc/smartdashboard/SmartDashboard.h>  // For PutString/PutNumber

#include "Robot.h"


int main() {
    return frc::StartRobot<Robot>();
}

void Robot::RobotInit() {
   
    //m_pigeon.reset();  // Zeros to 0 (CW-positive)
    m_pigeon.SetYaw(0.0_deg);
    // Optional: Flip to CCW-positive if your kinematics expect it
    // m_pigeon.SetYaw(m_pigeon.GetYaw().GetValue() * -1.0);

    frc::SmartDashboard::PutString("GyroStatus", "Legacy reset applied");
    frc::Wait(0.1_s);
}

void Robot::TeleopPeriodic() {
    // 1) Read joysticks (assume m_moveStick and m_turnStick are CommandJoystick or Joystick)
    double fwd = -m_moveStick.GetY();  // Invert Y for forward-positive
    double str = m_moveStick.GetX();   // Strafe
    double rot = m_turnStick.GetX();   // Rotation (X-axis yaw)

    // Apply deadband
    auto applyDeadband = [](double v, double dead) -> double {
    return std::abs(v) < dead ? 0.0 : v;
};
    fwd = applyDeadband(fwd, 0.05);
    str = applyDeadband(str, 0.05);
    rot = applyDeadband(rot, 0.05);

    // Clamp to [-1,1] for safety
    fwd = std::clamp(fwd, -1.0, 1.0);
    str = std::clamp(str, -1.0, 1.0);
    rot = std::clamp(rot, -1.0, 1.0);

  // 2) Scale to physical units (units propagate from Constants)
units::meters_per_second_t vx{fwd * Constants::kMaxSpeedMetersPerSecond};
units::meters_per_second_t vy{str * Constants::kMaxSpeedMetersPerSecond};
units::radians_per_second_t omega{rot * Constants::kMaxAngularSpeed};

// 3) Fetch yaw (Phoenix 6: Refresh signal for fresh data)
double yawDeg = 0.0;  // Default to 0 on fault
auto yawSignal = m_pigeon.GetYaw();
auto status = yawSignal.Refresh();  // Fetches latest value; returns StatusCode

/*if (status.IsOK()) {
    yawDeg = yawSignal.GetValue().value();  // Degrees (fresh)
    frc::SmartDashboard::PutString("GyroStatus", "Yaw OK");  // Optional: Confirm success
} else {
    // Fault: Zero speeds for safety (direct units assignment)
    vx = units::meters_per_second_t{0.0};
    vy = units::meters_per_second_t{0.0};
    omega = units::radians_per_second_t{0.0};
    
    // Fixed: Use GetErrorString() + explicit std::string for concatenation
    std::string errorMsg = std::string("Invalid yaw signal (") + status.GetErrorString() + ") - zeroing speeds";
    frc::SmartDashboard::PutString("GyroStatus", errorMsg);
} */

// 4) Field-relative ChassisSpeeds (direct units pass—no wrapping)
frc::ChassisSpeeds chassisSpeeds = frc::ChassisSpeeds::FromFieldRelativeSpeeds(
    vx, vy, omega,
    frc::Rotation2d(units::degree_t{yawDeg})
);

    // 5) Convert to module states
    auto states = m_kinematics.ToSwerveModuleStates(chassisSpeeds);

    // 6) Desaturate wheel speeds
    const double maxWheelSpeed = Constants::kMaxSpeedMetersPerSecond.value();
    double maxFound = 0.0;
    for (auto& s : states) {
        double mag = std::abs(s.speed.value());
        if (mag > maxFound) maxFound = mag;
    }
    if (maxFound > maxWheelSpeed) {
        double scale = maxWheelSpeed / maxFound;
        for (auto& s : states) {
            s.speed = units::meters_per_second_t{s.speed.value() * scale};
        }
    }

    // 7) Send to modules (assumes SetDesiredState(double speedMps, double angleDeg))
    m_frontLeft.SetDesiredState(states[0].speed.value(), states[0].angle.Degrees().value());
    m_frontRight.SetDesiredState(states[1].speed.value(), states[1].angle.Degrees().value());
    m_rearLeft.SetDesiredState(states[2].speed.value(), states[2].angle.Degrees().value());
    m_rearRight.SetDesiredState(states[3].speed.value(), states[3].angle.Degrees().value());

    // Telemetry
    frc::SmartDashboard::PutNumber("Robot Yaw", yawDeg);
    frc::SmartDashboard::PutNumber("Chassis Omega", omega.value());  // Extracts rad/s as double
    frc::SmartDashboard::PutNumber("Max Wheel Speed", maxFound);
}