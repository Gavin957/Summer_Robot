// src/main/include/Constants.h
#pragma once

#include <units/length.h>
#include <units/velocity.h>
#include <units/time.h>
#include <units/acceleration.h>
#include <units/angular_velocity.h>  // NEW: For radians_per_second_t

namespace Constants {
    inline constexpr auto kMaxAngularSpeed = 4.0_rad_per_s;  // CHANGED: Units type (adjust value if needed; 4 rad/s ~229°/s—typical is 1-3)

    // -------------------
    // CAN IDs (edit if your wiring is changed to be different)
    // -------------------
    // Drive motors (one per module)
    inline constexpr int kFrontLeftDriveCan = 21;
    inline constexpr int kRearLeftDriveCan  = 22;
    inline constexpr int kFrontRightDriveCan= 23;
    inline constexpr int kRearRightDriveCan = 24;

    // Steer motors (one per module)
    inline constexpr int kFrontLeftSteerCan = 25;
    inline constexpr int kRearLeftSteerCan  = 26;
    inline constexpr int kFrontRightSteerCan= 27;
    inline constexpr int kRearRightSteerCan = 28;

    // CANCoders (absolute module angle sensors)
    inline constexpr int kFrontLeftCancoder  = 51;
    inline constexpr int kRearLeftCancoder   = 52;
    inline constexpr int kFrontRightCancoder = 53;
    inline constexpr int kRearRightCancoder  = 54;

    // Pigeon2 CAN ID (set to whatever you gave the Pigeon on CAN)
    inline constexpr int kPigeonId = 11; // <<--- change if different

    // -------------------
    // Wheel diameter: 3.25 inches -> meters
    // 3.25 in * 0.0254 m/in = 0.08255 m
    inline constexpr double kWheelDiameterMeters = 0.08255;
    // circumference = pi * d = 0.25933847355383743 m
    inline constexpr double kWheelCircumferenceMeters = 0.25933847355383743;

    // Chassis: 25" front-to-back and left-to-right -> 0.635 m
    inline constexpr double kWheelBaseMeters  = 0.635; // front-back
    inline constexpr double kTrackWidthMeters = 0.635; // left-right

    // -------------------
    // Drive / steering conversion placeholders
    // -------------------
    // IMPORTANT: set these to your module gear ratios (motor revolutions per wheel revolution).
    // If you don't know them yet, leave as placeholders and use percent-output driving for initial tests.
    inline constexpr double kDriveMotorToWheelRatio = 1.0; // motor revs per wheel rev (PUT REAL VALUE)
    inline constexpr double kSteerMotorToWheelRatio = 1.0; // motor revs per wheel rev (PUT REAL VALUE)

    // Falcon integrated encoder ticks per motor revolution
    inline constexpr double kFalconTicksPerRev = 2048.0;

    // -------------------
    // Control tuning & limits (start values; you must tune)
    // -------------------
    // Maximum commanded speed (m/s) used to convert speeds -> percent output for open-loop drive.
    // Pick a conservative starting value (4 m/s is typical upper bound for many robots).
    inline constexpr auto kMaxSpeedMetersPerSecond = 4.0_mps;  // CHANGED: Units type

    // Steering PID (software PID controlling the steer motor percent output)
    // Start small and use Phoenix Tuner / test to adjust.
    inline constexpr double kSteerP = 0.06;
    inline constexpr double kSteerI = 0.01;
    inline constexpr double kSteerD = 0.1;

    // Max output from steering PID to motor (helps protect gearboxes while tuning)
    inline constexpr double kSteerMaxOutput = 0.5;

    // Drive open-loop ramp / deadband (you can adjust in code if desired)
    inline constexpr double kDriveDeadband = 0.02;

    // -------------------
    // Per-module CANCoder angle offsets (degrees)
    // -> These are the offsets to make "0°" correspond to your module's forward direction.
    // Set these once you physically zero/align each module.
    // -------------------
    inline constexpr double kFrontLeftAngleOffsetDeg  = 0.0; // set after calibration
    inline constexpr double kRearLeftAngleOffsetDeg   = 0.0;
    inline constexpr double kFrontRightAngleOffsetDeg = 0.0;
    inline constexpr double kRearRightAngleOffsetDeg  = 0.0;

} // namespace Constants