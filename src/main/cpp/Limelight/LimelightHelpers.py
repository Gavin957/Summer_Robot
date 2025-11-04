#//Limelight trajectory use buttond for diffrent paths github.com/team-190/2k25-Robot-code/blob/main/src/main/java/frc/robot/commands/AutonomousCommands.java


#run the math for moving direction based on april tag here

#def calculate_distance(tx): 
#    """
#    Calculate distance from Limelight to target using tx offset.
#    """
#    #this was not here orginaly
#    angle_to_target_deg = CAMERA_ANGLE + tx
#    angle_to_target_rad = math.radians(angle_to_target_deg)
#    distance = (TARGET_HEIGHT - CAMERA_HEIGHT) / math.tan(angle_to_target_rad) #switch to postion - offset to get angle to drive at
#    return distance
'''
#include <networktables/NetworkTableInstance.h>
#include <frc/geometry/Transform3d.h>

class Limelight {
public:
    Limelight() = default;

    bool HasTarget() {
        return nt::NetworkTableInstance::GetDefault()
            .GetTable("limelight")
            ->GetNumber("tv", 0) == 1;
            if GetNumber("tv", 0) == 1
            then get = double GetTX()
            else delay 0.1 
    }

    double GetTX() {
        return nt::NetworkTableInstance::GetDefault()
            .GetTable("limelight")
            ->GetNumber("tx", 0.0);
    }

    double GetTY() {
        return nt::NetworkTableInstance::GetDefault()
            .GetTable("limelight")
            ->GetNumber("ty", 0.0);
    }

    double GetTA() {
        return nt::NetworkTableInstance::GetDefault()
            .GetTable("limelight")
            ->GetNumber("ta", 0.0);
    }

    // If using AprilTag 3D pose estimation:
    std::vector<double> GetBotPose() {
        return nt::NetworkTableInstance::GetDefault()
            .GetTable("limelight")
            ->GetNumberArray("botpose_targetspace", std::vector<double>(6, 0.0));
    }
};





'''