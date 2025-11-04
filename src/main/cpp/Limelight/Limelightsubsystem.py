# limelight_distance_template.py
# Python template for reading Limelight data and calculating distance

from networktables import NetworkTables
import math
import time

ROBOT_IP = "10.0.61.2"  # Replace with your team number's IP scheme

# === CONFIGURATION ===
CAMERA_HEIGHT = 0.5       # meters (example: 80 cm from floor) adjust for robot
TARGET_HEIGHT = 0.8       # meters (example: high goal center) adjust for april tag position
CAMERA_ANGLE = 90.0       # degrees (mounting angle of Limelight) adjust for the angle of the limelights

def connect_to_networktables():
    NetworkTables.initialize(server=ROBOT_IP)
    while not NetworkTables.isConnected():
        print("Connecting to NetworkTables")
        time.sleep(1.0)
    print("Connected to NetworkTables")

def get_limelight_data():
    table = NetworkTables.getTable("limelight")
    tx = table.getNumber("tx", 0.0)
    ty = table.getNumber("ty", 0.0)
    ta = table.getNumber("ta", 0.0)
    tv = table.getNumber("tv", 0.0)
    return tx, ty, ta, tv
#line below used to have ty in the ()
def calculate_distance(ty): 
    """
    Calculate distance from Limelight to target using ty offset.
    """
    angle_to_target_deg = CAMERA_ANGLE + ty
    angle_to_target_rad = math.radians(angle_to_target_deg)
    distance = (TARGET_HEIGHT - CAMERA_HEIGHT) / math.tan(angle_to_target_rad)
    return distance

#def calculate_distance(tx): 
#    """
#    Calculate distance from Limelight to target using tx offset.
#    """
#    #this was not here orginaly
#    angle_to_target_deg = CAMERA_ANGLE + tx
#    angle_to_target_rad = math.radians(angle_to_target_deg)
#    distance = (TARGET_HEIGHT - CAMERA_HEIGHT) / math.tan(angle_to_target_rad) #switch to postion - offset to get angle to drive at
#    return distance

def main():
    connect_to_networktables()

    while True:
        tx, ty, ta, tv = get_limelight_data()

        if tv == 1:  # Target detected
            distance = calculate_distance(ty)
            print(f"Target detected! Distance: {distance:.2f} m, Offset X: {tx:.2f}°, Area: {ta:.2f}%")
            # Example: Use distance for shooter speed calculation
            # shooter_speed = some_function(distance)
        else:
            print("No target detected.")

        time.sleep(0.1) #time between cycles adjust if program lags or too slow to read april tag

if __name__ == "__main__":
    main()
