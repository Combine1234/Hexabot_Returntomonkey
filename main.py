# main.py - Hexapod Robot Control with PS2 Controller on Raspberry Pi Pico
# This script requires simple_servo_control.py, PS2Controller.py, and servos.py
# to be present on your Pico.

import time
from simple_servo_control import SimpleServoControl
from PS2Controller import PS2Controller

# --- Servo Channel Configuration ---
# IMPORTANT: Define the servo channels for each leg's Coxa, Femur, and Tibia.
# A hexapod has 6 legs, and typically 3 servos per leg (Coxa, Femur, Tibia),
# totaling 18 servos.
# Adjust these mappings to match your hexapod's physical wiring.
LEG_SERVOS = {
    # Leg ID: {"coxa": channel, "femur": channel, "tibia": channel}
    "FR": {"coxa": 15, "femur": 16, "tibia": 17},  # Front Right Leg
    "MR": {"coxa": 12, "femur": 13, "tibia": 14},  # Middle Right Leg
    "RR": {"coxa": 9, "femur": 10, "tibia": 11},  # Rear Right Leg
    "FL": {"coxa": 6, "femur": 7, "tibia": 8}, # Front Left Leg
    "ML": {"coxa": 3, "femur": 4, "tibia": 5}, # Middle Left Leg
    "RL": {"coxa": 0, "femur": 1, "tibia": 2}, # Rear Left Leg
}

# Group legs for a tripod gait
# Group 1: Front Right (FR), Middle Left (ML), Rear Right (RR) - These move together
# Group 2: Front Left (FL), Middle Right (MR), Rear Left (RL) - These move together
LEG_GROUP_1 = ["FR", "ML", "RR"]
LEG_GROUP_2 = ["FL", "MR", "RL"]

# Define which legs are on the left side and right side.
LEFT_SIDE_LEGS = ["FL", "ML", "RL"]
RIGHT_SIDE_LEGS = ["FR", "MR", "RR"] # This is correctly included now!

# A dictionary to store the *current* angle of each servo.
# This is crucial for incremental movements, as we adjust angles relative
# to their last known position.
# Initialize all 18 servos (0-17) to a neutral 90 degrees.
CURRENT_SERVO_ANGLES = {i: 90 for i in range(18)}

# --- GLOBAL Gait Timing and Smoothness Parameters ---
# These parameters apply to the entire robot's movement.
GAIT_STEP_DELAY_MS = 10  # Delay in milliseconds between each micro-step of servo movement
GAIT_SERVO_STEPS = 2     # Number of micro-steps for each servo to reach its target angle


# --- LEFT & RIGHT SIDE GAIT KINEMATICS PARAMETERS (Logical Angles) ---
# These are *logical* angles, meaning how they should behave if all servos were mounted identically.
# The _apply_custom_inversion function will handle the physical angle conversion based on
# leg side and servo type, and the get_adjusted_femur_lift_offset will fix the lift direction.

# Parameters for the RIGHT side legs
RIGHT_SIDE_GAIT_PARAMS = {
    #ใน
    "COXA_NEUTRAL": 90,
    #กลาง
    "FEMUR_NEUTRAL": 90,
    #นอก
    "TIBIA_NEUTRAL": 90,

    # Offsets for lifting a leg off the ground (relative to neutral)
    "FEMUR_LIFT_OFFSET": -65,
    "TIBIA_LIFT_OFFSET": -25,

    # Offsets for swinging the coxa servo (moving the leg forwards or backwards)
    "SWING_COXA_FORWARD": -15, # Physical forward movement for right coxa is smaller angle
    "SWING_COXA_BACKWARD": 15, # Physical backward movement for right coxa is larger angle

    # Magnitude for how much supporting legs push/pull the body
    "BODY_PUSH_COXA_MAGNITUDE": 35,
}

# Parameters for the LEFT side legs
# Start with identical values to the right side, then adjust if needed.
LEFT_SIDE_GAIT_PARAMS = {
    "COXA_NEUTRAL": 90,
    "FEMUR_NEUTRAL": 90,
    "TIBIA_NEUTRAL": 90,

    # Offsets for lifting a leg off the ground (relative to neutral)
    "FEMUR_LIFT_OFFSET": -50,
    "TIBIA_LIFT_OFFSET": -20,

    # Offsets for swinging the coxa servo (moving the leg forwards or backwards)
    "SWING_COXA_FORWARD": -40, # Physical forward movement for inverted left coxa means larger logical angle
    "SWING_COXA_BACKWARD": 40, # Physical backward movement for inverted left coxa means smaller logical angle

    # Magnitude for how much supporting legs push/pull the body
    "BODY_PUSH_COXA_MAGNITUDE": 35,
}


# --- Create an instance of your simplified servo control ---
# Ensure these parameters match your PCA9685 and servo setup.
servo = SimpleServoControl(
    i2c_bus=0,           # I2C bus 0 on Pico
    sda_pin=4,           # GP4 for SDA (connects to PCA9685 SDA)
    scl_pin=5,           # GP5 for SCL (connects to PCA9685 SCL)
    i2c_freq=400000,     # I2C communication speed
    pca_address=0x40,    # Default I2C address for PCA9685 (check your board)
    servo_freq=50,       # PWM frequency for servos (standard for hobby servos)
    min_us=600,          # Min pulse width for 0 degrees (adjust for MG90S or other servos)
    max_us=2400,         # Max pulse width for 180 degrees (adjust for MG90S or other servos)
    degrees=180          # Total degrees of rotation for your servos
)

# --- Initialize the servo control ---
try:
    servo.init()
    # After initialization, ensure all servos are set to a safe default, then call stand().
    for channel in range(18):
        servo.set(channel, 90) # Initial set to 90 for all, then 'stand' will apply proper neutral
        CURRENT_SERVO_ANGLES[channel] = 90
    print("All servos initialized to a default 90 degree position.")
except Exception as e:
    print(f"ERROR: Failed to initialize servo control. Exiting. Error: {e}")
    import sys
    sys.exit(1)

# --- Helper Function to Get Side-Specific Parameters ---
def get_gait_params(leg_id):
    """Returns the appropriate gait parameters for a given leg_id (left or right side)."""
    if leg_id in LEFT_SIDE_LEGS:
        return LEFT_SIDE_GAIT_PARAMS
    else: # Assume it's a right-side leg if not in LEFT_SIDE_LEGS
        return RIGHT_SIDE_GAIT_PARAMS

# --- Helper Function for Custom Angle Inversion ---
def _apply_custom_inversion(leg_id, servo_type, target_angle_val):
    """
    Applies angle inversion based on leg side and servo type as per user request:
    - Left side legs: only Coxa movement is inverted (180 - angle).
    - Right side legs: only Femur movement is inverted (180 - angle).
    - All other servo types on respective sides are not inverted.
    """
    if leg_id in LEFT_SIDE_LEGS:
        if servo_type == "coxa":
            # Invert Coxa for left-side legs
            return 180 - target_angle_val
    else: # Right side leg
        if servo_type == "femur":
            # Invert Femur for right-side legs
            return 180 - target_angle_val
            
    # No inversion for other cases (Left Femur/Tibia, Right Coxa/Tibia)
    return target_angle_val

# --- Helper Function to Get Adjusted Femur Lift Offset ---
def get_adjusted_femur_lift_offset(leg_id):
    """
    Returns the appropriate FEMUR_LIFT_OFFSET.
    For right-side legs (where femur is inverted), the sign of FEMUR_LIFT_OFFSET is flipped
    to ensure the physical movement is 'up' when logically a negative offset is desired.
    """
    params = get_gait_params(leg_id) # Get side-specific parameters
    if leg_id in LEFT_SIDE_LEGS: # Left side femur is NOT inverted by _apply_custom_inversion
        return params["FEMUR_LIFT_OFFSET"] # Use the default negative offset for 'up'
    else: # Right side femur IS inverted by _apply_custom_inversion
        return -params["FEMUR_LIFT_OFFSET"] # Invert the sign of the offset to achieve 'up'

# --- Helper Function for Smooth Servo Movements ---
def set_leg_pose(leg_id, coxa_target, femur_target, tibia_target, steps=GAIT_SERVO_STEPS, delay_ms=GAIT_STEP_DELAY_MS):
    """
    Moves all three servos of a specified leg to target angles simultaneously and smoothly
    over a specified number of steps, with a delay between each step.
    **Applies custom angle inversion for specific servos via _apply_custom_inversion.**
    Updates the CURRENT_SERVO_ANGLES dictionary for each servo moved.
    """
    coxa_channel = LEG_SERVOS[leg_id]["coxa"]
    femur_channel = LEG_SERVOS[leg_id]["femur"]
    tibia_channel = LEG_SERVOS[leg_id]["tibia"]

    # Apply custom inversion to target angles **BEFORE** calculating differences
    coxa_target_actual = _apply_custom_inversion(leg_id, "coxa", coxa_target)
    femur_target_actual = _apply_custom_inversion(leg_id, "femur", femur_target)
    tibia_target_actual = _apply_custom_inversion(leg_id, "tibia", tibia_target)

    # Get current angles to calculate differences (these are the *actual* angles previously set)
    # Default to the side-specific neutral if not tracked for some reason (shouldn't happen after init)
    params = get_gait_params(leg_id)
    current_coxa = CURRENT_SERVO_ANGLES.get(coxa_channel, params["COXA_NEUTRAL"])
    current_femur = CURRENT_SERVO_ANGLES.get(femur_channel, params["FEMUR_NEUTRAL"])
    current_tibia = CURRENT_SERVO_ANGLES.get(tibia_channel, params["TIBIA_NEUTRAL"])

    # Calculate total angle difference for each servo
    coxa_diff = coxa_target_actual - current_coxa
    femur_diff = femur_target_actual - current_femur
    tibia_diff = tibia_target_actual - current_tibia

    if steps <= 0: # Ensure at least one step for immediate movement
        steps = 1

    # Iterate through steps to smoothly transition angles
    for i in range(1, steps + 1):
        # Calculate intermediate angles for each servo based on current step
        inter_coxa = current_coxa + (i * coxa_diff / steps)
        inter_femur = current_femur + (i * femur_diff / steps)
        inter_tibia = current_tibia + (i * tibia_diff / steps)

        # Clamp angles to valid range (0-180) and convert to int
        final_coxa = max(0, min(180, int(inter_coxa)))
        final_femur = max(0, min(180, int(inter_femur)))
        final_tibia = max(0, min(180, int(inter_tibia)))

        # Set servo positions
        servo.set(coxa_channel, final_coxa)
        servo.set(femur_channel, final_femur)
        servo.set(tibia_channel, final_tibia)

        # Update current angles in the global state tracking dictionary
        CURRENT_SERVO_ANGLES[coxa_channel] = final_coxa
        CURRENT_SERVO_ANGLES[femur_channel] = final_femur
        CURRENT_SERVO_ANGLES[tibia_channel] = final_tibia

        if i < steps: # Don't delay after the very last step of a movement
            time.sleep_ms(delay_ms)


# --- Hexapod Poses ---
def sit():
    """Sets the hexapod to a predefined sitting pose with smooth transition."""
    print("Executing sit pose...")
    for leg_id in LEG_SERVOS:
        params = get_gait_params(leg_id)
        # Using default sit values if defined, otherwise using logical offsets from neutral
        set_leg_pose(leg_id, params["COXA_NEUTRAL"], params["FEMUR_NEUTRAL"] + 45, params["TIBIA_NEUTRAL"] - 45)
    time.sleep(0.5)

def sit_out():
    """Sets the hexapod to another predefined sitting-out pose with smooth transition."""
    print("Executing sit_out pose...")
    for leg_id in LEG_SERVOS:
        params = get_gait_params(leg_id)
        set_leg_pose(leg_id, params["COXA_NEUTRAL"], params["FEMUR_NEUTRAL"] - 45, params["TIBIA_NEUTRAL"] + 45)
    time.sleep(0.5)

def stand():
    """Sets all servos to a neutral standing pose with smooth transition."""
    print("Executing stand pose...")
    for leg_id in LEG_SERVOS:
        params = get_gait_params(leg_id)
        set_leg_pose(leg_id, params["COXA_NEUTRAL"], params["FEMUR_NEUTRAL"], params["TIBIA_NEUTRAL"],
                     steps=GAIT_SERVO_STEPS * 2, delay_ms=GAIT_STEP_DELAY_MS) # Longer transition to stand
    time.sleep(0.5) # Give some time after standing.


# --- Gait Implementations (Tripod Gait) ---
def walk_forward_gait():
    """
    Implements a smooth tripod gait for moving the hexapod forward.
    All logical angles are defined as if for a "normal" servo;
    _apply_custom_inversion handles the actual physical angles.
    """
    print("Executing forward tripod gait step...")

    # Phase 1: Group 2 (FL, MR, RL) supports and pushes body FORWARD.
    # Group 1 (FR, ML, RR) lifts, swings forward, and lands.

    # 1. Group 2 (supporting legs) pushes the body FORWARD.
    for leg_id in LEG_GROUP_2:
        params = get_gait_params(leg_id)
        set_leg_pose(leg_id,
                     params["COXA_NEUTRAL"] + params["BODY_PUSH_COXA_MAGNITUDE"],
                     params["FEMUR_NEUTRAL"],
                     params["TIBIA_NEUTRAL"])

    # 2. Group 1 (moving legs) LIFT
    for leg_id in LEG_GROUP_1:
        params = get_gait_params(leg_id)
        adjusted_femur_offset = get_adjusted_femur_lift_offset(leg_id)
        set_leg_pose(leg_id,
                     params["COXA_NEUTRAL"], # Maintain coxa angle initially
                     params["FEMUR_NEUTRAL"] + adjusted_femur_offset,
                     params["TIBIA_NEUTRAL"] + params["TIBIA_LIFT_OFFSET"])
    
    # 3. Group 1 (moving legs) SWING FORWARD
    for leg_id in LEG_GROUP_1:
        params = get_gait_params(leg_id)
        adjusted_femur_offset = get_adjusted_femur_lift_offset(leg_id)
        set_leg_pose(leg_id,
                     params["COXA_NEUTRAL"] + params["SWING_COXA_FORWARD"],
                     params["FEMUR_NEUTRAL"] + adjusted_femur_offset,
                     params["TIBIA_NEUTRAL"] + params["TIBIA_LIFT_OFFSET"])

    # 4. Group 1 (moving legs) LOWER
    for leg_id in LEG_GROUP_1:
        params = get_gait_params(leg_id)
        set_leg_pose(leg_id,
                     params["COXA_NEUTRAL"] + params["SWING_COXA_FORWARD"], # Keep coxa in forward swing position
                     params["FEMUR_NEUTRAL"], # Lower femur back to neutral
                     params["TIBIA_NEUTRAL"]) # Lower tibia back to neutral
    
    # 5. Group 2 (supporting legs) return to neutral coxa, completing their push phase.
    for leg_id in LEG_GROUP_2:
        params = get_gait_params(leg_id)
        set_leg_pose(leg_id,
                     params["COXA_NEUTRAL"],
                     params["FEMUR_NEUTRAL"],
                     params["TIBIA_NEUTRAL"])


    # Phase 2: Group 1 (FR, ML, RR) supports and pushes body FORWARD.
    # Group 2 (FL, MR, RL) lifts, swings forward, and lands.

    # 6. Group 1 (supporting legs) pushes the body FORWARD.
    for leg_id in LEG_GROUP_1:
        params = get_gait_params(leg_id)
        set_leg_pose(leg_id,
                     params["COXA_NEUTRAL"] + params["BODY_PUSH_COXA_MAGNITUDE"],
                     params["FEMUR_NEUTRAL"],
                     params["TIBIA_NEUTRAL"])

    # 7. Group 2 (moving legs) LIFT
    for leg_id in LEG_GROUP_2:
        params = get_gait_params(leg_id)
        adjusted_femur_offset = get_adjusted_femur_lift_offset(leg_id)
        set_leg_pose(leg_id,
                     params["COXA_NEUTRAL"], # Maintain coxa angle initially
                     params["FEMUR_NEUTRAL"] + adjusted_femur_offset,
                     params["TIBIA_NEUTRAL"] + params["TIBIA_LIFT_OFFSET"])
    
    # 8. Group 2 (moving legs) SWING FORWARD
    for leg_id in LEG_GROUP_2:
        params = get_gait_params(leg_id)
        adjusted_femur_offset = get_adjusted_femur_lift_offset(leg_id)
        set_leg_pose(leg_id,
                     params["COXA_NEUTRAL"] + params["SWING_COXA_FORWARD"],
                     params["FEMUR_NEUTRAL"] + adjusted_femur_offset,
                     params["TIBIA_NEUTRAL"] + params["TIBIA_LIFT_OFFSET"])

    # 9. Group 2 (moving legs) LOWER
    for leg_id in LEG_GROUP_2:
        params = get_gait_params(leg_id)
        set_leg_pose(leg_id,
                     params["COXA_NEUTRAL"] + params["SWING_COXA_FORWARD"], # Keep coxa in forward swing position
                     params["FEMUR_NEUTRAL"], # Lower femur back to neutral
                     params["TIBIA_NEUTRAL"]) # Lower tibia back to neutral
    
    # 10. Group 1 (supporting legs) return to neutral coxa, completing their push phase.
    for leg_id in LEG_GROUP_1:
        params = get_gait_params(leg_id)
        set_leg_pose(leg_id,
                     params["COXA_NEUTRAL"],
                     params["FEMUR_NEUTRAL"],
                     params["TIBIA_NEUTRAL"])


def walk_backward_gait():
    """
    Implements a smooth tripod gait for moving the hexapod backward.
    This is the inverse of the forward gait.
    _apply_custom_inversion handles the actual physical angles.
    """
    print("Executing backward tripod gait step...")

    # Phase 1: Group 2 (FL, MR, RL) supports and pushes body BACKWARD.
    # Group 1 (FR, ML, RR) lifts, swings backward, and lands.

    # 1. Group 2 (supporting legs) pushes the body BACKWARD.
    for leg_id in LEG_GROUP_2:
        params = get_gait_params(leg_id)
        set_leg_pose(leg_id,
                     params["COXA_NEUTRAL"] - params["BODY_PUSH_COXA_MAGNITUDE"],
                     params["FEMUR_NEUTRAL"],
                     params["TIBIA_NEUTRAL"])

    # 2. Group 1 (moving legs) LIFT
    for leg_id in LEG_GROUP_1:
        params = get_gait_params(leg_id)
        adjusted_femur_offset = get_adjusted_femur_lift_offset(leg_id)
        set_leg_pose(leg_id,
                     params["COXA_NEUTRAL"], # Maintain coxa angle initially
                     params["FEMUR_NEUTRAL"] + adjusted_femur_offset,
                     params["TIBIA_NEUTRAL"] + params["TIBIA_LIFT_OFFSET"])
    
    # 3. Group 1 (moving legs) SWING BACKWARD
    for leg_id in LEG_GROUP_1:
        params = get_gait_params(leg_id)
        adjusted_femur_offset = get_adjusted_femur_lift_offset(leg_id)
        set_leg_pose(leg_id,
                     params["COXA_NEUTRAL"] + params["SWING_COXA_BACKWARD"],
                     params["FEMUR_NEUTRAL"] + adjusted_femur_offset,
                     params["TIBIA_NEUTRAL"] + params["TIBIA_LIFT_OFFSET"])

    # 4. Group 1 (moving legs) LOWER
    for leg_id in LEG_GROUP_1:
        params = get_gait_params(leg_id)
        set_leg_pose(leg_id,
                     params["COXA_NEUTRAL"] + params["SWING_COXA_BACKWARD"], # Keep coxa in backward swing position
                     params["FEMUR_NEUTRAL"], # Lower femur back to neutral
                     params["TIBIA_NEUTRAL"]) # Lower tibia back to neutral
    
    # 5. Group 2 (supporting legs) return to neutral coxa, completing their push phase.
    for leg_id in LEG_GROUP_2:
        params = get_gait_params(leg_id)
        set_leg_pose(leg_id,
                     params["COXA_NEUTRAL"],
                     params["FEMUR_NEUTRAL"],
                     params["TIBIA_NEUTRAL"])


    # Phase 2: Group 1 (FR, ML, RR) supports and pushes body BACKWARD.
    # Group 2 (FL, MR, RL) lifts, swings backward, and lands.

    # 6. Group 1 (supporting legs) pushes the body BACKWARD.
    for leg_id in LEG_GROUP_1:
        params = get_gait_params(leg_id)
        set_leg_pose(leg_id,
                     params["COXA_NEUTRAL"] - params["BODY_PUSH_COXA_MAGNITUDE"],
                     params["FEMUR_NEUTRAL"],
                     params["TIBIA_NEUTRAL"])

    # 7. Group 2 (moving legs) LIFT
    for leg_id in LEG_GROUP_2:
        params = get_gait_params(leg_id)
        adjusted_femur_offset = get_adjusted_femur_lift_offset(leg_id)
        set_leg_pose(leg_id,
                     params["COXA_NEUTRAL"], # Maintain coxa angle initially
                     params["FEMUR_NEUTRAL"] + adjusted_femur_offset,
                     params["TIBIA_NEUTRAL"] + params["TIBIA_LIFT_OFFSET"])
    
    # 8. Group 2 (moving legs) SWING BACKWARD
    for leg_id in LEG_GROUP_2:
        params = get_gait_params(leg_id)
        adjusted_femur_offset = get_adjusted_femur_lift_offset(leg_id)
        set_leg_pose(leg_id,
                     params["COXA_NEUTRAL"] + params["SWING_COXA_BACKWARD"],
                     params["FEMUR_NEUTRAL"] + adjusted_femur_offset,
                     params["TIBIA_NEUTRAL"] + params["TIBIA_LIFT_OFFSET"])

    # 9. Group 2 (moving legs) LOWER
    for leg_id in LEG_GROUP_2:
        params = get_gait_params(leg_id)
        set_leg_pose(leg_id,
                     params["COXA_NEUTRAL"] + params["SWING_COXA_BACKWARD"], # Keep coxa in backward swing position
                     params["FEMUR_NEUTRAL"], # Lower femur back to neutral
                     params["TIBIA_NEUTRAL"]) # Lower tibia back to neutral
    
    # 10. Group 1 (supporting legs) return to neutral coxa, completing their push phase.
    for leg_id in LEG_GROUP_1:
        params = get_gait_params(leg_id)
        set_leg_pose(leg_id,
                     params["COXA_NEUTRAL"],
                     params["FEMUR_NEUTRAL"],
                     params["TIBIA_NEUTRAL"])


# -----------------------------------------------------------------------------
## Custom Gait: Right Forward, Left Backward (used for go_left)
# -----------------------------------------------------------------------------

def go_left():
    """
    Executes a custom gait where:
    - All right-side legs perform a forward walking motion.
    - All left-side legs perform a backward walking motion.
    This effectively causes the robot to turn left.
    """
    print("Executing go_left gait (Right Forward, Left Backward)...")

    # Phase 1: Group 2 (FL, MR, RL) prepares to support/push.
    #          Group 1 (FR, ML, RR) prepares to lift/swing/land.

    # 1. Supporting legs (Group 2: FL, MR, RL) push the body.
    for leg_id in LEG_GROUP_2:
        params = get_gait_params(leg_id)
        if leg_id in RIGHT_SIDE_LEGS: # MR (Middle Right) - needs to push body FORWARD
            # Physical movement: leg moves backward. Logical angle: Neutral + Magnitude
            coxa_target = params["COXA_NEUTRAL"] + params["BODY_PUSH_COXA_MAGNITUDE"]
        else: # FL, RL (Front Left, Rear Left) - needs to push body BACKWARD
            # Physical movement: leg moves forward. Logical angle: Neutral + Negative Magnitude
            coxa_target = params["COXA_NEUTRAL"] + params["SWING_COXA_FORWARD"]
        set_leg_pose(leg_id, coxa_target, params["FEMUR_NEUTRAL"], params["TIBIA_NEUTRAL"])

    # 2. Moving legs (Group 1: FR, ML, RR) LIFT
    for leg_id in LEG_GROUP_1:
        params = get_gait_params(leg_id)
        adjusted_femur_offset = get_adjusted_femur_lift_offset(leg_id)
        set_leg_pose(leg_id, params["COXA_NEUTRAL"],
                     params["FEMUR_NEUTRAL"] + adjusted_femur_offset,
                     params["TIBIA_NEUTRAL"] + params["TIBIA_LIFT_OFFSET"])
    
    # 3. Moving legs (Group 1: FR, ML, RR) SWING
    for leg_id in LEG_GROUP_1:
        params = get_gait_params(leg_id)
        adjusted_femur_offset = get_adjusted_femur_lift_offset(leg_id)
        if leg_id in RIGHT_SIDE_LEGS: # FR, RR (Front Right, Rear Right) - needs to swing physically FORWARD
            # Logical angle: Neutral + Negative Magnitude
            coxa_target = params["COXA_NEUTRAL"] + params["SWING_COXA_FORWARD"]
        else: # ML (Middle Left) - needs to swing physically BACKWARD
            # Logical angle: Neutral + Positive Magnitude
            coxa_target = params["COXA_NEUTRAL"] + params["SWING_COXA_BACKWARD"]
        set_leg_pose(leg_id, coxa_target,
                     params["FEMUR_NEUTRAL"] + adjusted_femur_offset,
                     params["TIBIA_NEUTRAL"] + params["TIBIA_LIFT_OFFSET"])

    # 4. Moving legs (Group 1: FR, ML, RR) LOWER
    for leg_id in LEG_GROUP_1:
        params = get_gait_params(leg_id)
        if leg_id in RIGHT_SIDE_LEGS: # FR, RR
            coxa_target = params["COXA_NEUTRAL"] + params["SWING_COXA_FORWARD"]
        else: # ML
            coxa_target = params["COXA_NEUTRAL"] + params["SWING_COXA_BACKWARD"]
        set_leg_pose(leg_id, coxa_target,
                     params["FEMUR_NEUTRAL"], # Lower femur back to neutral
                     params["TIBIA_NEUTRAL"]) # Lower tibia back to neutral
    
    # 5. Supporting legs (Group 2: FL, MR, RL) return to neutral coxa.
    for leg_id in LEG_GROUP_2:
        params = get_gait_params(leg_id)
        set_leg_pose(leg_id, params["COXA_NEUTRAL"], params["FEMUR_NEUTRAL"], params["TIBIA_NEUTRAL"])


    # Phase 2: Group 1 (FR, ML, RR) prepares to support/push.
    #          Group 2 (FL, MR, RL) prepares to lift/swing/land.

    # 6. Supporting legs (Group 1: FR, ML, RR) push the body.
    for leg_id in LEG_GROUP_1:
        params = get_gait_params(leg_id)
        if leg_id in RIGHT_SIDE_LEGS: # FR, RR (Front Right, Rear Right) - needs to push body FORWARD
            # Physical movement: leg moves backward. Logical angle: Neutral + Magnitude
            coxa_target = params["COXA_NEUTRAL"] + params["BODY_PUSH_COXA_MAGNITUDE"]
        else: # ML (Middle Left) - needs to push body BACKWARD
            # Physical movement: leg moves forward. Logical angle: Neutral + Negative Magnitude
            coxa_target = params["COXA_NEUTRAL"] + params["SWING_COXA_FORWARD"]
        set_leg_pose(leg_id, coxa_target, params["FEMUR_NEUTRAL"], params["TIBIA_NEUTRAL"])

    # 7. Moving legs (Group 2: FL, MR, RL) LIFT
    for leg_id in LEG_GROUP_2:
        params = get_gait_params(leg_id)
        adjusted_femur_offset = get_adjusted_femur_lift_offset(leg_id)
        set_leg_pose(leg_id, params["COXA_NEUTRAL"],
                     params["FEMUR_NEUTRAL"] + adjusted_femur_offset,
                     params["TIBIA_NEUTRAL"] + params["TIBIA_LIFT_OFFSET"])
    
    # 8. Moving legs (Group 2: FL, MR, RL) SWING
    for leg_id in LEG_GROUP_2:
        params = get_gait_params(leg_id)
        adjusted_femur_offset = get_adjusted_femur_lift_offset(leg_id)
        if leg_id in RIGHT_SIDE_LEGS: # MR (Middle Right) - needs to swing physically FORWARD
            # Logical angle: Neutral + Negative Magnitude
            coxa_target = params["COXA_NEUTRAL"] + params["SWING_COXA_FORWARD"]
        else: # FL, RL (Front Left, Rear Left) - needs to swing physically BACKWARD
            # Logical angle: Neutral + Positive Magnitude
            coxa_target = params["COXA_NEUTRAL"] + params["SWING_COXA_BACKWARD"]
        set_leg_pose(leg_id, coxa_target,
                     params["FEMUR_NEUTRAL"] + adjusted_femur_offset,
                     params["TIBIA_NEUTRAL"] + params["TIBIA_LIFT_OFFSET"])

    # 9. Moving legs (Group 2: FL, MR, RL) LOWER
    for leg_id in LEG_GROUP_2:
        params = get_gait_params(leg_id)
        if leg_id in RIGHT_SIDE_LEGS: # MR
            coxa_target = params["COXA_NEUTRAL"] + params["SWING_COXA_FORWARD"]
        else: # FL, RL
            coxa_target = params["COXA_NEUTRAL"] + params["SWING_COXA_BACKWARD"]
        set_leg_pose(leg_id, coxa_target,
                     params["FEMUR_NEUTRAL"], # Lower femur back to neutral
                     params["TIBIA_NEUTRAL"]) # Lower tibia back to neutral
    
    # 10. Supporting legs (Group 1: FR, ML, RR) return to neutral coxa.
    for leg_id in LEG_GROUP_1:
        params = get_gait_params(leg_id)
        set_leg_pose(leg_id, params["COXA_NEUTRAL"], params["FEMUR_NEUTRAL"], params["TIBIA_NEUTRAL"])


# -----------------------------------------------------------------------------
## Custom Gait: Left Forward, Right Backward (used for go_right)
# -----------------------------------------------------------------------------

def go_right():
    """
    Executes a custom gait where:
    - All left-side legs perform a forward walking motion.
    - All right-side legs perform a backward walking motion.
    This effectively causes the robot to turn right.
    """
    print("Executing go_right gait (Left Forward, Right Backward)...")

    # Phase 1: Group 2 (FL, MR, RL) prepares to support/push.
    #          Group 1 (FR, ML, RR) prepares to lift/swing/land.

    # 1. Supporting legs (Group 2: FL, MR, RL) push the body.
    for leg_id in LEG_GROUP_2:
        params = get_gait_params(leg_id)
        if leg_id in LEFT_SIDE_LEGS: # FL, RL (Front Left, Rear Left) - needs to push body FORWARD
            # Physical movement: leg moves backward. Logical angle: Neutral + Magnitude
            coxa_target = params["COXA_NEUTRAL"] + params["BODY_PUSH_COXA_MAGNITUDE"]
        else: # MR (Middle Right) - needs to push body BACKWARD
            # Physical movement: leg moves forward. Logical angle: Neutral + Negative Magnitude
            coxa_target = params["COXA_NEUTRAL"] + params["SWING_COXA_FORWARD"]
        set_leg_pose(leg_id, coxa_target, params["FEMUR_NEUTRAL"], params["TIBIA_NEUTRAL"])

    # 2. Moving legs (Group 1: FR, ML, RR) LIFT
    for leg_id in LEG_GROUP_1:
        params = get_gait_params(leg_id)
        adjusted_femur_offset = get_adjusted_femur_lift_offset(leg_id)
        set_leg_pose(leg_id, params["COXA_NEUTRAL"],
                     params["FEMUR_NEUTRAL"] + adjusted_femur_offset,
                     params["TIBIA_NEUTRAL"] + params["TIBIA_LIFT_OFFSET"])
    
    # 3. Moving legs (Group 1: FR, ML, RR) SWING
    for leg_id in LEG_GROUP_1:
        params = get_gait_params(leg_id)
        adjusted_femur_offset = get_adjusted_femur_lift_offset(leg_id)
        if leg_id in LEFT_SIDE_LEGS: # ML (Middle Left) - needs to swing physically FORWARD
            # Logical angle: Neutral + Negative Magnitude
            coxa_target = params["COXA_NEUTRAL"] + params["SWING_COXA_FORWARD"]
        else: # FR, RR (Front Right, Rear Right) - needs to swing physically BACKWARD
            # Logical angle: Neutral + Positive Magnitude
            coxa_target = params["COXA_NEUTRAL"] + params["SWING_COXA_BACKWARD"]
        set_leg_pose(leg_id, coxa_target,
                     params["FEMUR_NEUTRAL"] + adjusted_femur_offset,
                     params["TIBIA_NEUTRAL"] + params["TIBIA_LIFT_OFFSET"])

    # 4. Moving legs (Group 1: FR, ML, RR) LOWER
    for leg_id in LEG_GROUP_1:
        params = get_gait_params(leg_id)
        if leg_id in LEFT_SIDE_LEGS: # ML
            coxa_target = params["COXA_NEUTRAL"] + params["SWING_COXA_FORWARD"]
        else: # FR, RR
            coxa_target = params["COXA_NEUTRAL"] + params["SWING_COXA_BACKWARD"]
        set_leg_pose(leg_id, coxa_target,
                     params["FEMUR_NEUTRAL"], # Lower femur back to neutral
                     params["TIBIA_NEUTRAL"]) # Lower tibia back to neutral
    
    # 5. Supporting legs (Group 2: FL, MR, RL) return to neutral coxa.
    for leg_id in LEG_GROUP_2:
        params = get_gait_params(leg_id)
        set_leg_pose(leg_id, params["COXA_NEUTRAL"], params["FEMUR_NEUTRAL"], params["TIBIA_NEUTRAL"])


    # Phase 2: Group 1 (FR, ML, RR) prepares to support/push.
    #          Group 2 (FL, MR, RL) prepares to lift/swing/land.

    # 6. Supporting legs (Group 1: FR, ML, RR) push the body.
    for leg_id in LEG_GROUP_1:
        params = get_gait_params(leg_id)
        if leg_id in LEFT_SIDE_LEGS: # ML (Middle Left) - needs to push body FORWARD
            # Physical movement: leg moves backward. Logical angle: Neutral + Magnitude
            coxa_target = params["COXA_NEUTRAL"] + params["BODY_PUSH_COXA_MAGNITUDE"]
        else: # FR, RR (Front Right, Rear Right) - needs to push body BACKWARD
            # Physical movement: leg moves forward. Logical angle: Neutral + Negative Magnitude
            coxa_target = params["COXA_NEUTRAL"] + params["SWING_COXA_FORWARD"]
        set_leg_pose(leg_id, coxa_target, params["FEMUR_NEUTRAL"], params["TIBIA_NEUTRAL"])

    # 7. Moving legs (Group 2: FL, MR, RL) LIFT
    for leg_id in LEG_GROUP_2:
        params = get_gait_params(leg_id)
        adjusted_femur_offset = get_adjusted_femur_lift_offset(leg_id)
        set_leg_pose(leg_id, params["COXA_NEUTRAL"],
                     params["FEMUR_NEUTRAL"] + adjusted_femur_offset,
                     params["TIBIA_NEUTRAL"] + params["TIBIA_LIFT_OFFSET"])
    
    # 8. Moving legs (Group 2: FL, MR, RL) SWING
    for leg_id in LEG_GROUP_2:
        params = get_gait_params(leg_id)
        adjusted_femur_offset = get_adjusted_femur_lift_offset(leg_id)
        if leg_id in LEFT_SIDE_LEGS: # FL, RL (Front Left, Rear Left) - needs to swing physically FORWARD
            # Logical angle: Neutral + Negative Magnitude
            coxa_target = params["COXA_NEUTRAL"] + params["SWING_COXA_FORWARD"]
        else: # MR (Middle Right) - needs to swing physically BACKWARD
            # Logical angle: Neutral + Positive Magnitude
            coxa_target = params["COXA_NEUTRAL"] + params["SWING_COXA_BACKWARD"]
        set_leg_pose(leg_id, coxa_target,
                     params["FEMUR_NEUTRAL"] + adjusted_femur_offset,
                     params["TIBIA_NEUTRAL"] + params["TIBIA_LIFT_OFFSET"])

    # 9. Moving legs (Group 2: FL, MR, RL) LOWER
    for leg_id in LEG_GROUP_2:
        params = get_gait_params(leg_id)
        if leg_id in LEFT_SIDE_LEGS: # FL, RL
            coxa_target = params["COXA_NEUTRAL"] + params["SWING_COXA_FORWARD"]
        else: # MR
            coxa_target = params["COXA_NEUTRAL"] + params["SWING_COXA_BACKWARD"]
        set_leg_pose(leg_id, coxa_target,
                     params["FEMUR_NEUTRAL"], # Lower femur back to neutral
                     params["TIBIA_NEUTRAL"]) # Lower tibia back to neutral
    
    # 10. Supporting legs (Group 1: FR, ML, RR) return to neutral coxa.
    for leg_id in LEG_GROUP_1:
        params = get_gait_params(leg_id)
        set_leg_pose(leg_id, params["COXA_NEUTRAL"], params["FEMUR_NEUTRAL"], params["TIBIA_NEUTRAL"])


# --- Initialize PS2 controller ---
# Ensure these pin numbers match your PS2 receiver wiring to the Pico.
ps2 = PS2Controller(
    di_pin_no=14,  # Data In (DAT) → Pico GP14
    clk_pin_no=13, # Clock (CLK) → Pico GP13
    do_pin_no=12,  # Data Out (CMD) → Pico GP12
    cs_pin_no=15   # Chip Select (ATT) → Pico GP15
)

print("🔌 Initializing PS2 controller...")
try:
    ps2.init()  # Performs the full configuration handshake with the PS2 controller
    print("PS2 controller initialized successfully.")
except Exception as e:
    print(f"WARNING: Failed to initialize PS2 controller. Movement commands may not work. Error: {e}")
    # We'll allow the script to continue even if PS2 fails, but it won't be controllable.

# --- Initial Robot State ---
# Put the robot into a standing position immediately after setup.
stand()
time.sleep(1) # Give the servos a moment to reach their initial positions

print("🎮 PS2 Controller Ready! Use buttons and D-pad to control the hexapod.")

# --- Main Control Loop ---
while True:
    # Read the current state of the PS2 controller
    ps2.read_once(debug=False)

    # Handle hexapod poses (full body configurations)
    if ps2.START in ps2.pressed_keys:
        stand()
    elif ps2.SELECT in ps2.pressed_keys:
        sit()
    elif ps2.R1 in ps2.pressed_keys: # Using R1 as an example button for sit_out
        sit_out()

    # Handle D-pad movements (now calling gait functions)
    elif ps2.UP in ps2.pressed_keys:
        walk_forward_gait()
    elif ps2.DOWN in ps2.pressed_keys:
        walk_backward_gait()
    elif ps2.LEFT in ps2.pressed_keys:
        go_left() # D-pad Left triggers Left Turn (Right Forward, Left Backward)
    elif ps2.RIGHT in ps2.pressed_keys:
        go_right() # D-pad Right triggers Right Turn (Left Forward, Right Backward)
    # else:
    #     # Optional: Add logic here for what the robot should do when no movement
    #     # buttons are pressed (e.g., hold position, slowly return to neutral).
    #     # For this simple example, it just holds its last position.
    #     pass

    # Small delay to prevent busy-waiting and allow the system to process commands.
    # This delay is outside the gait, so it only affects how quickly the loop
    # checks for new button presses after a gait cycle, not the gait speed itself.
    time.sleep_ms(50)

