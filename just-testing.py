# main.py
# Main script for controlling the hexapod robot with a PS2 controller.
# This version uses the user-provided 'PS2Controller.py' and 'simple_servo_control.py'
# which in turn uses the 'servos' library for PCA9685 communication.

from time import sleep, ticks_ms, ticks_diff
from machine import Pin, PWM # For direct Pico servo control

# Import the custom libraries provided by the user
from simple_servo_control import SimpleServoControl
from PS2Controller import PS2Controller # Your PS2Controller.py
# Note: Button constants are now accessed directly from the PS2Controller instance or class

# --- Configuration for Hexapod Servos ---
# This mapping defines which physical servo (identified by a descriptive name)
# is connected to which PCA9685 channel or Pico GPIO pin.
# A typical hexapod has 18 servos (3 per leg: Coxa, Femur, Tibia).
# The PCA9685 has 16 channels (0-15).
# We assume the PCA9685 controls 16 leg servos, and the remaining 2 are
# directly controlled by Pico GPIO pins (GP16 and GP17 in this example,
# matching your request for servos 15 and 16 to be direct).

# Example Servo Mapping for PCA9685 channels (0-15)
SERVO_MAP_PCA9685 = {
    # Front Right Leg (Channels 0-2)
    "FR_C": 0, "FR_F": 1, "FR_T": 2,
    # Middle Right Leg (Channels 3-5)
    "MR_C": 3, "MR_F": 4, "MR_T": 5,
    # Back Right Leg (Channels 6-8)
    "BR_C": 6, "BR_F": 7, "BR_T": 8,
    # Front Left Leg (Channels 9-11)
    "FL_C": 9, "FL_F": 10, "FL_T": 11,
    # Middle Left Leg (Channels 12-14)
    "ML_C": 12, "ML_F": 13, "ML_T": 14,
    # Back Left Leg Coxa (Channel 15 on PCA9685)
    "BL_C": 15,
}

# Pico Pin assignments for the two direct servos (servos 15 and 16 as per user's request)
# These are distinct from PCA9685 channels and refer to Pico GPIO numbers.
# Assuming GP16 and GP17 for direct control as they are available.
DIRECT_SERVO_PINS = {
    "BL_F": 16, # Back Left Femur connected to Pico GP16
    "BL_T": 17, # Back Left Tibia connected to Pico GP17
}

# --- Default Servo Angle Configurations ---
# These initial angles are for a neutral 'stand' pose.
# **IMPORTANT**: These values are placeholders and will require careful tuning
# based on your specific hexapod's physical build, servo orientations, and linkage geometry.
# Servo angle ranges typically are 0-180 degrees.

NEUTRAL_STAND_ANGLES = {
    "FR_C": 90, "FR_F": 90, "FR_T": 90,
    "MR_C": 90, "MR_F": 90, "MR_T": 90,
    "BR_C": 90, "BR_F": 90, "BR_T": 90,
    "FL_C": 90, "FL_F": 90, "FL_T": 90,
    "ML_C": 90, "ML_F": 90, "ML_T": 90,
    "BL_C": 90, "BL_F": 90, "BL_T": 90,
}

SIT_ANGLES = {
    # Angles for a sitting/resting pose (legs tucked under)
    # These are examples; adjust based on your robot's geometry
    "FR_C": 90, "FR_F": 150, "FR_T": 30,
    "MR_C": 90, "MR_F": 150, "MR_T": 30,
    "BR_C": 90, "BR_F": 150, "BR_T": 30,
    "FL_C": 90, "FL_F": 150, "FL_T": 30,
    "ML_C": 90, "ML_F": 150, "ML_T": 30,
    "BL_C": 90, "BL_F": 150, "BL_T": 30,
}

# PWM configuration for direct Pico servos
DIRECT_SERVO_FREQ = 50       # Hz (standard for hobby servos)
DIRECT_MIN_US = 600          # Min pulse width in microseconds for 0 degrees
DIRECT_MAX_US = 2400         # Max pulse width in microseconds for 180 degrees
DIRECT_DEGREES = 180         # Total degrees of rotation for these servos

class Hexapod:
    """
    Manages the hexapod's movement and servo control.
    Integrates both PCA9685-controlled servos and direct Pico-controlled servos.
    """
    def __init__(self, pca_servo_control, direct_servo_pins, direct_servo_freq, direct_min_us, direct_max_us, direct_degrees):
        self.pca_servo_control = pca_servo_control
        self.direct_servos = {} # Dictionary to store PWM objects for direct servos

        # Initialize and configure PWM for servos connected directly to Pico pins
        for name, pin_no in direct_servo_pins.items():
            try:
                pwm = PWM(Pin(pin_no))
                pwm.freq(direct_servo_freq)
                self.direct_servos[name] = {
                    'pwm': pwm,
                    'min_us': direct_min_us,
                    'max_us': direct_max_us,
                    'degrees': direct_degrees
                }
                print(f"Direct servo '{name}' initialized on GP{pin_no}")
            except Exception as e:
                print(f"Error initializing direct servo '{name}' on GP{pin_no}: {e}")

        self.standing = False # Keep track of the hexapod's current state (True if standing, False if sitting)

    def set_direct_servo_angle(self, name, angle):
        """
        Sets the angle for a servo directly controlled by a Pico GPIO pin.
        """
        if name not in self.direct_servos:
            print(f"Error: Direct servo '{name}' not configured.")
            return

        servo_config = self.direct_servos[name]
        pwm = servo_config['pwm']
        min_us = servo_config['min_us']
        max_us = servo_config['max_us']
        degrees = servo_config['degrees']

        # Ensure angle is within bounds
        # Clamping helps prevent servo damage from out-of-range commands
        angle = max(0, min(angle, degrees))

        # Calculate pulse width in microseconds
        pulse_us = min_us + (angle / degrees) * (max_us - min_us)
        
        # Convert pulse width to 16-bit duty cycle value for PWM (0-65535)
        # For a 50Hz PWM, the total period is 20,000 microseconds (1,000,000 / 50).
        duty = int((pulse_us / (1000000 / DIRECT_SERVO_FREQ)) * 65535)
        
        pwm.duty_u16(duty)


    def set_all_angles(self, angles_dict):
        """
        Sets multiple servo angles simultaneously based on a dictionary.
        Handles both PCA9685 and direct Pico controlled servos.
        :param angles_dict: A dictionary where keys are servo names (e.g., "FR_C")
                            and values are desired angles in degrees.
        """
        for name, angle in angles_dict.items():
            if name in SERVO_MAP_PCA9685: # Servo controlled by PCA9685
                channel = SERVO_MAP_PCA9685[name]
                try:
                    self.pca_servo_control.set(channel, angle) # Use user's .set() method
                except Exception as e:
                    print(f"Error setting PCA9685 servo '{name}' (channel {channel}): {e}")
            elif name in DIRECT_SERVO_PINS: # Servo controlled directly by Pico
                self.set_direct_servo_angle(name, angle)
            else:
                print(f"Warning: Servo '{name}' not found in any map. Check configuration.")
        # Give servos a moment to reach their positions
        sleep(0.05) 

    def stand(self):
        """Moves the hexapod to a neutral standing position."""
        if not self.standing:
            print("Hexapod: Standing up...")
            self.set_all_angles(NEUTRAL_STAND_ANGLES)
            self.standing = True
            sleep(0.5) # Allow time for servos to move
            print("Hexapod: Now standing.")

    def sit(self):
        """Moves the hexapod to a resting (sitting) position."""
        if self.standing:
            print("Hexapod: Sitting down...")
            self.set_all_angles(SIT_ANGLES)
            self.standing = False
            sleep(0.5) # Allow time for servos to move
            print("Hexapod: Now sitting.")

    def simple_walk_step(self, direction='forward', step_height=30, step_length=30):
        """
        Performs a highly simplified single step motion.
        **NOTE**: A full hexapod gait (e.g., tripod, ripple) is complex and requires
        inverse kinematics and precise timing for all legs. This is a basic demonstration.
        """
        print(f"Hexapod: Executing simple '{direction}' step...")

        if not self.standing:
            self.stand()
            sleep(0.2)

        # Example: Lift front right leg, move it forward, then put it down
        # This simulates a very basic single leg movement.
        
        # In a real hexapod, you'd track the current leg positions or
        # calculate target angles based on desired movement.
        current_angles = dict(NEUTRAL_STAND_ANGLES) 

        # 1. Lift Front Right (FR) leg
        # (Femur angle reduced to lift, Tibia angle reduced/increased to keep foot level if needed)
        lift_angles = dict(current_angles)
        lift_angles["FR_F"] = NEUTRAL_STAND_ANGLES["FR_F"] - step_height # Lift leg up
        lift_angles["FR_T"] = NEUTRAL_STAND_ANGLES["FR_T"] - step_height / 2 # Adjust tibia to keep foot somewhat level
        self.set_all_angles(lift_angles)
        sleep(0.15)

        # 2. Move FR leg forward (adjust Coxa)
        move_forward_angles = dict(lift_angles)
        move_forward_angles["FR_C"] = NEUTRAL_STAND_ANGLES["FR_C"] - step_length # Move coxa joint forward
        self.set_all_angles(move_forward_angles)
        sleep(0.15)

        # 3. Place FR leg down
        place_down_angles = dict(move_forward_angles)
        place_down_angles["FR_F"] = NEUTRAL_STAND_ANGLES["FR_F"] # Return femur to neutral height
        place_down_angles["FR_T"] = NEUTRAL_STAND_ANGLES["FR_T"] # Return tibia to neutral height
        self.set_all_angles(place_down_angles)
        sleep(0.15)

        # 4. Bring body back to neutral or move other legs for full gait
        # For a full gait, other legs would now push the body forward, or lift/move.
        # Here, we just return the FR leg's coxa to neutral.
        return_coxa_angles = dict(NEUTRAL_STAND_ANGLES)
        self.set_all_angles(return_coxa_angles)
        sleep(0.15)
        print("Hexapod: Step complete.")

    def move_body(self, lx, ly, rx, ry):
        """
        Translates PS2 analog stick input into generalized body movements.
        This function would typically call inverse kinematics to calculate
        required servo angles for different gaits, rotations, and translations.
        For this example, it will map directly to basic movements (or print intent).
        """
        deadzone = 20 # Analog stick deadzone to prevent jitter from slight movements

        # Forward/Backward movement (Left Stick Y-axis)
        # PS2Controller reports 0 for full UP, 255 for full DOWN, 128 for CENTER.
        if ly < (128 - deadzone): # Stick pushed forward
            # print("Input: Forward")
            # In a real hexapod, this would trigger a forward gait.
            # Example: hexapod.start_forward_gait(speed_factor=(128-ly)/128)
            pass
        elif ly > (128 + deadzone): # Stick pushed backward
            # print("Input: Backward")
            # Trigger backward gait.
            pass

        # Strafe Left/Right movement (Left Stick X-axis)
        # PS2Controller reports 0 for full LEFT, 255 for full RIGHT, 128 for CENTER.
        if lx < (128 - deadzone): # Stick pushed left
            # print("Input: Strafe Left")
            # Trigger strafe left gait.
            pass
        elif lx > (128 + deadzone): # Stick pushed right
            # print("Input: Strafe Right")
            # Trigger strafe right gait.
            pass

        # Rotation (Right Stick X-axis)
        # PS2Controller reports 0 for full LEFT, 255 for full RIGHT, 128 for CENTER.
        if rx < (128 - deadzone): # Stick pushed left for rotation
            # print("Input: Rotate Left")
            # Trigger rotate left gait.
            pass
        elif rx > (128 + deadzone): # Stick pushed right for rotation
            # print("Input: Rotate Right")
            # Trigger rotate right gait.
            pass
            
        # You would implement more sophisticated kinematics here based on stick values.
        # For instance, a small stick movement translates to slow walking, larger to faster.


# --- Main Program Execution ---
# --- PS2 Controller Initialization ---
# Pin assignments from your example: DAT=GP14, CLK=GP13, CMD=GP12, ATT=GP15
# Your PS2Controller class takes: di_pin_no (DAT), do_pin_no (CMD), cs_pin_no (ATT), clk_pin_no (CLK)
# So, mapping your provided example:
# di_pin_no (PS2 DAT) -> GP14
# do_pin_no (PS2 CMD) -> GP12
# cs_pin_no (PS2 ATT) -> GP15
# clk_pin_no (PS2 CLK) -> GP13
ps2 = PS2Controller(
    di_pin_no=14,  # DAT → GP14
    do_pin_no=12,  # CMD → GP12
    cs_pin_no=15,  # ATT → GP15
    clk_pin_no=13  # CLK → GP13
)

# --- PCA9685 Servo Controller Initialization ---
# Parameters from your example
servo_pca = SimpleServoControl(
    i2c_bus=0,         # I2C bus 0 (Pico's I2C0)
    sda_pin=4,         # GP4 for SDA
    scl_pin=5,         # GP5 for SCL
    i2c_freq=400000,   # I2C speed (400 kHz)
    pca_address=0x40,  # PCA9685 I2C address (default)
    servo_freq=50,     # PWM frequency for servos (50 Hz)
    min_us=600,        # Min pulse width for 0 degrees (MG90S specific, tune as needed)
    max_us=2400,       # Max pulse width for 180 degrees (MG90S specific, tune as needed)
    degrees=180        # Total degrees of rotation for your servos
)

# --- Hexapod Robot Instance ---
hexapod = Hexapod(
    pca_servo_control=servo_pca,
    direct_servo_pins=DIRECT_SERVO_PINS,
    direct_servo_freq=DIRECT_SERVO_FREQ,
    direct_min_us=DIRECT_MIN_US,
    direct_max_us=DIRECT_MAX_US,
    direct_degrees=DIRECT_DEGREES
)

# --- System Initialization ---
print("--- Initializing Systems ---")

try:
    ps2.init() # Initialize PS2 controller
    print("PS2 Controller initialized.")
except Exception as e:
    print(f"ERROR: Failed to initialize PS2 controller. Please check wiring and power. Error: {e}")
    # If PS2 fails, we can't control, so it's good to indicate a problem.
    sleep(2) # Give user time to read error before potential retry or exit.

try:
    servo_pca.init() # Initialize PCA9685 via SimpleServoControl
    print("PCA9685 Servo Controller initialized.")
except Exception as e:
    print(f"ERROR: Failed to initialize PCA9685 servo control. Check I2C wiring (SDA/SCL) and address. Error: {e}")
    # If PCA9685 fails, the robot cannot move its main legs. Exit the program.
    import sys
    sys.exit(1) # Exit if critical component fails

print("--- All systems initialized. ---")
print("Hexapod: Preparing for control...")

# Set hexapod to initial standing position after all systems are ready
hexapod.stand()

# --- Main Control Loop ---
print("Hexapod: Ready for PS2 input. Press buttons or move sticks.")
last_read_time = ticks_ms()
read_interval_ms = 50 # Read PS2 every 50ms to avoid overwhelming the loop

while True:
    current_time = ticks_ms()
    # Only read PS2 at a regular interval
    if ticks_diff(current_time, last_read_time) >= read_interval_ms:
        ps2.read_once(debug=False) # Read PS2 state without printing debug info every loop
        last_read_time = current_time

        # --- Control Logic Based on PS2 Input ---
        
        # Toggle Stand/Sit state with 'CROSS' (X) button
        # Your PS2Controller uses .CROSS for the X button
        if ps2.CROSS in ps2.pressed_keys:
            # A simple way to detect a 'just pressed' event with your library's structure
            # is to check if it's in pressed_keys and then clear a flag if you want
            # single press activation, or assume repeated activation for continuous hold.
            # For a toggle, we'll just react on each press.
            if hexapod.standing:
                hexapod.sit()
            else:
                hexapod.stand()
            print(f"Hexapod state toggled to {'Standing' if hexapod.standing else 'Sitting'}")
            # To prevent rapid toggling, you might want a small debounce delay here or
            # more sophisticated 'just pressed' detection.
            sleep(0.2) # Debounce
            
        # Execute a simple step with 'SQUARE' button
        if ps2.SQUARE in ps2.pressed_keys:
            print("PS2 Button [SQUARE] pressed: Initiating a simple forward step.")
            hexapod.simple_walk_step('forward')
            sleep(0.2) # Debounce

        # Basic movement control using Left Analog Stick (Y-axis for forward/backward)
        # PS2Controller reports lx, ly, rx, ry as deviation from center (-128 to +127)
        # So 0 for center, negative for left/up, positive for right/down.
        deadzone_analog = 20 # Prevents accidental movement from stick jitter around center

        if hexapod.standing: # Only allow movement commands if the robot is standing
            # Forward/Backward
            if ps2.ly < -deadzone_analog: # Left Stick pushed UP (negative ly)
                print("PS2 Input: Moving Forward (simplified, holding UP)")
                # In a real implementation, you'd trigger a continuous gait cycle
                # For demonstration, we'll just trigger a single step repeatedly if held
                hexapod.simple_walk_step('forward') 
            elif ps2.ly > deadzone_analog: # Left Stick pushed DOWN (positive ly)
                print("PS2 Input: Moving Backward (simplified, holding DOWN)")
                # hexapod.simple_walk_step('backward') # Requires backward gait implementation
                pass # Placeholder for backward movement

            # Strafe Left/Right
            if ps2.lx < -deadzone_analog: # Left Stick pushed LEFT (negative lx)
                print("PS2 Input: Strafing Left (simplified, holding LEFT)")
                pass # Placeholder for strafing left
            elif ps2.lx > deadzone_analog: # Left Stick pushed RIGHT (positive lx)
                print("PS2 Input: Strafing Right (simplified, holding RIGHT)")
                pass # Placeholder for strafing right

            # Rotation (Right Analog Stick X-axis)
            if ps2.rx < -deadzone_analog: # Right Stick pushed LEFT (negative rx)
                print("PS2 Input: Turning Left (simplified, holding LEFT)")
                pass # Placeholder for turning left
            elif ps2.rx > deadzone_analog: # Right Stick pushed RIGHT (positive rx)
                print("PS2 Input: Turning Right (simplified, holding RIGHT)")
                pass # Placeholder for turning right
                
            # D-pad controls (example: adjusting body height)
            if ps2.UP in ps2.pressed_keys:
                print("PS2 D-Pad [UP] pressed: Body Up (Placeholder)")
                # hexapod.adjust_body_height(direction='up')
            if ps2.DOWN in ps2.pressed_keys:
                print("PS2 D-Pad [DOWN] pressed: Body Down (Placeholder)")
                # hexapod.adjust_body_height(direction='down')

    # Add a small delay to prevent the loop from running too fast and consuming too much CPU.
    # This sleep allows the system to process other tasks and keeps the power consumption down.
    sleep(0.01)

