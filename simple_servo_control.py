# simple_servo_control.py
from machine import Pin, I2C
import time
from servos import Servos # Assuming 'servos.py' is available on your Pico

class SimpleServoControl:
    """
    A simplified class for controlling servos connected to PCA9685 via the Servos class.
    """
    def __init__(self, i2c_bus=0, sda_pin=4, scl_pin=5, i2c_freq=400000,
                 pca_address=0x40, servo_freq=50, min_us=600, max_us=2400,
                 degrees=180):
        """
        Initializes the SimpleServoControl class.

        Args:
            i2c_bus (int): The I2C bus number on the Pico (e.g., 0 or 1).
            sda_pin (int): The GPIO pin for I2C SDA.
            scl_pin (int): The GPIO pin for I2C SCL.
            i2c_freq (int): The frequency for I2C communication (e.g., 100000, 400000).
            pca_address (int): The I2C address of the PCA9685 board (default 0x40).
            servo_freq (int): The PWM frequency for servos (default 50Hz).
            min_us (int): The minimum pulse width in microseconds for 0 degrees (default 600).
            max_us (int): The maximum pulse width in microseconds for 180 degrees (default 2400).
            degrees (int): The total degrees of rotation for the servo (default 180).
        """
        self.i2c_bus = i2c_bus
        self.sda_pin = sda_pin
        self.scl_pin = scl_pin
        self.i2c_freq = i2c_freq
        self.pca_address = pca_address
        self.servo_freq = servo_freq
        self.min_us = min_us
        self.max_us = max_us
        self.degrees = degrees
        self.i2c = None
        self.servos = None

    def init(self):
        """
        Initializes the I2C bus and the Servos object.
        Call this method before controlling any servos.
        """
        try:
            # Initialize I2C
            self.i2c = I2C(self.i2c_bus, sda=Pin(self.sda_pin), scl=Pin(self.scl_pin), freq=self.i2c_freq)

            # Scan for I2C devices to confirm connection
            devices = self.i2c.scan()
            if not devices:
                print("No I2C devices found. Check wiring!")
            else:
                print(f"I2C devices found at addresses: {[hex(d) for d in devices]}")
                if self.pca_address not in devices:
                    print(f"Warning: PCA9685 address {hex(self.pca_address)} not found in scanned devices.")

            # Initialize the Servos class
            self.servos = Servos(self.i2c, address=self.pca_address, freq=self.servo_freq,
                                 min_us=self.min_us, max_us=self.max_us,
                                 degrees=self.degrees)
            print("Servo control initialized successfully.")
        except Exception as e:
            print(f"Error during servo initialization: {e}")
            self.i2c = None
            self.servos = None
            raise # Re-raise the exception to indicate failure

    def set(self, index, angle):
        """
        Sets the position of a servo to a specified angle.

        Args:
            index (int): The servo channel (0-15) on the PCA9685.
            angle (int): The desired angle for the servo (0-180 degrees).
        """
        if self.servos is None:
            print("Error: Servo control not initialized. Call .init() first.")
            return

        if not 0 <= index <= 15:
            print(f"Warning: Servo index {index} is out of range (0-15).")
            return

        if not 0 <= angle <= self.degrees:
            print(f"Warning: Angle {angle} is out of range (0-{self.degrees} degrees). Clamping.")
            angle = max(0, min(self.degrees, angle)) # Clamp angle

        try:
            self.servos.position(index, degrees=angle)
            # print(f"Set servo {index} to {angle} degrees.")
        except Exception as e:
            print(f"Error setting servo {index} to {angle} degrees: {e}")

    def free(self, index):
        """
        Releases the servo, stopping the PWM signal.
        The servo will no longer hold its position.

        Args:
            index (int): The servo channel (0-15) on the PCA9685.
        """
        if self.servos is None:
            print("Error: Servo control not initialized. Call .init() first.")
            return

        if not 0 <= index <= 15:
            print(f"Warning: Servo index {index} is out of range (0-15).")
            return

        try:
            self.servos.release(index)
            # print(f"Freed servo {index}.")
        except Exception as e:
            print(f"Error freeing servo {index}: {e}")

    def deinit(self):
        """
        De-initializes the servo control, releasing all servos and cleaning up.
        """
        if self.servos:
            print("Releasing all servos...")
            for i in range(16):
                self.free(i)
        self.i2c = None
        self.servos = None
        print("Servo control de-initialized.")