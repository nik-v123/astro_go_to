import RPi.GPIO as GPIO
import time
import sys
import select

#---------------BNO055---------------

import board

import adafruit_bno055

class Mode:
    CONFIG_MODE = 0x00
    ACCONLY_MODE = 0x01
    MAGONLY_MODE = 0x02
    GYRONLY_MODE = 0x03
    ACCMAG_MODE = 0x04
    ACCGYRO_MODE = 0x05
    MAGGYRO_MODE = 0x06
    AMG_MODE = 0x07
    IMUPLUS_MODE = 0x08
    COMPASS_MODE = 0x09
    M4G_MODE = 0x0A
    NDOF_FMC_OFF_MODE = 0x0B
    NDOF_MODE = 0x0C

i2c = board.I2C()  # uses board.SCL and board.SDA
# i2c = board.STEMMA_I2C()  # For using the built-in STEMMA QT connector on a microcontroller
sensor = adafruit_bno055.BNO055_I2C(i2c)

# setting sensor mode
# sensor.mode = Mode.ACCMAG_MODE #accelerometer and magnetometer
# sensor.mode = Mode.NDOF_MODE  # Set the sensor to NDOF_MODE # not needed, it is default
# sensor.mode = Mode.AMG_MODE #accelerometer, magnetometer and gyroscope
# If you are going to use UART uncomment these lines
# uart = board.UART()
# sensor = adafruit_bno055.BNO055_UART(uart)

last_val = 0xFFFF

magnetic_declination = 5.31 # degrees

#------------------------------------

# --- CONFIGURATION / CONSTANTS ---
# Adjust these based on your motor microstepping and gear ratios
STEPS_PER_DEGREE_ALT = 400 
STEPS_PER_DEGREE_AZ = 400

# GPIO Pin Mapping (BCM numbering)
DIR1, PUL1 = 21, 20  # Altitude Motor
DIR2, PUL2 = 23, 22  # Azimuth Motor

#---------------BNO055---------------

def get_current_orientation():
    """
    PASTE YOUR SENSOR CONTENT HERE.
    This function must return the current (alt, az) as a tuple of floats.
    Example: return float(alt_val), float(az_val)
    """
    # Placeholder: replace the lines below with your sensor code
    euler_angle = sensor.euler # format: (heading, roll, pitch) (where heading is azimuth)
    print(f"Euler angle: {euler_angle}")
    #current_alt = 0.0
    #current_az = 0.0
    current_alt = euler_angle[2]
    current_az = euler_angle[0] + magnetic_declination
    return current_alt, current_az

def get_sensor_temperature():
    global last_val  # noqa: PLW0603
    result = sensor.temperature
    if abs(result - last_val) == 128:
        result = sensor.temperature
        if abs(result - last_val) == 128:
            return 0b00111111 & result
    last_val = result
    return result

#------------------------------------

def is_stop_requested():
    """Checks the keyboard buffer for 'q' to trigger an Emergency Stop."""
    if select.select([sys.stdin], [], [], 0) == ([sys.stdin], [], []):
        res = sys.stdin.read(1)
        if res.lower() == 'q':
            return True
    return False

def motor_worker_with_safety(alt_steps, az_steps, dt):
    """Executes pulses while monitoring for emergency stop signal."""
    # Set Directions
    GPIO.output(DIR1, GPIO.HIGH if alt_steps >= 0 else GPIO.LOW)
    GPIO.output(DIR2, GPIO.HIGH if az_steps >= 0 else GPIO.LOW)
    
    ud_remaining = abs(alt_steps)
    lr_remaining = abs(az_steps)
    max_steps = max(ud_remaining, lr_remaining)

    print(f"Moving {alt_steps} Alt steps, {az_steps} Az steps...")
    print("!! Press 'q' then 'Enter' to Emergency Stop !!")

    for _ in range(max_steps):        
        # Emergency Stop Check
        if is_stop_requested():
            print("\n[!] STOPPED: Emergency signal received.")
            # Immediate Low to stop pulses
            GPIO.output(PUL1, GPIO.LOW)
            GPIO.output(PUL2, GPIO.LOW)
            return False 

        # Pulse logic
        if ud_remaining > 0:
            GPIO.output(PUL1, GPIO.HIGH)
        if lr_remaining > 0:
            GPIO.output(PUL2, GPIO.HIGH)

        time.sleep(dt)
        
        GPIO.output(PUL1, GPIO.LOW)
        GPIO.output(PUL2, GPIO.LOW)
        
        time.sleep(dt)
        
        if ud_remaining > 0: ud_remaining -= 1
        if lr_remaining > 0: lr_remaining -= 1
    
    return True

def goto_target_interface():
    """Validates targets and coordinates the move."""
    # 1. Get initial position from sensor
    curr_alt, curr_az = get_current_orientation()
    print("-" * 40)
    print(f"SENSOR READOUT: Alt={curr_alt:.2f}°, Az={curr_az:.2f}°")
    
    try:
        t_alt = float(input("Enter Target Altitude (0 to 180): "))
        t_az = float(input("Enter Target Azimuth: "))
        t_dt = input("Enter dt (Speed) [Default 0.001]: ")
        dt = float(t_dt) if t_dt.strip() else 0.001
    except ValueError:
        print("Invalid input. Please enter numeric values.")
        return

    # --- CONSTRAINT 1: Altitude [0, 180] ---
    if not (0 <= t_alt <= 180):
        print(f"LIMIT REJECTED: Target Alt {t_alt}° is outside allowed range [0, 180].")
        return

    # --- CONSTRAINT 2: Azimuth Delta within +-360 ---
    az_diff_deg = t_az - curr_az
    if abs(az_diff_deg) > 360:
        print(f"LIMIT REJECTED: Target move of {az_diff_deg:.2f}° exceeds 360° safety limit.")
        print("Reset your azimuth base or check your coordinates.")
        return

    # 2. Convert angle differences to motor pulses
    alt_diff_deg = t_alt - curr_alt
    alt_pulses = int(alt_diff_deg * STEPS_PER_DEGREE_ALT)
    az_pulses = int(az_diff_deg * STEPS_PER_DEGREE_AZ)

    # 3. Execute
    success = motor_worker_with_safety(alt_pulses, az_pulses, dt)
    
    if success:
        print("Target Reached Successfully.")
    else:
        print("Movement Interrupted.")

# --- INITIALIZATION ---
GPIO.setmode(GPIO.BCM)
for pin in [DIR1, PUL1, DIR2, PUL2]:
    GPIO.setup(pin, GPIO.OUT)
    GPIO.output(pin, GPIO.LOW)

print("Telescope GOTO Control System Initialized.")

try:
    while True:
        goto_target_interface()
        choice = input("\nPerform another move? (y/n): ")
        if choice.lower() != 'y':
            break
finally:
    GPIO.cleanup()
    print("\nGPIO Cleaned up. Program Terminated.")