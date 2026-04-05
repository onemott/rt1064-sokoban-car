# OpenMV UART Identification Demo
#
# This script demonstrates how to receive a #REQ_ID# command from the MCU
# and respond with an identification result (e.g., ID:A).

import time
from pyb import UART, LED

# Initialize UART
# UART(3) corresponds to P4 (TX) and P5 (RX) on OpenMV H7
# Ensure baudrate matches MCU (115200)
uart = UART(3, 115200)

# Initialize LEDs for status indication
red_led = LED(1)
green_led = LED(2)
blue_led = LED(3)

print("UART Identification Demo Started")

while(True):
    # Check if data is available
    if (uart.any()):
        # Read a line from UART
        # Note: readline() returns bytes, need to decode to string
        try:
            line = uart.readline().decode().strip()
            print("Received:", line)
            
            # Check for identification request
            if line == "#REQ_ID#":
                print("Processing identification request...")
                
                # Turn on Blue LED to indicate processing
                blue_led.on()
                
                # Simulate identification delay (e.g., taking snapshot, running model)
                time.sleep(1.0) 
                
                # Mock result: 'A' (Replace this with actual recognition logic)
                result_id = 'A' 
                
                # Send result back to MCU
                # Format: ID:X (where X is the character)
                response = "ID:%c\n" % result_id
                uart.write(response)
                print("Sent:", response.strip())
                
                # Indicate success with Green LED blink
                blue_led.off()
                green_led.on()
                time.sleep(0.5)
                green_led.off()
                
        except Exception as e:
            print("Error reading UART:", e)
            red_led.on()
            time.sleep(0.1)
            red_led.off()
            
    # Small delay to prevent busy waiting
    time.sleep(0.01)
