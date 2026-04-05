# OpenMV Identification Script (Template)
# 
# Usage:
# 1. Save this script as main.py on your OpenMV/OpenART cam.
# 2. Upload your .tflite model and labels.txt to the SD card.
# 3. Connect UART: P4(TX)->MCU_RX, P5(RX)->MCU_TX.

import sensor, image, time, tf
from pyb import UART, LED

# --- Configuration ---
UART_BAUDRATE = 115200
MODEL_PATH = "model.tflite"   # Your trained model path
LABELS_PATH = "labels.txt"    # Your labels path
CONFIDENCE_THRESHOLD = 0.7    # Minimum confidence to accept result

# --- Initialization ---
sensor.reset()
sensor.set_pixformat(sensor.RGB565)
sensor.set_framesize(sensor.QVGA) # 320x240, adjust based on model requirements
sensor.set_windowing((240, 240))  # Crop to square for typical CNNs
sensor.skip_frames(time=2000)

uart = UART(3, UART_BAUDRATE) # UART3 (P4/P5)
red_led = LED(1)
green_led = LED(2)
blue_led = LED(3)

print("Camera Ready. Waiting for #REQ_ID#...")

def classify_object():
    """Captures an image and runs TFLite classification"""
    img = sensor.snapshot()
    
    # Run the model
    # Note: If your model is for object detection (finding bounding boxes), use tf.detect()
    # If it is for image classification (what is this whole image?), use tf.classify()
    try:
        obj = tf.classify(MODEL_PATH, img, min_scale=1.0, scale_mul=0.8, x_overlap=0.5, y_overlap=0.5)[0]
        
        # Find the label with highest confidence
        output = obj.output() # List of probabilities
        max_val = max(output)
        max_idx = output.index(max_val)
        
        # Load labels
        labels = [line.rstrip() for line in open(LABELS_PATH)]
        label = labels[max_idx]
        
        print("Detected: %s (Conf: %.2f)" % (label, max_val))
        
        if max_val > CONFIDENCE_THRESHOLD:
            # Assumes label is single char like 'A', 'B', '0', '1'
            # If your label is "apple", map it: if label == "apple": return 'A'
            return label[0] 
        else:
            return '?' # Low confidence
            
    except Exception as e:
        print("TF Error:", e)
        return '?'

# --- Main Loop ---
while(True):
    if (uart.any()):
        try:
            # Read command
            line = uart.read().decode().strip()
            
            # Filter for the specific command from MCU
            if "#REQ_ID#" in line:
                blue_led.on()
                
                # 1. Perform Recognition
                result_char = classify_object()
                
                # 2. Send Result
                if result_char != '?':
                    # Protocol: "ID:X"
                    uart.write("ID:%c\n" % result_char)
                    green_led.on()
                    time.sleep(0.1)
                    green_led.off()
                else:
                    # Optional: Send error or retry
                    # uart.write("ID:?\n") 
                    red_led.on()
                    time.sleep(0.1)
                    red_led.off()
                    
                blue_led.off()
                
        except Exception as e:
            print("UART Error:", e)
            
    time.sleep(0.01)
