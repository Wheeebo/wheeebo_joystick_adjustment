import serial.tools.list_ports
import subprocess
import re
import time

def find_esp32_ports(pattern, processed_ports):
    ports = serial.tools.list_ports.comports()
    return [port.device for port in ports if re.match(pattern, port.device) and port.device not in processed_ports]

def upload_to_port(port):
    print(f"Attempting to upload to {port}...")
    result = subprocess.run(["platformio", "run", "--target", "upload", "--upload-port", port], capture_output=False)
    if result.returncode == 0:
        print(f"Successfully uploaded to {port}")
        return True
    else:
        print(f"Failed to upload to {port}")
        return False

# Pattern matching the common prefix of your ESP32 boards
pattern = r"/dev/cu\.usbserial-.*"
processed_ports = set()

while True:
    esp32_ports = find_esp32_ports(pattern, processed_ports)
    for port in esp32_ports:
        if upload_to_port(port):
            processed_ports.add(port)
    time.sleep(5)  # Check for new boards every 5 seconds
