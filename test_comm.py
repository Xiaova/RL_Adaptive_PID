import serial
import serial.tools.list_ports
import time

def find_stm32_port():
    ports = list(serial.tools.list_ports.comports())
    for p in ports:
        # 常见的串口芯片包含 USB, CH340, CP2102, STM 等字样
        if "USB" in p.description.upper() or "CH340" in p.description.upper() or "SERIAL" in p.description.upper():
            print(f"Auto-detected port: {p.device} ({p.description})")
            return p.device
    return None

port_name = find_stm32_port()

if not port_name:
    print("Error: No available serial port found. Please check your connection.")
    exit()

try:
    ser = serial.Serial(port_name, 115200, timeout=1) 
except Exception as e:
    print(f"Error: Could not open port {port_name}. It might be used by another program.")
    print(f"Details: {e}")
    exit()

def send_cmd(cmd):
    full_cmd = f"@{cmd}\n"
    ser.write(full_cmd.encode('utf-8'))
    print(f"Sent: {full_cmd.strip()}")
    time.sleep(0.1)
    
    while ser.in_waiting:
        line = ser.readline().decode('utf-8', errors='ignore').strip()
        if line.startswith("ACK:"):
            print(f"Command Feedback: {line}")
        elif line.startswith("$"):
            # 遥测数据解析示例
            print(f"Telemetry (Hex/Raw): {line}")
        else:
            print(f"Other: {line}")

# 测试流程
print("--- Starting Communication Test ---")
send_cmd("S_P12.5I0.25D0.12")
time.sleep(0.5)
send_cmd("RESET")
time.sleep(0.5)
send_cmd("START")
time.sleep(0.5)

print("--- Testing Synchronous GET ---")
for _ in range(5):
    send_cmd("GET")
    time.sleep(0.2)

ser.close()
print("--- Test Finished ---")
