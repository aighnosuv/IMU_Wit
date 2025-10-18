#!/usr/bin/env python3
"""
Test script for WitMotion + Modbus RTU System on STM32F411
Requires: pymodbus, pyserial

Usage: python test_witmotion_modbus.py COM1
"""

import sys
import time
import struct
from pymodbus.client.sync import ModbusSerialClient
import serial

def test_modbus_communication(port, baudrate=115200, slave_addr=0x50):
    """Test Modbus RTU communication"""
    print(f"Testing Modbus RTU on {port} @ {baudrate} bps, slave addr 0x{slave_addr:02X}")
    
    try:
        client = ModbusSerialClient(
            method='rtu',
            port=port,
            baudrate=baudrate,
            timeout=1,
            parity='N',
            stopbits=1,
            bytesize=8
        )
        
        if not client.connect():
            print("Failed to connect to Modbus client")
            return False
            
        print("✓ Modbus client connected")
        
        # Test 1: Read device information
        print("\n--- Device Information ---")
        result = client.read_holding_registers(0x0200, 4, unit=slave_addr)  # Device ID, FW ver, status, error
        if not result.isError():
            device_id = result.registers[0]
            fw_version = result.registers[1] 
            sensor_status = result.registers[2]
            error_code = result.registers[3]
            
            print(f"Device ID: 0x{device_id:04X} ({''.join(chr((device_id >> i) & 0xFF) for i in [8,0])})")
            print(f"Firmware: v{fw_version >> 8}.{fw_version & 0xFF:02d}")
            print(f"Sensor Status: 0x{sensor_status:02X}")
            print(f"Error Code: {error_code}")
        else:
            print(f"Failed to read device info: {result}")
            
        # Test 2: Read sensor data
        print("\n--- Real-time Sensor Data ---")
        for i in range(5):  # Read 5 samples
            # Read acceleration (3 registers from 0x0010)
            result = client.read_holding_registers(0x0010, 3, unit=slave_addr)
            if not result.isError():
                acc_raw = [struct.unpack('>h', struct.pack('>H', reg))[0] for reg in result.registers]
                acc_g = [raw / 32767.0 * 16.0 for raw in acc_raw]
                
                # Read gyroscope (3 registers from 0x0020)  
                result2 = client.read_holding_registers(0x0020, 3, unit=slave_addr)
                if not result2.isError():
                    gyro_raw = [struct.unpack('>h', struct.pack('>H', reg))[0] for reg in result2.registers]
                    gyro_dps = [raw / 32767.0 * 2000.0 for raw in gyro_raw]
                    
                    # Read angles (3 registers from 0x0040)
                    result3 = client.read_holding_registers(0x0040, 3, unit=slave_addr)
                    if not result3.isError():
                        angle_raw = [struct.unpack('>h', struct.pack('>H', reg))[0] for reg in result3.registers]
                        angle_deg = [raw / 32767.0 * 180.0 for raw in angle_raw]
                        
                        print(f"Sample {i+1}:")
                        print(f"  Acc:  X={acc_g[0]:+6.3f}g  Y={acc_g[1]:+6.3f}g  Z={acc_g[2]:+6.3f}g")
                        print(f"  Gyro: X={gyro_dps[0]:+7.1f}°/s Y={gyro_dps[1]:+7.1f}°/s Z={gyro_dps[2]:+7.1f}°/s")
                        print(f"  Angle: R={angle_deg[0]:+6.1f}° P={angle_deg[1]:+6.1f}° Y={angle_deg[2]:+6.1f}°")
                        
            time.sleep(0.1)  # 10Hz sampling
            
        # Test 3: Read statistics
        print("\n--- Communication Statistics ---")
        result = client.read_holding_registers(0x0210, 6, unit=slave_addr)
        if not result.isError():
            rx_count = (result.registers[1] << 16) | result.registers[0]
            tx_count = (result.registers[3] << 16) | result.registers[2] 
            error_count = result.registers[4]
            
            print(f"RX Frames: {rx_count}")
            print(f"TX Frames: {tx_count}")
            print(f"Errors: {error_count}")
            
        client.close()
        print("\n✓ Modbus test completed successfully")
        return True
        
    except Exception as e:
        print(f"Modbus test error: {e}")
        return False

def test_witmotion_streaming(port, baudrate=115200, duration=5):
    """Test WitMotion 0x55 streaming data"""
    print(f"\nTesting WitMotion streaming on {port} @ {baudrate} bps for {duration}s")
    
    try:
        ser = serial.Serial(port, baudrate, timeout=1)
        print("✓ Serial port opened")
        
        frame_count = 0
        start_time = time.time()
        
        while (time.time() - start_time) < duration:
            data = ser.read(1)
            if len(data) == 1 and data[0] == 0x55:  # WitMotion frame header
                # Read frame ID
                frame_id = ser.read(1)
                if len(frame_id) == 1:
                    # Read 8 data bytes
                    frame_data = ser.read(8)
                    if len(frame_data) == 8:
                        # Read checksum
                        checksum = ser.read(1)
                        if len(checksum) == 1:
                            # Validate checksum
                            calc_sum = (0x55 + frame_id[0] + sum(frame_data)) & 0xFF
                            if calc_sum == checksum[0]:
                                frame_count += 1
                                
                                if frame_id[0] == 0x51:  # Acceleration
                                    acc_x = struct.unpack('<h', frame_data[0:2])[0]
                                    acc_y = struct.unpack('<h', frame_data[2:4])[0]
                                    acc_z = struct.unpack('<h', frame_data[4:6])[0]
                                    temp = struct.unpack('<h', frame_data[6:8])[0]
                                    
                                    acc_x_g = acc_x / 32767.0 * 16.0
                                    acc_y_g = acc_y / 32767.0 * 16.0  
                                    acc_z_g = acc_z / 32767.0 * 16.0
                                    temp_c = temp / 100.0
                                    
                                    print(f"WIT Accel: X={acc_x_g:+6.3f}g Y={acc_y_g:+6.3f}g Z={acc_z_g:+6.3f}g T={temp_c:4.1f}°C")
                                    
                                elif frame_id[0] == 0x53:  # Angles
                                    roll = struct.unpack('<h', frame_data[0:2])[0]
                                    pitch = struct.unpack('<h', frame_data[2:4])[0] 
                                    yaw = struct.unpack('<h', frame_data[4:6])[0]
                                    
                                    roll_deg = roll / 32767.0 * 180.0
                                    pitch_deg = pitch / 32767.0 * 180.0
                                    yaw_deg = yaw / 32767.0 * 180.0
                                    
                                    print(f"WIT Angle: R={roll_deg:+6.1f}° P={pitch_deg:+6.1f}° Y={yaw_deg:+6.1f}°")
        
        ser.close()
        print(f"\n✓ WitMotion streaming test completed: {frame_count} valid frames in {duration}s ({frame_count/duration:.1f} fps)")
        return True
        
    except Exception as e:
        print(f"WitMotion streaming test error: {e}")
        return False

def send_witmotion_command(port, baudrate=115200, cmd_addr=0x50, reg_addr=0x02, reg_value=0x03):
    """Send WitMotion 0xFFAA command (example: set output rate)"""
    print(f"\nSending WitMotion command: Write reg 0x{reg_addr:02X} = 0x{reg_value:04X}")
    
    try:
        ser = serial.Serial(port, baudrate, timeout=1)
        
        # Build 0xFFAA command frame
        frame = bytearray([
            0xFF, 0xAA,           # Header
            cmd_addr,             # Device address
            0x08,                 # Function: Write register
            0x03,                 # Data length
            reg_addr,             # Register address
            reg_value & 0xFF,     # Value low byte
            reg_value >> 8        # Value high byte
        ])
        
        # Calculate CRC16
        from crc import Calculator, Configuration
        config = Configuration(width=16, polynomial=0xA001, init_value=0xFFFF, final_xor_value=0x0000, reverse_input=True, reverse_output=True)
        calculator = Calculator(config)
        crc = calculator.checksum(frame)
        
        frame.extend([crc & 0xFF, crc >> 8])  # CRC little endian
        
        # Send command
        ser.write(frame)
        print(f"Command sent: {' '.join(f'{b:02X}' for b in frame)}")
        
        # Wait for response (optional)
        time.sleep(0.1)
        response = ser.read(20)  # Read up to 20 bytes
        if len(response) > 0:
            print(f"Response: {' '.join(f'{b:02X}' for b in response)}")
        else:
            print("No response received")
            
        ser.close()
        return True
        
    except Exception as e:
        print(f"WitMotion command error: {e}")
        return False

def main():
    if len(sys.argv) < 2:
        print("Usage: python test_witmotion_modbus.py <COM_PORT>")
        print("Example: python test_witmotion_modbus.py COM1")
        sys.exit(1)
        
    port = sys.argv[1]
    
    print("=" * 60)
    print("WitMotion + Modbus RTU System Test")
    print("=" * 60)
    
    # Test Modbus communication
    modbus_ok = test_modbus_communication(port)
    
    if modbus_ok:
        # Test WitMotion streaming
        witmotion_ok = test_witmotion_streaming(port, duration=3)
        
        # Test WitMotion command
        if witmotion_ok:
            send_witmotion_command(port, reg_addr=0x02, reg_value=0x03)  # Set 100Hz rate
    
    print("\n" + "=" * 60)
    print("Test Summary:")
    print(f"  Modbus RTU: {'✓ PASS' if modbus_ok else '✗ FAIL'}")
    print(f"  WitMotion:  {'✓ PASS' if 'witmotion_ok' in locals() and witmotion_ok else '✗ FAIL'}")
    print("=" * 60)

if __name__ == "__main__":
    main()