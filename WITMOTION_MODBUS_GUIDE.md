# WitMotion Protocol + Modbus RTU System for STM32F411

## Tổng quan hệ thống

Đây là hệ thống IMU hoàn chỉnh cho STM32F411 hỗ trợ **dual protocol**:
- **WitMotion Protocol**: Streaming data (0x55) và commands (0xFFAA) 
- **Modbus RTU**: Function 0x03 (Read Holding Registers) với mapping tương thích WitMotion

## Đặc điểm kỹ thuật

### Hardware
- **MCU**: STM32F411CEU6 (100MHz)
- **IMU**: MPU9250 (I2C3) + AK09911 (I2C1)
- **Display**: ST7735 LCD (SPI1)
- **Communication**: RS485 (UART1) với DE/RE control
- **Update Rate**: 100-200Hz sensor, 25-50Hz display

### Communication Protocols

#### WitMotion Protocol (0x55 Streaming)
- **0x55 0x50**: Time data (BCD format)
- **0x55 0x51**: Acceleration (±16g → ±32767)
- **0x55 0x52**: Angular velocity (±2000dps → ±32767)  
- **0x55 0x53**: Euler angles (±180° → ±32767)
- **0x55 0x54**: Magnetic field (±8 Gauss → ±32767)
- **0x55 0x59**: Quaternion (Q15 format)

#### WitMotion Commands (0xFFAA)
- **0xFFAA + ADDR + FUNC + LEN + DATA + CRC16**
- **Function 0x01/0x27**: Read register
- **Function 0x08/0x28**: Write register
- **Function 0x03**: Read multiple registers

#### Modbus RTU (Function 0x03)
- **Slave Address**: 0x50 (configurable)
- **Function**: 0x03 Read Holding Registers
- **CRC16**: Polynomial 0xA001
- **Register Map**: Tương thích WitMotion

## Register Map (Modbus + WitMotion)

### Sensor Data Registers (0x0000-0x00FF)
```
0x0000  Time: Year.Month (BCD)
0x0001  Time: Day.Hour (BCD)
0x0002  Time: Min.Sec (BCD) 
0x0003  Time: Milliseconds

0x0010  Acceleration X (±16g → ±32767)
0x0011  Acceleration Y
0x0012  Acceleration Z

0x0020  Gyroscope X (±2000dps → ±32767)
0x0021  Gyroscope Y
0x0022  Gyroscope Z

0x0030  Magnetometer X (±8 Gauss → ±32767)
0x0031  Magnetometer Y
0x0032  Magnetometer Z

0x0040  Roll angle (±180° → ±32767)
0x0041  Pitch angle
0x0042  Yaw angle

0x0050  Quaternion W (Q15 format)
0x0051  Quaternion X
0x0052  Quaternion Y
0x0053  Quaternion Z

0x0060  Temperature (°C × 100)
0x0061  Tick counter (lower 16 bits)
0x0062  Tick counter (upper 16 bits)
```

### Configuration Registers (0x0100-0x01FF)
```
0x0100  Save configuration (WIT_REG_SAVE)
0x0101  Calibration mode (WIT_REG_CALSW)
0x0102  Output rate setting (WIT_REG_RSW)
0x0103  Return rate (WIT_REG_RRATE)
0x0104  Baud rate (WIT_REG_BAUD)
0x011A  Device address (WIT_REG_IICADDR)
```

### Status Registers (0x0200-0x02FF)
```
0x0200  Device ID (0x4200 = "WT42")
0x0201  Firmware version
0x0202  Sensor status flags
0x0203  Last error code
0x0210  RX frame count (lower 16)
0x0211  RX frame count (upper 16)
0x0212  TX frame count (lower 16)
0x0213  TX frame count (upper 16)
0x0214  Error count
0x0220  Uptime seconds (lower 16)
0x0221  Uptime seconds (upper 16)
```

## API Usage

### Khởi tạo hệ thống
```c
// Trong main()
Init_Communications();  // Khởi tạo protocols
HAL_TIM_Base_Start_IT(&htim2);  // 100Hz sensor + comm
HAL_TIM_Base_Start_IT(&htim3);  // 25-50Hz UI
```

### Đọc sensor data (Modbus)
```python
# Python example với pymodbus
from pymodbus.client.sync import ModbusSerialClient

client = ModbusSerialClient(method='rtu', port='COM1', baudrate=115200)
client.connect()

# Đọc acceleration (3 registers từ 0x0010)
result = client.read_holding_registers(0x0010, 3, unit=0x50)
if result.isError():
    print("Modbus error")
else:
    acc_x = int16(result.registers[0]) / 32767.0 * 16.0  # Convert to g
    acc_y = int16(result.registers[1]) / 32767.0 * 16.0
    acc_z = int16(result.registers[2]) / 32767.0 * 16.0
    print(f"Acceleration: X={acc_x:.3f}g Y={acc_y:.3f}g Z={acc_z:.3f}g")

client.close()
```

### WitMotion streaming (automatic)
Hệ thống tự động stream data theo rate cấu hình:
- Rate setting trong register 0x0102
- Streaming enabled/disabled trong WIT_SetStreamConfig()

### Test với simulated data
```c
// Trong code, có thể set test data:
float test_acc[3] = {0.0f, 0.0f, 1000.0f};  // 1g on Z
float test_gyro[3] = {0.0f, 0.0f, 0.0f};    // No rotation
float test_euler[3] = {10.0f, 5.0f, 45.0f}; // Roll, Pitch, Yaw
SNAP_SetTestData(test_acc, test_gyro, NULL, test_euler, 25.0f);
```

## Configuration

### RS485 Settings (user_config.h)
```c
#define RS485_UART               huart1
#define RS485_BAUD_RATE          115200
#define RS485_DE_RE_GPIO_Port    GPIOA  
#define RS485_DE_RE_Pin          GPIO_PIN_8
```

### Device Settings
```c
#define DEVICE_ADDRESS           0x50    // WitMotion device address
#define MODBUS_SLAVE_ADDR        0x50    // Modbus slave address  
#define DEVICE_SERIAL            "WT4200000001"
```

### Scaling Constants
```c
#define ACC_SCALE_16G            2048.0f   // ±16g → ±32767
#define GYRO_SCALE_2000DPS       16.384f   // ±2000dps → ±32767
#define MAG_SCALE_GAUSS          4096.0f   // ±8 Gauss → ±32767
#define ANGLE_SCALE_180DEG       182.0444f // ±180° → ±32767
#define TEMP_SCALE_100           100.0f    // °C × 100
```

## Data Formats

### WitMotion 0x55 Frames
```
Header ID  Data[8]               Checksum
0x55   0x51 AX_L AX_H AY_L AY_H AZ_L AZ_H T_L T_H  SUM
```

### Modbus RTU Frame
```
Addr Func StartAddr RegCount CRC16
0x50 0x03 0x00 0x10 0x00 0x03 CRC_L CRC_H
```

### Modbus Response
```
Addr Func ByteCount Data[N]        CRC16
0x50 0x03 0x06      REG1_H REG1_L REG2_H REG2_L REG3_H REG3_L CRC_L CRC_H
```

## Performance

### Timing
- **Sensor Update**: 100-200Hz (5-10ms period)
- **Protocol Streaming**: 100Hz WitMotion frames
- **Modbus Response**: <10ms latency
- **Display Update**: 25-50Hz (20-40ms period)

### Memory Usage
- **RAM**: ~2KB for buffers and protocol state
- **Flash**: ~15KB additional code
- **Stack**: ~500 bytes max recursion

## Debugging

### Statistics API
```c
uint32_t wit_rx, wit_tx, wit_err;
WIT_GetStats(&wit_protocol, &wit_rx, &wit_tx, &wit_err);

uint32_t mb_rx, mb_tx, mb_err;  
MB_GetStats(&modbus_slave, &mb_rx, &mb_tx, &mb_err);

printf("WIT: RX=%lu TX=%lu ERR=%lu\\n", wit_rx, wit_tx, wit_err);
printf("Modbus: RX=%lu TX=%lu ERR=%lu\\n", mb_rx, mb_tx, mb_err);
```

### Register Names (for debugging)
```c
const char* reg_name = MB_GetRegisterName(0x0010);  // Returns "ACCEL_X"
```

## Testing

### Modbus Test Tool
Dùng **Modbus Poll** hoặc **pymodbus** để test:
```bash
# Read 16 sensor registers starting from 0x0010
modbus_client.read_holding_registers(0x0010, 16, unit=0x50)
```

### WitMotion Test
Dùng **Serial Monitor** để xem 0x55 frames hoặc gửi 0xFFAA commands.

## Khắc phục sự cố

### Không nhận được data
1. Kiểm tra RS485 wiring và DE/RE control
2. Verify baud rate (115200 default)
3. Check device address (0x50 default)

### Checksum errors
1. Kiểm tra CRC16 implementation (polynomial 0xA001)
2. Verify frame format và byte order
3. Check for electrical noise trên RS485 line

### Performance issues
1. Reduce sensor update rate nếu cần
2. Optimize display update frequency
3. Check for I2C sensor timeouts

## Files được tạo/sửa đổi

### New Files:
- `Core/Inc/user_config.h` - Configuration constants
- `Core/Inc/crc16.h/.c` - CRC calculations
- `Core/Inc/wit_protocol.h/.c` - WitMotion protocol
- `Core/Inc/modbus_slave.h/.c` - Modbus RTU slave
- `Core/Inc/snapshot.h` (updated) - Sensor data structure
- `Core/Src/snapshot.c` (updated) - Snapshot implementation

### Modified Files:
- `Core/Src/main.c` - Integration và main loop
- Debug code removed from existing files

Hệ thống đã sẵn sàng cho việc build và test!