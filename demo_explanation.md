/**
 * @file demo_explanation.md
 * @brief Giải thích chi tiết về demo FastST7735
 */

# Chi tiết Demo FastST7735

## Tổng quan chương trình

Chương trình này demo khả năng hiển thị tối ưu của thư viện FastST7735lib trên màn hình ST7735 LCD. 

### Kiến trúc chương trình:

1. **Khởi tạo (Initialization)**
   - Cấu hình SPI1 với DMA
   - Khởi tạo ST7735 LCD  
   - Setup thư viện FastDigits
   - Vẽ labels tĩnh

2. **Vòng lặp chính (Main Loop)**
   - Cập nhật dữ liệu giả lập (100Hz)
   - Format dữ liệu thành chuỗi
   - Render chỉ những ký tự thay đổi
   - Delay 10ms

### Dữ liệu hiển thị:

#### Cảm biến IMU (Accelerometer + Gyroscope)
- **Accelerometer** (màu trắng): ax, ay, az (g units, 3 decimal places)
- **Gyroscope** (màu xanh lá): gx, gy, gz (dps units, 2 decimal places)  
- **Temperature** (màu đỏ): temp (°C, 2 decimal places)

#### Thông tin Nguồn điện
- **Voltage** (màu xanh dương): 3.xxx V
- **Current** (màu xanh dương): xxx.xx mA
- **Power** (màu xanh dương): xxx.xx mW (tự động tính từ V×I)

### Tối ưu hóa hiệu suất:

1. **Dirty Character Updates**: Chỉ vẽ lại ký tự thay đổi
2. **SPI-DMA Streaming**: Transfer pixel line-by-line, không block CPU
3. **Budget Control**: Giới hạn max characters render per frame
4. **Batch Rendering**: Update nhiều field cùng lúc hiệu quả

### Simulation Pattern:

Dữ liệu giả lập sử dụng các hàm sine/cosine với tần số khác nhau:
- Accelerometer: Dao động nhanh (0.5-0.7 Hz)
- Gyroscope: Dao động trung bình (0.6-1.2 Hz)  
- Temperature: Dao động chậm (0.1 Hz)
- Power: Dao động điện áp và dòng điện realistic

### Memory Usage:

- **Stack**: ~200 bytes cho line buffers
- **Global**: ~500 bytes cho display buffers
- **No malloc**: Tất cả buffer tĩnh
- **Font data**: ~2KB cho 2 fonts (stored in flash)

### Performance Metrics:

- **Update Rate**: 100 FPS theoretical
- **Actual Rate**: ~80-90 FPS (limited by SPI speed và character changes)
- **SPI Speed**: 24 MHz (max for STM32F411)
- **Character Render Time**: ~2ms per character (8×16 font)

## Cách custom hóa:

### Thay đổi màu sắc:
```c
// Trong Init_Display_Fields()
sensor_fields[0].fg565 = 0xF81F;  // Magenta
```

### Thay đổi vị trí hiển thị:
```c
sensor_fields[0].x = 50;  // Move to center
sensor_fields[0].y = 30;  // Move down
```

### Thay đổi font:
```c
sensor_fields[0].font = &FD_Font12_Digits;  // Use smaller font
```

### Thay đổi format số:
```c
FD_FormatMilliFixed(curr_ax, ax_milli, 8, 4);  // 8 chars, 4 decimals
```

Chương trình này demonstrate được khả năng hiển thị realtime data với hiệu suất cao trên embedded system resource-constrained.