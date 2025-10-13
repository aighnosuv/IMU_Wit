# FastST7735 Demo Project

## Mô tả
Dự án demo sử dụng thư viện FastST7735lib để hiển thị dữ liệu cảm biến giả lập trên màn hình ST7735 LCD.

## Tính năng
- Hiển thị dữ liệu Accelerometer (ax, ay, az) với màu trắng
- Hiển thị dữ liệu Gyroscope (gx, gy, gz) với màu xanh lá
- Hiển thị nhiệt độ (Temperature) với màu đỏ
- Hiển thị thông tin nguồn điện (Voltage, Current, Power) với màu xanh dương
- Cập nhật tối ưu chỉ vẽ lại ký tự thay đổi (dirty-character updates)
- Sử dụng SPI-DMA để truyền dữ liệu nhanh

## Cấu hình Hardware
- MCU: STM32F411CEU6
- LCD: ST7735 128x160 pixels
- Kết nối SPI1:
  - SCLK: PA5
  - MOSI: PA7
  - CS: PA4
  - DC: PB0
  - RST: PB1

## Thư viện đã tích hợp
- `fastdigits.h/.c` - Thư viện core
- `font16_digits.h` - Font 8×16 pixels
- `font12_digits.h` - Font 8×12 pixels  
- `fastdigits_batch.h/.c` - Batch rendering

## Dữ liệu giả lập
- **Accelerometer**: Dao động sin/cos từ -1g đến +1g
- **Gyroscope**: Dao động từ -500 đến +500 degrees/sec
- **Temperature**: Dao động quanh 25°C
- **Power**: Voltage ~3.3V, Current ~150mA, Power tự động tính

## Cách build
1. Mở project trong STM32CubeIDE
2. Build project (Ctrl+B)
3. Flash to target MCU

## Cách sử dụng
1. Connect màn hình ST7735 theo sơ đồ pins
2. Flash firmware
3. Màn hình sẽ hiển thị:
   - Title "ST7735" ở đầu
   - Labels cho các loại dữ liệu
   - Dữ liệu cảm biến cập nhật realtime 100Hz

## Performance
- Update rate: 100Hz (10ms/frame)
- Chỉ vẽ lại ký tự thay đổi
- Budget control: max 20 chars sensor + 10 chars power per frame
- DMA transfer để không block CPU

## Customization
Có thể tùy chỉnh:
- Màu sắc các field trong `Init_Display_Fields()`
- Tần số cập nhật trong main loop
- Format số hiển thị với `FD_FormatMilliFixed()`
- Vị trí hiển thị trong cấu hình fields

## Troubleshooting
- Nếu màn hình không hiển thị: Kiểm tra kết nối SPI và power
- Nếu màn hình bị loạn: Kiểm tra cấu hình clock và SPI speed
- Nếu update chậm: Kiểm tra DMA callback `HAL_SPI_TxCpltCallback`