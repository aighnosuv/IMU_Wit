/**
 * @file demo_explanation.md
 * @brief Tổng quan về FastST7735_exam 
 */

# Chi tiết Demo FastST7735

## Tổng quan chương trình

Chương trình này ứng dụng State Machine, kết hợp việc đọc dữ liệu từ 2 cảm biến gia tốc và từ trường, hiển thị tối ưu trên màn hình ST7735 LCD sử dụng thư viện fastdigit, truyền thông RS-485 

### Kiến trúc chương trình:

1. **FSM (Finite State Machine)**
   - Quyết định trạng thái (INIT/RUN/CAL/ERROR)
   - Chạy pipeline mỗi 5ms  
   - Thực thi lệnh từ queue
   - Xuất Snapshot

2. **ISR (Interupt Service Routine)**
   - Hàm hoạt động khi ngắt được báo, chỉ đăt cờ/đẩy lệnh, việc nặng để main loop() làm
   - Timer: Đặt cờ tick 
   - I2C DMA: Đặt cờ "data mới về"
   - UART IDLE: Cắt khung, Kiểm CRC, Đẩy lệnh vào queue, trả ACK
   - USARTC: Tắt DE/RE

### Dữ liệu hiển thị/xuất RS485:

#### Cảm biến IMU (Accelerometer + Gyroscope + Magnetometer)
- **Accelerometer**
- **Gyroscope**
- **Magnetometer**
- **Temperature**
- **Quarternion** 
- **Euler Attitude**

### Tối ưu hóa hiệu suất:
1. Sử dụng buffer ping pong để tối ưu tối đa.
2. Sử dụng đúng luồng định dạng dữ liệu, tránh phải đổi kiểu nhiều lần và tránh dùng các kiểu khiến tính toán mất thời gian.
3. Sử dụng ngắt và state-machine để tối ưu luồng công việc trong 1 tick.
4. Dữ liệu truyền và hiển thị được lấy từ cùng 1 nguồn (snapshot) và không phải parse lại.
5. Hiển thị sử dụng thư viện fastdigit đã được hoàn thiện.


