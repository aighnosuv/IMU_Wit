/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * @file           : main.c
  * @brief          : Main program body
  ******************************************************************************
  * @attention
  *
  * Copyright (c) 2025 STMicroelectronics.
  * All rights reserved.
  *
  * This software is licensed under terms that can be found in the LICENSE file
  * in the root directory of this software component.
  * If no LICENSE file comes with this software, it is provided AS-IS.
  *
  ******************************************************************************
  */
/* USER CODE END Header */
/* Includes ------------------------------------------------------------------*/
#include "main.h"

/* Private includes ----------------------------------------------------------*/
/* USER CODE BEGIN Includes */
#include "fastdigits.h"
#include "font16_digits.h"
#include "font12_digits.h"
#include "mpu9250.h"
#include "ak09911.h"
#include "madgwick.h"
#include "snapshot.h"
#include "wit_protocol.h"
#include "modbus_slave.h"
#include "user_config.h"
#include "crc16.h"
#include <math.h>
#include <string.h>
/* USER CODE END Includes */

/* Private typedef -----------------------------------------------------------*/
/* USER CODE BEGIN PTD */
// Use the structures from fastdigits library
// FD_Sensor_Data_t, FD_Power_Data_t, FD_Display_Field_t are now in fastdigits.h
/* USER CODE END PTD */

/* Private define ------------------------------------------------------------*/
/* USER CODE BEGIN PD */

// Communication protocol device addresses
#define DEVICE_ADDRESS      0x50    // WitMotion device address
#define MODBUS_SLAVE_ADDR   0x50    // Modbus slave address (same as WIT)

/* USER CODE END PD */

/* Private macro -------------------------------------------------------------*/
/* USER CODE BEGIN PM */

/* USER CODE END PM */

/* Private variables ---------------------------------------------------------*/
I2C_HandleTypeDef hi2c1;
I2C_HandleTypeDef hi2c3;
DMA_HandleTypeDef hdma_i2c1_rx;
DMA_HandleTypeDef hdma_i2c3_rx;

SPI_HandleTypeDef hspi1;
DMA_HandleTypeDef hdma_spi1_tx;

TIM_HandleTypeDef htim2;
TIM_HandleTypeDef htim3;

UART_HandleTypeDef huart1;
UART_HandleTypeDef huart6;  // Keep declaration for compatibility
DMA_HandleTypeDef hdma_usart1_rx;
DMA_HandleTypeDef hdma_usart1_tx;

/* USER CODE BEGIN PV */
//=============================================================================
// SYSTEM CONTROL FLAGS
//=============================================================================
volatile bool flag_sense = false;  // 100-200 Hz - sensor read + filter
volatile bool flag_ui = false;     // 25-50 Hz - UI update
volatile bool flag_comm = false;   // RS485 communication processing

//=============================================================================
// SENSOR SYSTEM
//=============================================================================
static mpu9250_data_t mpu_data;
static ak09911_t ak_device;
static ak09911_data_t ak_data;
static madgwick_t madgwick_filter;
static uint32_t quat_update_count = 0;

// Display compatibility structures
static FD_Sensor_Data_t sensor_data;
static FD_Quaternion_Data_t quat_data;

//=============================================================================
// COMMUNICATION PROTOCOLS
//=============================================================================
static wit_protocol_t wit_protocol;
static mb_slave_t modbus_slave;

// RS485 buffers and control
static uint8_t rs485_rx_buffer[256];
static uint8_t rs485_tx_buffer[256]; 
static volatile uint16_t rs485_rx_head = 0;
static volatile uint16_t rs485_rx_tail = 0;
static volatile bool rs485_tx_busy = false;

//=============================================================================
// SYSTEM STATE MACHINE
//=============================================================================
typedef enum {
    STATE_INIT,
    STATE_READ_SENSORS,
    STATE_PROCESS_DATA,
    STATE_UPDATE_DISPLAY,
    STATE_COMMUNICATIONS,
    STATE_IDLE,
    STATE_ERROR
} SystemState_t;

static SystemState_t current_state = STATE_INIT;
static uint32_t last_sensor_update = 0;
static uint32_t last_display_update = 0;
static uint32_t sensor_error_count = 0;
/* USER CODE END PV */

/* Private function prototypes -----------------------------------------------*/
void SystemClock_Config(void);
static void MX_GPIO_Init(void);
static void MX_DMA_Init(void);
static void MX_SPI1_Init(void);
static void MX_I2C1_Init(void);
static void MX_I2C3_Init(void);
static void MX_TIM2_Init(void);
static void MX_TIM3_Init(void);
static void MX_USART1_UART_Init(void);
// MX_USART6_UART_Init removed (no longer using UART6)
/* USER CODE BEGIN PFP */
//=============================================================================
// HARDWARE INITIALIZATION
//=============================================================================
static void Init_Display(void);
static void Init_Sensors(void);
static void Init_Communications(void);
static void ST7735_Init(void);
static void ST7735_WriteCommand(uint8_t cmd);
static void ST7735_WriteData(uint8_t* data, uint16_t len);

//=============================================================================
// SENSOR PROCESSING
//=============================================================================
static void Update_Quaternion_Madgwick(float ax, float ay, float az, float gx, float gy, float gz, float mx, float my, float mz);
static void SENSE_ReadAll(void);
static void FILTER_Update(void);
static void Process_Sensor_Data(void);

//=============================================================================
// COMMUNICATION SYSTEM  
//=============================================================================
static void Process_Communications(void);
static bool RS485_SendData(const uint8_t* data, uint16_t len);
static void RS485_ProcessReceivedData(void);
static void WIT_StreamCallback(uint8_t id, const uint8_t* data, uint8_t len);
static void WIT_CommandCallback(uint8_t addr, uint8_t func, uint8_t len, const uint8_t* data);

//=============================================================================
// DISPLAY AND UI
//=============================================================================
static void UI_PushDirtyRects(void);
static void Update_Display_Data(void);

//=============================================================================
// SYSTEM STATE MACHINE
//=============================================================================
static void StateMachine_Process(void);
static void Handle_Sensor_Errors(void);

//=============================================================================
// UART/DMA CALLBACKS
//=============================================================================
void HAL_UART_RxCpltCallback(UART_HandleTypeDef *huart);
void HAL_UART_TxCpltCallback(UART_HandleTypeDef *huart);
void HAL_UART_ErrorCallback(UART_HandleTypeDef *huart);
/* USER CODE END PFP */

/* Private user code ---------------------------------------------------------*/
/* USER CODE BEGIN 0 */

//=============================================================================
// TIMER CALLBACKS - SYSTEM SCHEDULER
//=============================================================================

void HAL_TIM_PeriodElapsedCallback(TIM_HandleTypeDef *htim)
{
  if (htim->Instance == TIM2) {
    // TIM2: 100-200 Hz - sensor reading, filtering, and protocol streaming
    flag_sense = true;
    flag_comm = true;  // Process communications at sensor rate
  } 
  else if (htim->Instance == TIM3) {
    // TIM3: 25-50 Hz - UI update
    flag_ui = true;
  }
}

/**
 * @brief Initialize ST7735 LCD
 */
static void ST7735_Init(void) {
    // Reset sequence
    HAL_GPIO_WritePin(RST_GPIO_Port, RST_Pin, GPIO_PIN_RESET);
    HAL_Delay(50);
    HAL_GPIO_WritePin(RST_GPIO_Port, RST_Pin, GPIO_PIN_SET);
    HAL_Delay(50);
    
    // ST7735 initialization sequence
    ST7735_WriteCommand(0x01); // Software reset
    HAL_Delay(150);
    
    ST7735_WriteCommand(0x11); // Sleep out
    HAL_Delay(500);
    
    ST7735_WriteCommand(0x3A); // Color format
    uint8_t data1 = 0x05; // 16-bit color
    ST7735_WriteData(&data1, 1);
    
    ST7735_WriteCommand(0x36); // Memory access control
    uint8_t data2 = 0x00; // Normal orientation
    ST7735_WriteData(&data2, 1);
    
    ST7735_WriteCommand(0x29); // Display on
    HAL_Delay(100);
}

/**
 * @brief Send command to ST7735
 */
static void ST7735_WriteCommand(uint8_t cmd) {
    FD_CS_LOW();
    FD_DC_CMD();
    HAL_SPI_Transmit(&hspi1, &cmd, 1, HAL_MAX_DELAY);
    FD_CS_HIGH();
}

/**
 * @brief Send data to ST7735
 */
static void ST7735_WriteData(uint8_t* data, uint16_t len) {
    FD_CS_LOW();
    FD_DC_DATA();
    HAL_SPI_Transmit(&hspi1, data, len, HAL_MAX_DELAY);
    FD_CS_HIGH();
}

//=============================================================================
// COMMUNICATION SYSTEM IMPLEMENTATION  
//=============================================================================

/**
 * @brief Initialize communication protocols
 */
static void Init_Communications(void) {
    // Initialize snapshot system
    SNAP_Init();
    
    // Initialize WitMotion protocol
    WIT_Init(&wit_protocol, DEVICE_ADDRESS, RS485_SendData);
    WIT_SetCallbacks(&wit_protocol, WIT_StreamCallback, WIT_CommandCallback);
    WIT_SetStreamConfig(&wit_protocol, WIT_RATE_100HZ, true);
    
    // Initialize Modbus RTU slave 
    MB_Init(&modbus_slave, MODBUS_SLAVE_ADDR, RS485_SendData);
    
    // Start UART reception with circular buffer
    HAL_UART_Receive_IT(&RS485_UART, &rs485_rx_buffer[0], 1);
}

/**
 * @brief RS485 send data function (callback for protocols)
 */
static bool RS485_SendData(const uint8_t* data, uint16_t len) {
    if (!data || len == 0 || rs485_tx_busy) return false;
    
    // Enable transmit mode (DE/RE high)
    HAL_GPIO_WritePin(RS485_DE_RE_GPIO_Port, RS485_DE_RE_Pin, GPIO_PIN_SET);
    
    // Copy data to TX buffer
    if (len <= sizeof(rs485_tx_buffer)) {
        memcpy(rs485_tx_buffer, data, len);
        rs485_tx_busy = true;
        
        // Send data via DMA
        if (HAL_UART_Transmit_DMA(&RS485_UART, rs485_tx_buffer, len) == HAL_OK) {
            return true;
        } else {
            rs485_tx_busy = false;
            HAL_GPIO_WritePin(RS485_DE_RE_GPIO_Port, RS485_DE_RE_Pin, GPIO_PIN_RESET);
            return false;
        }
    }
    
    return false;
}

/**
 * @brief Process received RS485 data
 */
static void RS485_ProcessReceivedData(void) {
    // Process circular buffer
    while (rs485_rx_tail != rs485_rx_head) {
        uint8_t byte = rs485_rx_buffer[rs485_rx_tail];
        rs485_rx_tail = (rs485_rx_tail + 1) % sizeof(rs485_rx_buffer);
        
        // Feed byte to both protocols
        WIT_ProcessByte(&wit_protocol, byte);
        MB_ProcessByte(&modbus_slave, byte);
    }
}

/**
 * @brief WitMotion streaming data callback
 */
static void WIT_StreamCallback(uint8_t id, const uint8_t* data, uint8_t len) {
    // Handle received streaming data if needed
    // For now, we only send data, don't expect to receive streaming frames
}

/**
 * @brief WitMotion command callback
 */
static void WIT_CommandCallback(uint8_t addr, uint8_t func, uint8_t len, const uint8_t* data) {
    // Handle received commands if needed
    // Most commands are handled automatically by the protocol layer
}

/**
 * @brief Process communication protocols
 */
static void Process_Communications(void) {
    // Process received data
    RS485_ProcessReceivedData();
    
    // Update Modbus cache with latest sensor data
    MB_UpdateCache(&modbus_slave);
    
    // Process WitMotion streaming (automatic based on configured rate)
    WIT_ProcessStreaming(&wit_protocol);
    
    // Handle Modbus timeouts
    static uint32_t last_mb_check = 0;
    uint32_t now = HAL_GetTick();
    if ((now - last_mb_check) >= MB_TIMEOUT_MS) {
        last_mb_check = now;
        MB_HandleTimeout(&modbus_slave);
    }
}

//=============================================================================
// UART/DMA INTERRUPT CALLBACKS
//=============================================================================

/**
 * @brief UART RX complete callback
 */
void HAL_UART_RxCpltCallback(UART_HandleTypeDef *huart) {
    if (huart->Instance == RS485_UART.Instance) {
        // Move head pointer for circular buffer
        rs485_rx_head = (rs485_rx_head + 1) % sizeof(rs485_rx_buffer);
        
        // Restart reception for next byte
        HAL_UART_Receive_IT(&RS485_UART, &rs485_rx_buffer[rs485_rx_head], 1);
    }
}

/**
 * @brief UART TX complete callback  
 */
void HAL_UART_TxCpltCallback(UART_HandleTypeDef *huart) {
    if (huart->Instance == RS485_UART.Instance) {
        // Switch back to receive mode (DE/RE low)
        HAL_GPIO_WritePin(RS485_DE_RE_GPIO_Port, RS485_DE_RE_Pin, GPIO_PIN_RESET);
        rs485_tx_busy = false;
    }
}

/**
 * @brief UART error callback
 */
void HAL_UART_ErrorCallback(UART_HandleTypeDef *huart) {
    if (huart->Instance == RS485_UART.Instance) {
        // Handle UART errors
        rs485_tx_busy = false;
        HAL_GPIO_WritePin(RS485_DE_RE_GPIO_Port, RS485_DE_RE_Pin, GPIO_PIN_RESET);
        
        // Restart reception
        HAL_UART_Receive_IT(&RS485_UART, &rs485_rx_buffer[rs485_rx_head], 1);
    }
}

//=============================================================================
// SENSOR DATA PROCESSING
//=============================================================================

/**
 * @brief Process sensor data and update snapshot
 */
static void Process_Sensor_Data(void) {
    // Update sensor data snapshot for protocols
    SNAP_UpdateFromSensors();
    
    // Update display data structures (legacy compatibility)
    Update_Display_Data();
}

/**
 * @brief Update display data from sensor readings
 */
static void Update_Display_Data(void) {
    // Update FD_Sensor_Data_t structure for display
    sensor_data.ax = (int32_t)(mpu_data.accel_x * 1000.0f);  // Convert to mg
    sensor_data.ay = (int32_t)(mpu_data.accel_y * 1000.0f);
    sensor_data.az = (int32_t)(mpu_data.accel_z * 1000.0f);
    
    sensor_data.gx = (int32_t)(mpu_data.gyro_x * 1000.0f);  // Convert to milli-dps
    sensor_data.gy = (int32_t)(mpu_data.gyro_y * 1000.0f);
    sensor_data.gz = (int32_t)(mpu_data.gyro_z * 1000.0f);
    
    sensor_data.mx = (int32_t)(ak_data.x_uT * 1000.0f);  // Convert to milli-µT
    sensor_data.my = (int32_t)(ak_data.y_uT * 1000.0f);
    sensor_data.mz = (int32_t)(ak_data.z_uT * 1000.0f);
    
    sensor_data.temp = (int32_t)(mpu_data.temp * 1000.0f);  // Convert to milli-celsius
    
    sensor_data.heading = ak_data.heading_deg;
    
    // Quaternion and Euler angles are updated in Update_Quaternion_Madgwick
}

/**
 * @brief Initialize display and FastDigits library
 */
static void Init_Display(void) {
    // Initialize ST7735
    ST7735_Init();
    
    // Configure FastDigits library
    fd_lcd_width = 128;
    fd_lcd_height = 160;
    fd_xstart = 0;
    fd_ystart = 0;
    FD_Init();
    
    // Initialize display fields
    FD_Init_Display_Fields();
    
    // Clear screen (fill with black)
    FD_LCD_SetAddrWindow(0, 0, 127, 159);
    FD_CS_LOW();
    FD_DC_DATA();
    uint16_t black_pixel = 0x0000;
    for(int i = 0; i < 128 * 160; i++) {
        HAL_SPI_Transmit(&hspi1, (uint8_t*)&black_pixel, 2, HAL_MAX_DELAY);
    }
    FD_CS_HIGH();
}



/**
 * @brief Initialize sensors (MPU9250 and AK09911)
 */
static void Init_Sensors(void) {
    HAL_Delay(50); // Allow I2C to stabilize
    
    // Initialize MPU9250 on I2C3 (PA8=SCL, PB4=SDA)
    if (MPU9250_Init(&hi2c3) == HAL_OK) {
        // MPU9250 initialized successfully on I2C3
        // Configure sample rate and sensitivity if needed
    }
    
    HAL_Delay(10);
    
    // Initialize AK09911 magnetometer on I2C1 (PB6=SCL, PB7=SDA)
    if (AK09911_Init(&ak_device, &hi2c1, AK09911_ADDR) == HAL_OK) {
        // AK09911 initialized successfully on I2C1
        // Set continuous measurement mode at 100Hz
        AK09911_SetMode(&ak_device, AK_MODE_CONT_100);
    }
    
    HAL_Delay(100); // Let sensors stabilize and begin measurements

    // Initialize Madgwick filter
    // Parameters: sample_freq = 100Hz, beta = 0.5 (responsive for real-time applications)
    madgwick_init(&madgwick_filter, 100.0f, 0.5f);

    // Initialize quaternion data structure
    quat_data.q0 = 1.0f;
    quat_data.q1 = 0.0f;
    quat_data.q2 = 0.0f;
    quat_data.q3 = 0.0f;
    quat_data.roll = 0.0f;
    quat_data.pitch = 0.0f;
    quat_data.yaw = 0.0f;
}

// Note: Update_Sensor_Data() function has been integrated into StateMachine_Process()

/**
 * @brief Madgwick AHRS filter for attitude estimation
 * @param ax, ay, az Accelerometer readings (g)
 * @param gx, gy, gz Gyroscope readings (rad/s)
 * @param mx, my, mz Magnetometer readings (µT)
 */
static void Update_Quaternion_Madgwick(float ax, float ay, float az, float gx, float gy, float gz, float mx, float my, float mz) {
    quat_update_count++; // Debug counter to verify function is called
    
    // Dynamic beta adjustment based on motion
    float accel_magnitude = sqrtf(ax * ax + ay * ay + az * az);
    float gyro_magnitude = sqrtf(gx * gx + gy * gy + gz * gz);
    
    // Adjust beta based on motion level
    float beta = 0.5f; // Default responsive value
    
    if (accel_magnitude < 0.8f || accel_magnitude > 1.2f) {
        // High acceleration (not just gravity) - trust gyro more
        beta = 0.2f;
    } else if (gyro_magnitude < 0.1f) {
        // Low rotation - can trust accelerometer more
        beta = 0.8f;
    }
    
    madgwick_set_beta(&madgwick_filter, beta);
    
    // Check if magnetometer data is valid for AHRS (9DOF) or use IMU only (6DOF)
    if (mx != 0.0f || my != 0.0f || mz != 0.0f) {
        // Use AHRS algorithm (9DOF) with magnetometer
        madgwick_update_ahrs(&madgwick_filter, gx, gy, gz, ax, ay, az, mx, my, mz);
    } else {
        // Use IMU algorithm (6DOF) without magnetometer
        madgwick_update_imu(&madgwick_filter, gx, gy, gz, ax, ay, az);
    }
    
    // Get updated quaternion and Euler angles from filter
    madgwick_get_quaternion(&madgwick_filter, 
                           &quat_data.q0, &quat_data.q1, 
                           &quat_data.q2, &quat_data.q3);
    
    madgwick_get_euler(&madgwick_filter, 
                      &quat_data.roll, &quat_data.pitch, &quat_data.yaw);
    
    // Ensure angles are in expected ranges
    // Roll and Pitch: ±180°, Yaw: 0-360° (already handled in madgwick_get_euler)
}

/**
 * @brief State Machine Implementation for IMU System
 */
static void StateMachine_Process(void) {
    uint32_t current_time = HAL_GetTick();
    static uint32_t sensor_read_errors = 0;

    switch (current_state) {
        case STATE_INIT:
            // Initialization complete, move to sensor reading
            current_state = STATE_READ_SENSORS;
            last_sensor_update = current_time;
            last_display_update = current_time;
            break;

        case STATE_READ_SENSORS:
            // Read sensors at 100Hz (every 10ms)
            if (current_time - last_sensor_update >= 10) {
                last_sensor_update = current_time;

                // Read MPU9250 and AK09911
                HAL_StatusTypeDef mpu_status = MPU9250_ReadAll(&hi2c3, &mpu_data);
                HAL_StatusTypeDef mag_status = AK09911_Read(&ak_device, &ak_data);

                if (mpu_status == HAL_OK) {
                    sensor_read_errors = 0; // Reset error counter on success
                    current_state = STATE_PROCESS_DATA;
                } else {
                    sensor_read_errors++;
                    if (sensor_read_errors > 10) { // Too many consecutive errors
                        current_state = STATE_ERROR;
                        sensor_error_count++;
                    }
                }

                // Store magnetometer data even if read fails (keep last known values)
                if (mag_status == HAL_OK) {
                    sensor_data.mx = (int32_t)(ak_data.x_uT * 1000.0f);
                    sensor_data.my = (int32_t)(ak_data.y_uT * 1000.0f);
                    sensor_data.mz = (int32_t)(ak_data.z_uT * 1000.0f);
                    sensor_data.heading = ak_data.heading_deg;
                }
            }
            break;

        case STATE_PROCESS_DATA:
            // Process IMU data and calculate quaternion
            if (mpu_data.accel_x != 0 || mpu_data.accel_y != 0 || mpu_data.accel_z != 0) {
                // Convert to display format
                sensor_data.ax = (int32_t)(mpu_data.accel_x * 1000.0f);
                sensor_data.ay = (int32_t)(mpu_data.accel_y * 1000.0f);
                sensor_data.az = (int32_t)(mpu_data.accel_z * 1000.0f);
                sensor_data.gx = (int32_t)(mpu_data.gyro_x * 1000.0f);
                sensor_data.gy = (int32_t)(mpu_data.gyro_y * 1000.0f);
                sensor_data.gz = (int32_t)(mpu_data.gyro_z * 1000.0f);
                sensor_data.temp = (int32_t)(mpu_data.temp * 1000.0f);

                // Update Madgwick filter (no need for dt as it's handled internally)
                Update_Quaternion_Madgwick(mpu_data.accel_x, mpu_data.accel_y, mpu_data.accel_z,
                                          mpu_data.gyro_x * 0.0174533f, mpu_data.gyro_y * 0.0174533f, mpu_data.gyro_z * 0.0174533f,
                                          ak_data.x_uT, ak_data.y_uT, ak_data.z_uT);
            }
            current_state = STATE_UPDATE_DISPLAY;
            break;

        case STATE_UPDATE_DISPLAY:
            // Update display at 50Hz (every 20ms) to reduce SPI load
            if (current_time - last_display_update >= 20) {
                last_display_update = current_time;
                FD_Update_Display_Data(&sensor_data, &quat_data);
            }
            current_state = STATE_IDLE;
            break;

        case STATE_IDLE:
            // Brief idle state before next sensor read
            current_state = STATE_READ_SENSORS;
            break;

        case STATE_ERROR:
            // Handle sensor errors
            Handle_Sensor_Errors();
            // Try to recover after 1 second
            if (current_time % 1000 < 10) {
                current_state = STATE_READ_SENSORS;
                sensor_read_errors = 0;
            }
            break;

        default:
            current_state = STATE_INIT;
            break;
    }
}

/**
 * @brief Handle sensor errors and attempt recovery
 */
static void Handle_Sensor_Errors(void) {
    static uint32_t last_error_time = 0;
    uint32_t current_time = HAL_GetTick();

    // Log error every second to avoid spam
    if (current_time - last_error_time > 1000) {
        last_error_time = current_time;

        // Try to reinitialize sensors
        if (MPU9250_Init(&hi2c3) == HAL_OK) {
            // MPU9250 recovery successful
        }

        if (AK09911_Init(&ak_device, &hi2c1, AK09911_ADDR) == HAL_OK) {
            AK09911_SetMode(&ak_device, AK_MODE_CONT_100);
            // AK09911 recovery successful
        }
    }
}

/* NOTE: I2C initialization functions will be generated by STM32CubeIDE */

/**
 * @brief SPI DMA transfer complete callback
 */
void HAL_SPI_TxCpltCallback(SPI_HandleTypeDef* hspi) {
    if(hspi->Instance == SPI1) {
        fd_spi_busy = 0; // Signal that SPI is ready for next transfer
    }
}

/**
 * @brief UART callbacks for RS485 communication
 */
// Duplicate callback functions removed - using original implementations above

/* USER CODE END 0 */

/**
  * @brief  The application entry point.
  * @retval int
  */
int main(void)
{

  /* USER CODE BEGIN 1 */

  /* USER CODE END 1 */

  /* MCU Configuration--------------------------------------------------------*/

  /* Reset of all peripherals, Initializes the Flash interface and the Systick. */
  HAL_Init();

  /* USER CODE BEGIN Init */

  /* USER CODE END Init */

  /* Configure the system clock */
  SystemClock_Config();

  /* USER CODE BEGIN SysInit */

  /* USER CODE END SysInit */

  /* Initialize all configured peripherals */
  MX_GPIO_Init();
  MX_DMA_Init();
  MX_SPI1_Init();
  MX_I2C1_Init();
  MX_I2C3_Init();
  MX_TIM2_Init();
  MX_TIM3_Init();
  MX_USART1_UART_Init();
  /* USER CODE BEGIN 2 */
  
  // Initialize display and FastDigits library
  Init_Display();
  
  // Initialize sensors (MPU9250 + AK09911 + Madgwick filter)
  Init_Sensors();
  
  // Initialize communication protocols (WitMotion + Modbus RTU)
  Init_Communications();
  
  // Start system timers for scheduler
  HAL_TIM_Base_Start_IT(&htim2); // 100 Hz sensor + communication
  HAL_TIM_Base_Start_IT(&htim3); // 25-50 Hz UI
  
  // Display static labels
  HAL_Delay(100);
  FD_Draw_Static_Labels();
  HAL_Delay(200);
  
  // System initialization complete - ready for real-time operation
  HAL_Delay(500);

  /* USER CODE END 2 */

  /* Infinite loop */
  /* USER CODE BEGIN WHILE */
  while (1)
  {
    /* USER CODE END WHILE */

    /* USER CODE BEGIN 3 */
    //=========================================================================
    // HIGH-SPEED SENSOR AND COMMUNICATION PROCESSING (100-200 Hz)
    //=========================================================================
    if (flag_sense) {
      flag_sense = false;
      
      // Read sensors and update filter
      SENSE_ReadAll();       // Read MPU9250 + AK09911
      FILTER_Update();       // Update Madgwick AHRS filter
      Process_Sensor_Data(); // Update snapshot for protocols
    }
    
    //=========================================================================
    // COMMUNICATION PROTOCOL PROCESSING (100-200 Hz)
    //=========================================================================  
    if (flag_comm) {
      flag_comm = false;
      Process_Communications(); // Handle WitMotion + Modbus protocols
    }
    
    //=========================================================================
    // USER INTERFACE UPDATE (25-50 Hz)
    //=========================================================================
    if (flag_ui) {
      flag_ui = false;
      UI_PushDirtyRects();   // Update display (non-blocking)
    }
    
    //=========================================================================
    // BACKGROUND PROCESSING
    //=========================================================================
    
    // Legacy state machine for display compatibility (minimal processing)
    StateMachine_Process();
  }
  /* USER CODE END 3 */
}

/**
  * @brief System Clock Configuration
  * @retval None
  */
void SystemClock_Config(void)
{
  RCC_OscInitTypeDef RCC_OscInitStruct = {0};
  RCC_ClkInitTypeDef RCC_ClkInitStruct = {0};

  /** Configure the main internal regulator output voltage
  */
  __HAL_RCC_PWR_CLK_ENABLE();
  __HAL_PWR_VOLTAGESCALING_CONFIG(PWR_REGULATOR_VOLTAGE_SCALE1);

  /** Initializes the RCC Oscillators according to the specified parameters
  * in the RCC_OscInitTypeDef structure.
  */
  RCC_OscInitStruct.OscillatorType = RCC_OSCILLATORTYPE_HSE;
  RCC_OscInitStruct.HSEState = RCC_HSE_ON;
  RCC_OscInitStruct.PLL.PLLState = RCC_PLL_ON;
  RCC_OscInitStruct.PLL.PLLSource = RCC_PLLSOURCE_HSE;
  RCC_OscInitStruct.PLL.PLLM = 12;
  RCC_OscInitStruct.PLL.PLLN = 96;
  RCC_OscInitStruct.PLL.PLLP = RCC_PLLP_DIV2;
  RCC_OscInitStruct.PLL.PLLQ = 4;
  if (HAL_RCC_OscConfig(&RCC_OscInitStruct) != HAL_OK)
  {
    Error_Handler();
  }

  /** Initializes the CPU, AHB and APB buses clocks
  */
  RCC_ClkInitStruct.ClockType = RCC_CLOCKTYPE_HCLK|RCC_CLOCKTYPE_SYSCLK
                              |RCC_CLOCKTYPE_PCLK1|RCC_CLOCKTYPE_PCLK2;
  RCC_ClkInitStruct.SYSCLKSource = RCC_SYSCLKSOURCE_PLLCLK;
  RCC_ClkInitStruct.AHBCLKDivider = RCC_SYSCLK_DIV1;
  RCC_ClkInitStruct.APB1CLKDivider = RCC_HCLK_DIV2;
  RCC_ClkInitStruct.APB2CLKDivider = RCC_HCLK_DIV1;

  if (HAL_RCC_ClockConfig(&RCC_ClkInitStruct, FLASH_LATENCY_3) != HAL_OK)
  {
    Error_Handler();
  }
}

/**
  * @brief I2C1 Initialization Function
  * @param None
  * @retval None
  */
static void MX_I2C1_Init(void)
{

  /* USER CODE BEGIN I2C1_Init 0 */

  /* USER CODE END I2C1_Init 0 */

  /* USER CODE BEGIN I2C1_Init 1 */

  /* USER CODE END I2C1_Init 1 */
  hi2c1.Instance = I2C1;
  hi2c1.Init.ClockSpeed = 100000;
  hi2c1.Init.DutyCycle = I2C_DUTYCYCLE_2;
  hi2c1.Init.OwnAddress1 = 0;
  hi2c1.Init.AddressingMode = I2C_ADDRESSINGMODE_7BIT;
  hi2c1.Init.DualAddressMode = I2C_DUALADDRESS_DISABLE;
  hi2c1.Init.OwnAddress2 = 0;
  hi2c1.Init.GeneralCallMode = I2C_GENERALCALL_DISABLE;
  hi2c1.Init.NoStretchMode = I2C_NOSTRETCH_DISABLE;
  if (HAL_I2C_Init(&hi2c1) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN I2C1_Init 2 */

  /* USER CODE END I2C1_Init 2 */

}

/**
  * @brief I2C3 Initialization Function
  * @param None
  * @retval None
  */
static void MX_I2C3_Init(void)
{

  /* USER CODE BEGIN I2C3_Init 0 */

  /* USER CODE END I2C3_Init 0 */

  /* USER CODE BEGIN I2C3_Init 1 */

  /* USER CODE END I2C3_Init 1 */
  hi2c3.Instance = I2C3;
  hi2c3.Init.ClockSpeed = 100000;
  hi2c3.Init.DutyCycle = I2C_DUTYCYCLE_2;
  hi2c3.Init.OwnAddress1 = 0;
  hi2c3.Init.AddressingMode = I2C_ADDRESSINGMODE_7BIT;
  hi2c3.Init.DualAddressMode = I2C_DUALADDRESS_DISABLE;
  hi2c3.Init.OwnAddress2 = 0;
  hi2c3.Init.GeneralCallMode = I2C_GENERALCALL_DISABLE;
  hi2c3.Init.NoStretchMode = I2C_NOSTRETCH_DISABLE;
  if (HAL_I2C_Init(&hi2c3) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN I2C3_Init 2 */

  /* USER CODE END I2C3_Init 2 */

}

/**
  * @brief SPI1 Initialization Function
  * @param None
  * @retval None
  */
static void MX_SPI1_Init(void)
{

  /* USER CODE BEGIN SPI1_Init 0 */

  /* USER CODE END SPI1_Init 0 */

  /* USER CODE BEGIN SPI1_Init 1 */

  /* USER CODE END SPI1_Init 1 */
  /* SPI1 parameter configuration*/
  hspi1.Instance = SPI1;
  hspi1.Init.Mode = SPI_MODE_MASTER;
  hspi1.Init.Direction = SPI_DIRECTION_2LINES;
  hspi1.Init.DataSize = SPI_DATASIZE_8BIT;
  hspi1.Init.CLKPolarity = SPI_POLARITY_LOW;
  hspi1.Init.CLKPhase = SPI_PHASE_1EDGE;
  hspi1.Init.NSS = SPI_NSS_SOFT;
  hspi1.Init.BaudRatePrescaler = SPI_BAUDRATEPRESCALER_2;
  hspi1.Init.FirstBit = SPI_FIRSTBIT_MSB;
  hspi1.Init.TIMode = SPI_TIMODE_DISABLE;
  hspi1.Init.CRCCalculation = SPI_CRCCALCULATION_DISABLE;
  hspi1.Init.CRCPolynomial = 10;
  if (HAL_SPI_Init(&hspi1) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN SPI1_Init 2 */

  /* USER CODE END SPI1_Init 2 */

}

/**
  * @brief TIM2 Initialization Function
  * @param None
  * @retval None
  */
static void MX_TIM2_Init(void)
{

  /* USER CODE BEGIN TIM2_Init 0 */

  /* USER CODE END TIM2_Init 0 */

  TIM_ClockConfigTypeDef sClockSourceConfig = {0};
  TIM_MasterConfigTypeDef sMasterConfig = {0};

  /* USER CODE BEGIN TIM2_Init 1 */

  /* USER CODE END TIM2_Init 1 */
  htim2.Instance = TIM2;
  htim2.Init.Prescaler = 999;
  htim2.Init.CounterMode = TIM_COUNTERMODE_UP;
  htim2.Init.Period = 499;
  htim2.Init.ClockDivision = TIM_CLOCKDIVISION_DIV1;
  htim2.Init.AutoReloadPreload = TIM_AUTORELOAD_PRELOAD_DISABLE;
  if (HAL_TIM_Base_Init(&htim2) != HAL_OK)
  {
    Error_Handler();
  }
  sClockSourceConfig.ClockSource = TIM_CLOCKSOURCE_INTERNAL;
  if (HAL_TIM_ConfigClockSource(&htim2, &sClockSourceConfig) != HAL_OK)
  {
    Error_Handler();
  }
  sMasterConfig.MasterOutputTrigger = TIM_TRGO_RESET;
  sMasterConfig.MasterSlaveMode = TIM_MASTERSLAVEMODE_DISABLE;
  if (HAL_TIMEx_MasterConfigSynchronization(&htim2, &sMasterConfig) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN TIM2_Init 2 */

  /* USER CODE END TIM2_Init 2 */

}

/**
  * @brief TIM3 Initialization Function
  * @param None
  * @retval None
  */
static void MX_TIM3_Init(void)
{

  /* USER CODE BEGIN TIM3_Init 0 */

  /* USER CODE END TIM3_Init 0 */

  TIM_ClockConfigTypeDef sClockSourceConfig = {0};
  TIM_MasterConfigTypeDef sMasterConfig = {0};

  /* USER CODE BEGIN TIM3_Init 1 */

  /* USER CODE END TIM3_Init 1 */
  htim3.Instance = TIM3;
  htim3.Init.Prescaler = 1999;
  htim3.Init.CounterMode = TIM_COUNTERMODE_UP;
  htim3.Init.Period = 999;
  htim3.Init.ClockDivision = TIM_CLOCKDIVISION_DIV1;
  htim3.Init.AutoReloadPreload = TIM_AUTORELOAD_PRELOAD_DISABLE;
  if (HAL_TIM_Base_Init(&htim3) != HAL_OK)
  {
    Error_Handler();
  }
  sClockSourceConfig.ClockSource = TIM_CLOCKSOURCE_INTERNAL;
  if (HAL_TIM_ConfigClockSource(&htim3, &sClockSourceConfig) != HAL_OK)
  {
    Error_Handler();
  }
  sMasterConfig.MasterOutputTrigger = TIM_TRGO_RESET;
  sMasterConfig.MasterSlaveMode = TIM_MASTERSLAVEMODE_DISABLE;
  if (HAL_TIMEx_MasterConfigSynchronization(&htim3, &sMasterConfig) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN TIM3_Init 2 */

  /* USER CODE END TIM3_Init 2 */

}

/**
  * @brief USART1 Initialization Function
  * @param None
  * @retval None
  */
static void MX_USART1_UART_Init(void)
{

  /* USER CODE BEGIN USART1_Init 0 */

  /* USER CODE END USART1_Init 0 */

  /* USER CODE BEGIN USART1_Init 1 */

  /* USER CODE END USART1_Init 1 */
  huart1.Instance = USART1;
  huart1.Init.BaudRate = 9600;
  huart1.Init.WordLength = UART_WORDLENGTH_9B;
  huart1.Init.StopBits = UART_STOPBITS_1;
  huart1.Init.Parity = UART_PARITY_EVEN;
  huart1.Init.Mode = UART_MODE_TX_RX;
  huart1.Init.HwFlowCtl = UART_HWCONTROL_NONE;
  huart1.Init.OverSampling = UART_OVERSAMPLING_16;
  if (HAL_UART_Init(&huart1) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN USART1_Init 2 */

  /* USER CODE END USART1_Init 2 */

}

/**
  * @brief USART6 Initialization Function
  * @param None
  * @retval None
  */
// MX_USART6_UART_Init function removed (no longer using UART6)

/**
  * Enable DMA controller clock
  */
static void MX_DMA_Init(void)
{

  /* DMA controller clock enable */
  __HAL_RCC_DMA2_CLK_ENABLE();
  __HAL_RCC_DMA1_CLK_ENABLE();

  /* DMA interrupt init */
  /* DMA1_Stream0_IRQn interrupt configuration */
  HAL_NVIC_SetPriority(DMA1_Stream0_IRQn, 0, 0);
  HAL_NVIC_EnableIRQ(DMA1_Stream0_IRQn);
  /* DMA1_Stream1_IRQn interrupt configuration */
  HAL_NVIC_SetPriority(DMA1_Stream1_IRQn, 0, 0);
  HAL_NVIC_EnableIRQ(DMA1_Stream1_IRQn);
  /* DMA2_Stream1_IRQn interrupt configuration */
  HAL_NVIC_SetPriority(DMA2_Stream1_IRQn, 0, 0);
  HAL_NVIC_EnableIRQ(DMA2_Stream1_IRQn);
  /* DMA2_Stream2_IRQn interrupt configuration */
  HAL_NVIC_SetPriority(DMA2_Stream2_IRQn, 0, 0);
  HAL_NVIC_EnableIRQ(DMA2_Stream2_IRQn);
  /* DMA2_Stream5_IRQn interrupt configuration */
  HAL_NVIC_SetPriority(DMA2_Stream5_IRQn, 0, 0);
  HAL_NVIC_EnableIRQ(DMA2_Stream5_IRQn);
  /* DMA2_Stream6_IRQn interrupt configuration */
  HAL_NVIC_SetPriority(DMA2_Stream6_IRQn, 0, 0);
  HAL_NVIC_EnableIRQ(DMA2_Stream6_IRQn);
  /* DMA2_Stream7_IRQn interrupt configuration */
  HAL_NVIC_SetPriority(DMA2_Stream7_IRQn, 0, 0);
  HAL_NVIC_EnableIRQ(DMA2_Stream7_IRQn);

}

/**
  * @brief GPIO Initialization Function
  * @param None
  * @retval None
  */
static void MX_GPIO_Init(void)
{
  GPIO_InitTypeDef GPIO_InitStruct = {0};
  /* USER CODE BEGIN MX_GPIO_Init_1 */

  /* USER CODE END MX_GPIO_Init_1 */

  /* GPIO Ports Clock Enable */
  __HAL_RCC_GPIOH_CLK_ENABLE();
  __HAL_RCC_GPIOA_CLK_ENABLE();
  __HAL_RCC_GPIOB_CLK_ENABLE();

  /*Configure GPIO pin Output Level */
  HAL_GPIO_WritePin(GPIOA, CS_Pin|RS485_DE_RE_Pin, GPIO_PIN_RESET);

  /*Configure GPIO pin Output Level */
  HAL_GPIO_WritePin(GPIOB, DC_Pin|RST_Pin, GPIO_PIN_RESET);

  /*Configure GPIO pin : CS_Pin */
  GPIO_InitStruct.Pin = CS_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_VERY_HIGH;
  HAL_GPIO_Init(CS_GPIO_Port, &GPIO_InitStruct);

  /*Configure GPIO pins : DC_Pin RST_Pin */
  GPIO_InitStruct.Pin = DC_Pin|RST_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_VERY_HIGH;
  HAL_GPIO_Init(GPIOB, &GPIO_InitStruct);

  /*Configure GPIO pin : RS485_DE_RE_Pin */
  GPIO_InitStruct.Pin = RS485_DE_RE_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_HIGH;
  HAL_GPIO_Init(RS485_DE_RE_GPIO_Port, &GPIO_InitStruct);

  /* USER CODE BEGIN MX_GPIO_Init_2 */

  /* USER CODE END MX_GPIO_Init_2 */
}

/* USER CODE BEGIN 4 */

/* USER CODE END 4 */

// Scheduler functions implementation
static void SENSE_ReadAll(void) {
    // Read MPU9250 via I2C3 (accelerometer + gyroscope)
    if (MPU9250_ReadAll(&hi2c3, &mpu_data) == HAL_OK) {
        // Read AK09911 via I2C1 (magnetometer)
        AK09911_Read(&ak_device, &ak_data);
    }
}

static void FILTER_Update(void) {
    // Convert sensor data to appropriate units
    float ax_g = mpu_data.accel_x;
    float ay_g = mpu_data.accel_y; 
    float az_g = mpu_data.accel_z;
    
    float gx_rads = mpu_data.gyro_x * (M_PI / 180.0f); // deg/s to rad/s
    float gy_rads = mpu_data.gyro_y * (M_PI / 180.0f);
    float gz_rads = mpu_data.gyro_z * (M_PI / 180.0f);
    
    float mx_ut = ak_data.x_uT;
    float my_ut = ak_data.y_uT;
    float mz_ut = ak_data.z_uT;
    
    // Update Madgwick filter (requires rad/s for gyro)
    Update_Quaternion_Madgwick(ax_g, ay_g, az_g, gx_rads, gy_rads, gz_rads, mx_ut, my_ut, mz_ut);
    
    // Data will be updated via snapshot system and Update_Display_Data function
}

static void UI_PushDirtyRects(void) {
    // TODO: Implement ST7735 dirty rectangle system with DMA
    // For now, use legacy display update
    static uint32_t last_display_update = 0;
    uint32_t current_time = HAL_GetTick();
    
    if (current_time - last_display_update >= 40) { // ~25 Hz
        last_display_update = current_time;
        FD_Update_Display_Data(&sensor_data, &quat_data);
    }
}

/**
  * @brief  This function is executed in case of error occurrence.
  * @retval None
  */
void Error_Handler(void)
{
  /* USER CODE BEGIN Error_Handler_Debug */
  /* User can add his own implementation to report the HAL error return state */
  __disable_irq();
  while (1)
  {
  }
  /* USER CODE END Error_Handler_Debug */
}
#ifdef USE_FULL_ASSERT
/**
  * @brief  Reports the name of the source file and the source line number
  *         where the assert_param error has occurred.
  * @param  file: pointer to the source file name
  * @param  line: assert_param error line source number
  * @retval None
  */
void assert_failed(uint8_t *file, uint32_t line)
{
  /* USER CODE BEGIN 6 */
  /* User can add his own implementation to report the file name and line number,
     ex: printf("Wrong parameters value: file %s on line %d\r\n", file, line) */
  /* USER CODE END 6 */
}
#endif /* USE_FULL_ASSERT */
