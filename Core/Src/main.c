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
#include <math.h>
/* USER CODE END Includes */

/* Private typedef -----------------------------------------------------------*/
/* USER CODE BEGIN PTD */
// Use the structures from fastdigits library
// FD_Sensor_Data_t, FD_Power_Data_t, FD_Display_Field_t are now in fastdigits.h
/* USER CODE END PTD */

/* Private define ------------------------------------------------------------*/
/* USER CODE BEGIN PD */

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

UART_HandleTypeDef huart6;
DMA_HandleTypeDef hdma_usart6_rx;
DMA_HandleTypeDef hdma_usart6_tx;

/* USER CODE BEGIN PV */
// Real sensor data structures
static mpu9250_data_t mpu_data;
static ak09911_t ak_device;
static ak09911_data_t ak_data;

// Sensor data for display (compatible with fastdigits)
static FD_Sensor_Data_t sensor_data;
static FD_Quaternion_Data_t quat_data;

// Simple quaternion filter variables
static float q0 = 1.0f, q1 = 0.0f, q2 = 0.0f, q3 = 0.0f;
static float beta = 0.3f; // 2 * proportional gain (Madgwick filter parameter) - increased for faster response
static uint32_t quat_update_count = 0; // Debug counter

// State Machine definitions
typedef enum {
    STATE_INIT,
    STATE_READ_SENSORS,
    STATE_PROCESS_DATA,
    STATE_UPDATE_DISPLAY,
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
static void MX_USART6_UART_Init(void);
/* USER CODE BEGIN PFP */
static void Init_Display(void);
static void Init_Sensors(void);
static void Update_Sensor_Data(void);
static void Update_Quaternion(float ax, float ay, float az, float gx, float gy, float gz, float mx, float my, float mz, float dt);
static void StateMachine_Process(void);
static void Handle_Sensor_Errors(void);
static void ST7735_Init(void);
static void ST7735_WriteCommand(uint8_t cmd);
static void ST7735_WriteData(uint8_t* data, uint16_t len);
/* USER CODE END PFP */

/* Private user code ---------------------------------------------------------*/
/* USER CODE BEGIN 0 */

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
    
    // Initialize quaternion filter to reasonable starting values
    q0 = 1.0f; q1 = 0.0f; q2 = 0.0f; q3 = 0.0f;
    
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
 * @brief Simple complementary filter for attitude estimation  
 * @param ax, ay, az Accelerometer readings (g)
 * @param gx, gy, gz Gyroscope readings (rad/s)
 * @param mx, my, mz Magnetometer readings (µT) - used for yaw correction
 * @param dt Delta time (seconds)
 */
static void Update_Quaternion(float ax, float ay, float az, float gx, float gy, float gz, float mx, float my, float mz, float dt) {
    quat_update_count++; // Debug counter to verify function is called
    // Simple approach: calculate Euler angles directly from accelerometer and gyroscope
    static float roll_acc, pitch_acc, yaw_gyro = 0.0f;
    static float roll_est = 0.0f, pitch_est = 0.0f, yaw_est = 0.0f;
    
    // Calculate roll and pitch from accelerometer (when device is not accelerating)
    float accel_magnitude = sqrtf(ax * ax + ay * ay + az * az);
    
    if (accel_magnitude > 0.5f && accel_magnitude < 1.5f) { // Only use accel when close to 1g
        // Calculate roll and pitch from accelerometer
        roll_acc = atan2f(ay, sqrtf(ax * ax + az * az)) * 57.295779513f;
        pitch_acc = atan2f(-ax, sqrtf(ay * ay + az * az)) * 57.295779513f;
        
        // Complementary filter: combine gyro and accel
        roll_est = 0.98f * (roll_est + gy * dt * 57.295779513f) + 0.02f * roll_acc;
        pitch_est = 0.98f * (pitch_est + gx * dt * 57.295779513f) + 0.02f * pitch_acc;
    } else {
        // Only use gyroscope when accelerating
        roll_est += gy * dt * 57.295779513f;
        pitch_est += gx * dt * 57.295779513f;  
    }
    
    // Integrate yaw from gyroscope
    yaw_gyro += gz * dt * 57.295779513f;
    
    // Use magnetometer for yaw correction if available
    if (mx != 0.0f || my != 0.0f) {
        // Calculate magnetic heading
        float mag_yaw = atan2f(my, mx) * 57.295779513f;
        if (mag_yaw < 0) mag_yaw += 360.0f;
        
        // Simple low-pass filter for yaw correction
        yaw_est = 0.95f * yaw_gyro + 0.05f * mag_yaw;
    } else {
        yaw_est = yaw_gyro;
    }
    
    // Keep yaw in 0-360 range
    while (yaw_est > 360.0f) yaw_est -= 360.0f;
    while (yaw_est < 0.0f) yaw_est += 360.0f;
    yaw_gyro = yaw_est; // Update integrated yaw
    
    // Store Euler angles
    quat_data.roll = roll_est;
    quat_data.pitch = pitch_est;  
    quat_data.yaw = yaw_est;
    
    // Convert Euler angles back to quaternion for display
    float cr = cosf(roll_est * 0.008726646f * 0.5f);   // cos(roll/2)
    float sr = sinf(roll_est * 0.008726646f * 0.5f);   // sin(roll/2)
    float cp = cosf(pitch_est * 0.008726646f * 0.5f);  // cos(pitch/2)
    float sp = sinf(pitch_est * 0.008726646f * 0.5f);  // sin(pitch/2)
    float cy = cosf(yaw_est * 0.008726646f * 0.5f);    // cos(yaw/2)
    float sy = sinf(yaw_est * 0.008726646f * 0.5f);    // sin(yaw/2)
    
    // Quaternion multiplication (ZYX order)
    q0 = cr * cp * cy + sr * sp * sy;
    q1 = sr * cp * cy - cr * sp * sy;
    q2 = cr * sp * cy + sr * cp * sy;
    q3 = cr * cp * sy - sr * sp * cy;
    
    // Normalize quaternion
    float norm = sqrtf(q0*q0 + q1*q1 + q2*q2 + q3*q3);
    if (norm > 0.0f) {
        q0 /= norm;
        q1 /= norm;  
        q2 /= norm;
        q3 /= norm;
    }
    
    // Store quaternion data
    quat_data.q0 = q0;
    quat_data.q1 = q1;
    quat_data.q2 = q2;
    quat_data.q3 = q3;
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
                
                // Update quaternion filter
                float dt = (current_time - last_sensor_update) / 1000.0f;
                if (dt > 0.001f && dt < 0.1f) { // Reasonable dt range
                    Update_Quaternion(mpu_data.accel_x, mpu_data.accel_y, mpu_data.accel_z,
                                     mpu_data.gyro_x * 0.0174533f, mpu_data.gyro_y * 0.0174533f, mpu_data.gyro_z * 0.0174533f,
                                     ak_data.x_uT, ak_data.y_uT, ak_data.z_uT, dt);
                }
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
  MX_USART6_UART_Init();
  /* USER CODE BEGIN 2 */
  
  // Initialize display and FastDigits library
  Init_Display();
  
  // Initialize sensors
  Init_Sensors();
  
  // Display static labels
  HAL_Delay(100);
  FD_Draw_Static_Labels();
  HAL_Delay(200);

  /* USER CODE END 2 */

  /* Infinite loop */
  /* USER CODE BEGIN WHILE */
  while (1)
  {
    /* USER CODE END WHILE */

    /* USER CODE BEGIN 3 */
    // Process state machine
    StateMachine_Process();
    
    // Small delay to prevent excessive CPU usage
    HAL_Delay(1);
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
  * @brief USART6 Initialization Function
  * @param None
  * @retval None
  */
static void MX_USART6_UART_Init(void)
{

  /* USER CODE BEGIN USART6_Init 0 */

  /* USER CODE END USART6_Init 0 */

  /* USER CODE BEGIN USART6_Init 1 */

  /* USER CODE END USART6_Init 1 */
  huart6.Instance = USART6;
  huart6.Init.BaudRate = 115200;
  huart6.Init.WordLength = UART_WORDLENGTH_8B;
  huart6.Init.StopBits = UART_STOPBITS_1;
  huart6.Init.Parity = UART_PARITY_NONE;
  huart6.Init.Mode = UART_MODE_TX_RX;
  huart6.Init.HwFlowCtl = UART_HWCONTROL_NONE;
  huart6.Init.OverSampling = UART_OVERSAMPLING_16;
  if (HAL_UART_Init(&huart6) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN USART6_Init 2 */

  /* USER CODE END USART6_Init 2 */

}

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
  /* DMA2_Stream3_IRQn interrupt configuration */
  HAL_NVIC_SetPriority(DMA2_Stream3_IRQn, 0, 0);
  HAL_NVIC_EnableIRQ(DMA2_Stream3_IRQn);
  /* DMA2_Stream6_IRQn interrupt configuration */
  HAL_NVIC_SetPriority(DMA2_Stream6_IRQn, 0, 0);
  HAL_NVIC_EnableIRQ(DMA2_Stream6_IRQn);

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
