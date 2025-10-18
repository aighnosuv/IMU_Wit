################################################################################
# Automatically-generated file. Do not edit!
# Toolchain: GNU Tools for STM32 (13.3.rel1)
################################################################################

# Add inputs and outputs from these tool invocations to the build variables 
C_SRCS += \
../Core/Src/ak09911.c \
../Core/Src/comms_modbus.c \
../Core/Src/crc16.c \
../Core/Src/crc16_modbus.c \
../Core/Src/dwt_time.c \
../Core/Src/ekf_ahrs.c \
../Core/Src/fastdigits.c \
../Core/Src/filter_q15.c \
../Core/Src/font_data.c \
../Core/Src/madgwick.c \
../Core/Src/main.c \
../Core/Src/modbus_map.c \
../Core/Src/modbus_slave.c \
../Core/Src/mpu9250.c \
../Core/Src/pipeline.c \
../Core/Src/rs485.c \
../Core/Src/snapshot.c \
../Core/Src/stm32f4xx_hal_msp.c \
../Core/Src/stm32f4xx_it.c \
../Core/Src/syscalls.c \
../Core/Src/sysmem.c \
../Core/Src/system_stm32f4xx.c \
../Core/Src/ui.c \
../Core/Src/wit_protocol.c \
../Core/Src/wm_proto.c 

OBJS += \
./Core/Src/ak09911.o \
./Core/Src/comms_modbus.o \
./Core/Src/crc16.o \
./Core/Src/crc16_modbus.o \
./Core/Src/dwt_time.o \
./Core/Src/ekf_ahrs.o \
./Core/Src/fastdigits.o \
./Core/Src/filter_q15.o \
./Core/Src/font_data.o \
./Core/Src/madgwick.o \
./Core/Src/main.o \
./Core/Src/modbus_map.o \
./Core/Src/modbus_slave.o \
./Core/Src/mpu9250.o \
./Core/Src/pipeline.o \
./Core/Src/rs485.o \
./Core/Src/snapshot.o \
./Core/Src/stm32f4xx_hal_msp.o \
./Core/Src/stm32f4xx_it.o \
./Core/Src/syscalls.o \
./Core/Src/sysmem.o \
./Core/Src/system_stm32f4xx.o \
./Core/Src/ui.o \
./Core/Src/wit_protocol.o \
./Core/Src/wm_proto.o 

C_DEPS += \
./Core/Src/ak09911.d \
./Core/Src/comms_modbus.d \
./Core/Src/crc16.d \
./Core/Src/crc16_modbus.d \
./Core/Src/dwt_time.d \
./Core/Src/ekf_ahrs.d \
./Core/Src/fastdigits.d \
./Core/Src/filter_q15.d \
./Core/Src/font_data.d \
./Core/Src/madgwick.d \
./Core/Src/main.d \
./Core/Src/modbus_map.d \
./Core/Src/modbus_slave.d \
./Core/Src/mpu9250.d \
./Core/Src/pipeline.d \
./Core/Src/rs485.d \
./Core/Src/snapshot.d \
./Core/Src/stm32f4xx_hal_msp.d \
./Core/Src/stm32f4xx_it.d \
./Core/Src/syscalls.d \
./Core/Src/sysmem.d \
./Core/Src/system_stm32f4xx.d \
./Core/Src/ui.d \
./Core/Src/wit_protocol.d \
./Core/Src/wm_proto.d 


# Each subdirectory must supply rules for building sources it contributes
Core/Src/%.o Core/Src/%.su Core/Src/%.cyclo: ../Core/Src/%.c Core/Src/subdir.mk
	arm-none-eabi-gcc "$<" -mcpu=cortex-m4 -std=gnu11 -g3 -DDEBUG -DUSE_HAL_DRIVER -DSTM32F411xE -c -I../Core/Inc -I../Drivers/STM32F4xx_HAL_Driver/Inc -I../Drivers/STM32F4xx_HAL_Driver/Inc/Legacy -I../Drivers/CMSIS/Device/ST/STM32F4xx/Include -I../Drivers/CMSIS/Include -O0 -ffunction-sections -fdata-sections -Wall -fstack-usage -fcyclomatic-complexity -MMD -MP -MF"$(@:%.o=%.d)" -MT"$@" --specs=nano.specs -mfpu=fpv4-sp-d16 -mfloat-abi=hard -mthumb -o "$@"

clean: clean-Core-2f-Src

clean-Core-2f-Src:
	-$(RM) ./Core/Src/ak09911.cyclo ./Core/Src/ak09911.d ./Core/Src/ak09911.o ./Core/Src/ak09911.su ./Core/Src/comms_modbus.cyclo ./Core/Src/comms_modbus.d ./Core/Src/comms_modbus.o ./Core/Src/comms_modbus.su ./Core/Src/crc16.cyclo ./Core/Src/crc16.d ./Core/Src/crc16.o ./Core/Src/crc16.su ./Core/Src/crc16_modbus.cyclo ./Core/Src/crc16_modbus.d ./Core/Src/crc16_modbus.o ./Core/Src/crc16_modbus.su ./Core/Src/dwt_time.cyclo ./Core/Src/dwt_time.d ./Core/Src/dwt_time.o ./Core/Src/dwt_time.su ./Core/Src/ekf_ahrs.cyclo ./Core/Src/ekf_ahrs.d ./Core/Src/ekf_ahrs.o ./Core/Src/ekf_ahrs.su ./Core/Src/fastdigits.cyclo ./Core/Src/fastdigits.d ./Core/Src/fastdigits.o ./Core/Src/fastdigits.su ./Core/Src/filter_q15.cyclo ./Core/Src/filter_q15.d ./Core/Src/filter_q15.o ./Core/Src/filter_q15.su ./Core/Src/font_data.cyclo ./Core/Src/font_data.d ./Core/Src/font_data.o ./Core/Src/font_data.su ./Core/Src/madgwick.cyclo ./Core/Src/madgwick.d ./Core/Src/madgwick.o ./Core/Src/madgwick.su ./Core/Src/main.cyclo ./Core/Src/main.d ./Core/Src/main.o ./Core/Src/main.su ./Core/Src/modbus_map.cyclo ./Core/Src/modbus_map.d ./Core/Src/modbus_map.o ./Core/Src/modbus_map.su ./Core/Src/modbus_slave.cyclo ./Core/Src/modbus_slave.d ./Core/Src/modbus_slave.o ./Core/Src/modbus_slave.su ./Core/Src/mpu9250.cyclo ./Core/Src/mpu9250.d ./Core/Src/mpu9250.o ./Core/Src/mpu9250.su ./Core/Src/pipeline.cyclo ./Core/Src/pipeline.d ./Core/Src/pipeline.o ./Core/Src/pipeline.su ./Core/Src/rs485.cyclo ./Core/Src/rs485.d ./Core/Src/rs485.o ./Core/Src/rs485.su ./Core/Src/snapshot.cyclo ./Core/Src/snapshot.d ./Core/Src/snapshot.o ./Core/Src/snapshot.su ./Core/Src/stm32f4xx_hal_msp.cyclo ./Core/Src/stm32f4xx_hal_msp.d ./Core/Src/stm32f4xx_hal_msp.o ./Core/Src/stm32f4xx_hal_msp.su ./Core/Src/stm32f4xx_it.cyclo ./Core/Src/stm32f4xx_it.d ./Core/Src/stm32f4xx_it.o ./Core/Src/stm32f4xx_it.su ./Core/Src/syscalls.cyclo ./Core/Src/syscalls.d ./Core/Src/syscalls.o ./Core/Src/syscalls.su ./Core/Src/sysmem.cyclo ./Core/Src/sysmem.d ./Core/Src/sysmem.o ./Core/Src/sysmem.su ./Core/Src/system_stm32f4xx.cyclo ./Core/Src/system_stm32f4xx.d ./Core/Src/system_stm32f4xx.o ./Core/Src/system_stm32f4xx.su ./Core/Src/ui.cyclo ./Core/Src/ui.d ./Core/Src/ui.o ./Core/Src/ui.su ./Core/Src/wit_protocol.cyclo ./Core/Src/wit_protocol.d ./Core/Src/wit_protocol.o ./Core/Src/wit_protocol.su ./Core/Src/wm_proto.cyclo ./Core/Src/wm_proto.d ./Core/Src/wm_proto.o ./Core/Src/wm_proto.su

.PHONY: clean-Core-2f-Src

