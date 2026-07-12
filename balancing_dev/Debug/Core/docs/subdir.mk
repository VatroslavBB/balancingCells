################################################################################
# Automatically-generated file. Do not edit!
# Toolchain: GNU Tools for STM32 (14.3.rel1)
################################################################################

# Add inputs and outputs from these tool invocations to the build variables 
C_SRCS += \
../Core/docs/LTC6811.c \
../Core/docs/LTC681x.c \
../Core/docs/LT_SPI.c \
../Core/docs/balancing.c \
../Core/docs/main.c 

OBJS += \
./Core/docs/LTC6811.o \
./Core/docs/LTC681x.o \
./Core/docs/LT_SPI.o \
./Core/docs/balancing.o \
./Core/docs/main.o 

C_DEPS += \
./Core/docs/LTC6811.d \
./Core/docs/LTC681x.d \
./Core/docs/LT_SPI.d \
./Core/docs/balancing.d \
./Core/docs/main.d 


# Each subdirectory must supply rules for building sources it contributes
Core/docs/%.o Core/docs/%.su Core/docs/%.cyclo: ../Core/docs/%.c Core/docs/subdir.mk
	arm-none-eabi-gcc "$<" -mcpu=cortex-m4 -std=gnu11 -g3 -DDEBUG -DUSE_HAL_DRIVER -DSTM32F446xx -c -I../Core/Inc -I../Drivers/STM32F4xx_HAL_Driver/Inc -I../Drivers/STM32F4xx_HAL_Driver/Inc/Legacy -I../Drivers/CMSIS/Device/ST/STM32F4xx/Include -I../Drivers/CMSIS/Include -O0 -ffunction-sections -fdata-sections -Wall -fstack-usage -fcyclomatic-complexity -MMD -MP -MF"$(@:%.o=%.d)" -MT"$@" --specs=nano.specs -mfpu=fpv4-sp-d16 -mfloat-abi=hard -mthumb -o "$@"

clean: clean-Core-2f-docs

clean-Core-2f-docs:
	-$(RM) ./Core/docs/LTC6811.cyclo ./Core/docs/LTC6811.d ./Core/docs/LTC6811.o ./Core/docs/LTC6811.su ./Core/docs/LTC681x.cyclo ./Core/docs/LTC681x.d ./Core/docs/LTC681x.o ./Core/docs/LTC681x.su ./Core/docs/LT_SPI.cyclo ./Core/docs/LT_SPI.d ./Core/docs/LT_SPI.o ./Core/docs/LT_SPI.su ./Core/docs/balancing.cyclo ./Core/docs/balancing.d ./Core/docs/balancing.o ./Core/docs/balancing.su ./Core/docs/main.cyclo ./Core/docs/main.d ./Core/docs/main.o ./Core/docs/main.su

.PHONY: clean-Core-2f-docs

