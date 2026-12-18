################################################################################
# Automatically-generated file. Do not edit!
# Toolchain: GNU Tools for STM32 (13.3.rel1)
################################################################################

# Add inputs and outputs from these tool invocations to the build variables 
C_SRCS += \
../Drivers/BSP/Components/lis2mdl/lis2mdl.c \
../Drivers/BSP/Components/lis2mdl/lis2mdl_reg.c 

C_DEPS += \
./Drivers/BSP/Components/lis2mdl/lis2mdl.d \
./Drivers/BSP/Components/lis2mdl/lis2mdl_reg.d 

OBJS += \
./Drivers/BSP/Components/lis2mdl/lis2mdl.o \
./Drivers/BSP/Components/lis2mdl/lis2mdl_reg.o 


# Each subdirectory must supply rules for building sources it contributes
Drivers/BSP/Components/lis2mdl/%.o Drivers/BSP/Components/lis2mdl/%.su Drivers/BSP/Components/lis2mdl/%.cyclo: ../Drivers/BSP/Components/lis2mdl/%.c Drivers/BSP/Components/lis2mdl/subdir.mk
	arm-none-eabi-gcc "$<" -mcpu=cortex-m7 -std=gnu11 -g3 -DDEBUG -DUSE_PWR_LDO_SUPPLY -DUSE_HAL_DRIVER -DSTM32H723xx -c -I../Core/Inc -I"D:/ROJECTS/ACC/ADCS00/ADCSBoard/ADCSBoard_v0_12_08_2026/ADCSBoard_v0/Drivers/BSP/Components/lis2mdl" -I../Drivers/STM32H7xx_HAL_Driver/Inc -I../Drivers/STM32H7xx_HAL_Driver/Inc/Legacy -I../Drivers/CMSIS/Device/ST/STM32H7xx/Include -I../Drivers/CMSIS/Include -O0 -ffunction-sections -fdata-sections -Wall -fstack-usage -fcyclomatic-complexity -MMD -MP -MF"$(@:%.o=%.d)" -MT"$@" --specs=nano.specs -mfpu=fpv5-d16 -mfloat-abi=hard -mthumb -o "$@"

clean: clean-Drivers-2f-BSP-2f-Components-2f-lis2mdl

clean-Drivers-2f-BSP-2f-Components-2f-lis2mdl:
	-$(RM) ./Drivers/BSP/Components/lis2mdl/lis2mdl.cyclo ./Drivers/BSP/Components/lis2mdl/lis2mdl.d ./Drivers/BSP/Components/lis2mdl/lis2mdl.o ./Drivers/BSP/Components/lis2mdl/lis2mdl.su ./Drivers/BSP/Components/lis2mdl/lis2mdl_reg.cyclo ./Drivers/BSP/Components/lis2mdl/lis2mdl_reg.d ./Drivers/BSP/Components/lis2mdl/lis2mdl_reg.o ./Drivers/BSP/Components/lis2mdl/lis2mdl_reg.su

.PHONY: clean-Drivers-2f-BSP-2f-Components-2f-lis2mdl

