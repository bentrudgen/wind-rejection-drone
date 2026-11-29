18:14:50 **** Incremental Build of configuration Debug for project CompanionBoard ****
make -j20 all 
arm-none-eabi-gcc "../Core/Src/main.c" -mcpu=cortex-m4 -std=gnu11 -g3 -DDEBUG -DUSE_HAL_DRIVER -DSTM32F411xE -c -I../Core/Inc -I../Drivers/STM32F4xx_HAL_Driver/Inc -I../Drivers/STM32F4xx_HAL_Driver/Inc/Legacy -I../Drivers/CMSIS/Device/ST/STM32F4xx/Include -I../Drivers/CMSIS/Include -I../FATFS/Target -I../FATFS/App -I../Middlewares/Third_Party/FatFs/src -O0 -ffunction-sections -fdata-sections -Wall -fstack-usage -fcyclomatic-complexity -MMD -MP -MF"Core/Src/main.d" -MT"Core/Src/main.o" --specs=nano.specs -mfpu=fpv4-sp-d16 -mfloat-abi=hard -mthumb -o "Core/Src/main.o"
arm-none-eabi-gcc "../Core/Src/sd_logger.c" -mcpu=cortex-m4 -std=gnu11 -g3 -DDEBUG -DUSE_HAL_DRIVER -DSTM32F411xE -c -I../Core/Inc -I../Drivers/STM32F4xx_HAL_Driver/Inc -I../Drivers/STM32F4xx_HAL_Driver/Inc/Legacy -I../Drivers/CMSIS/Device/ST/STM32F4xx/Include -I../Drivers/CMSIS/Include -I../FATFS/Target -I../FATFS/App -I../Middlewares/Third_Party/FatFs/src -O0 -ffunction-sections -fdata-sections -Wall -fstack-usage -fcyclomatic-complexity -MMD -MP -MF"Core/Src/sd_logger.d" -MT"Core/Src/sd_logger.o" --specs=nano.specs -mfpu=fpv4-sp-d16 -mfloat-abi=hard -mthumb -o "Core/Src/sd_logger.o"
../Core/Src/main.c:727:26: warning: 'msp_get_altitude' defined but not used [-Wunused-function]
  727 | static HAL_StatusTypeDef msp_get_altitude(UART_HandleTypeDef *huart, int32_t *altCm, int16_t *varioCms)
      |                          ^~~~~~~~~~~~~~~~
arm-none-eabi-gcc -o "CompanionBoard.elf" @"objects.list"   -mcpu=cortex-m4 -T"C:\Users\trudg\Downloads\bentrudgen wind-rejection-drone main CompanionBoard\STM32F411CEUX_FLASH.ld" --specs=nosys.specs -Wl,-Map="CompanionBoard.map" -Wl,--gc-sections -static --specs=nano.specs -mfpu=fpv4-sp-d16 -mfloat-abi=hard -mthumb -Wl,--start-group -lc -lm -Wl,--end-group
Finished building target: CompanionBoard.elf
 
arm-none-eabi-size  CompanionBoard.elf 
arm-none-eabi-objdump -h -S CompanionBoard.elf  > "CompanionBoard.list"
   text	   data	    bss	    dec	    hex	filename
  42940	    128	  20280	  63348	   f774	CompanionBoard.elf
Finished building: default.size.stdout
 
Finished building: CompanionBoard.list
 

18:14:52 Build Finished. 0 errors, 1 warnings. (took 2s.106ms)

