# Firmware setup in STM32CubeIDE

> **In this repository the result of these steps already exists:** the
> `gripper_fw` folder is the configured, buildable project. Import it with
> **File > Import > Existing Projects into Workspace**. Use this page only to
> rebuild the project from a fresh CubeMX configuration; in that case the
> files to copy in Section 4 are `gripper_fw/Core/App` and
> `gripper_fw/Drivers/VL53L4CD`.

This turns the files in `firmware/` into a working STM32CubeIDE project for the
STM32F407G-DISC1. You do it once. It takes about 30 minutes.

The pin plan matches report Table 2.

| Pin | Setting | Connects to |
|---|---|---|
| PA1 | ADC1_IN1 | FSR circuit |
| PA11, PA12 | USB_OTG_FS (device) | micro-USB port to the laptop |
| PB6, PB9 | I2C1_SCL, I2C1_SDA | ToF sensor |
| PC10, PC11 | UART4_TX, UART4_RX | level converter, tactile array |
| PD8, PD9 | USART3_TX, USART3_RX | servo board 2 (gripper servo) |
| PD10 | GPIO_Output, label `TOF_XSHUT` | ToF XSHUT |
| PD11 | GPIO_Input, label `TOF_GPIO1` | ToF GPIO1 |

## 1. Create the project

1. In STM32CubeIDE: **File > New > STM32 Project**.
2. Open the **Board Selector** tab, search **STM32F407G-DISC1**, select it, click **Next**.
3. Name the project `gripper_fw`, click **Finish**.
4. When asked **"Initialize all peripherals with their default mode?"** click **Yes**.
   This sets the 168 MHz clock, the LEDs (PD12 to PD15) and the blue button (PA0).

If your CubeIDE version opens the configuration in a separate STM32CubeMX
program, do the steps below there, then click **GENERATE CODE**.

## 2. Turn off defaults that clash with our pins

The board defaults set up the audio chip and a USB host. Two of them use our pins.

1. **Multimedia > I2S3**: Mode = **Disable**. (It uses PC10, which UART4 needs.)
2. **Middleware > USB_HOST**: Class = **Disable**.

Leave I2C1 alone: it is already on PB6/PB9, and the ToF sensor shares that bus
with the audio chip without a problem (different addresses).

## 3. Peripherals

### ADC1 (FSR on PA1)
- **Analog > ADC1**: tick **IN1**.
- Parameter Settings:
  - Continuous Conversion Mode = **Enabled**
  - DMA Continuous Requests = **Enabled**
  - Rank 1, Channel 1, Sampling Time = **480 Cycles**
- DMA Settings: **Add** > ADC1, Mode = **Circular**, Data Width = **Half Word** (both).

### I2C1 (ToF)
- **Connectivity > I2C1**: I2C Speed Mode = **Fast Mode** (400 kHz).
- Check the pins are **PB6** (SCL) and **PB9** (SDA).

### UART4 (tactile array)
- **Connectivity > UART4**: Mode = **Asynchronous**.
- In the chip view, click **PC10** and choose `UART4_TX`, click **PC11** and choose
  `UART4_RX`. (CubeMX may first put UART4 on PA0/PA1. PA0 is the button and PA1
  is the FSR, so they must not be used.)
- Parameter Settings: Baud Rate = **115200**, 8 bits, no parity, 1 stop bit.
- DMA Settings: **Add** > UART4_RX, Mode = **Normal**, Data Width = **Byte**.
- NVIC Settings: tick **UART4 global interrupt**.

### USART3 (gripper servo)
- **Connectivity > USART3**: Mode = **Asynchronous**.
- Click **PD8** and choose `USART3_TX`, click **PD9** and choose `USART3_RX`.
  (The default PB10/PB11 must not be used.)
- Parameter Settings: Baud Rate = **1000000**, 8 bits, no parity, 1 stop bit.
- DMA Settings: **Add** > USART3_RX, Mode = **Normal**, Data Width = **Byte**.
- NVIC Settings: tick **USART3 global interrupt**.

### USB (laptop link)
- **Connectivity > USB_OTG_FS**: Mode = **Device_Only**. Tick **Activate_VBUS**.
- **Middleware > USB_DEVICE**: Class For FS IP = **Communication Device Class (Virtual Port Com)**.
- **PC0** (`OTG_FS_PowerSwitchOn`) is a GPIO output from the defaults. Under
  **System Core > GPIO**, set its **GPIO output level = High**. High keeps the
  board's USB power switch off, so the board never tries to power the laptop's port.

### GPIO (ToF control pins)
- Click **PD10** > `GPIO_Output`. Under System Core > GPIO set its
  output level = **High** and User Label = `TOF_XSHUT`.
- Click **PD11** > `GPIO_Input`. Pull-up, User Label = `TOF_GPIO1`.

### Clock
Open the **Clock Configuration** tab. The defaults should show HCLK = 168 MHz and
**48MHz Clocks = 48**. USB will not work unless that second number is exactly 48.

Save (Ctrl+S). Answer **Yes** to generate code.

## 4. Add the project files

1. Copy the folder `firmware/App` into the project as `Core/App`
   (drag it onto `Core` in the Project Explorer, choose **Copy**).
2. Copy the folder `firmware/Drivers/VL53L4CD` into the project's `Drivers` folder.
3. **Project > Properties > C/C++ Build > Settings > MCU GCC Compiler > Include paths**,
   add (for both Debug and Release):
   - `../Core/App`
   - `../Drivers/VL53L4CD`

## 5. Three small edits to generated files

Only edit between the `USER CODE BEGIN` and `USER CODE END` comments.
CubeMX erases anything outside them when it regenerates.

**Core/Src/main.c**
```c
/* USER CODE BEGIN Includes */
#include "app.h"
/* USER CODE END Includes */

  /* USER CODE BEGIN 2 */
  App_Init();
  /* USER CODE END 2 */

  /* inside while (1) */
    /* USER CODE BEGIN 3 */
    App_Loop();
  }
  /* USER CODE END 3 */
```

**USB_DEVICE/App/usbd_cdc_if.c**
```c
/* USER CODE BEGIN INCLUDE */
#include "link.h"
/* USER CODE END INCLUDE */
```
and inside `CDC_Receive_FS`:
```c
  /* USER CODE BEGIN 6 */
  link_rx_isr(Buf, *Len);
  USBD_CDC_SetRxBuffer(&hUsbDeviceFS, &Buf[0]);
  USBD_CDC_ReceivePacket(&hUsbDeviceFS);
  return (USBD_OK);
  /* USER CODE END 6 */
```

## 6. Build and flash

1. Click the hammer (Build). It should finish with 0 errors.
2. Plug the **mini-USB** (ST-LINK) port into the laptop and click Run (green arrow).
3. Plug a second cable into the board's **micro-USB** port. Windows shows a new
   COM port ("USB Serial Device"). That is the laptop link.

Check it with the laptop console (`SETUP_GUIDE.md` Steps 3 and 4). Run in the
**VS Code terminal** with the `laptop` folder open, using the COM port
Windows just showed:
```
python -m gripper.tools.console --port COM7 --no-settings
```
Type `STATUS`. You should see `servo=ok tof=ok array=ok` for each part that is wired.

## If something does not work

| Symptom | Likely cause |
|---|---|
| No COM port for the micro-USB | 48 MHz clock not exactly 48, or USB_DEVICE CDC not enabled |
| `servo=none` | Board 2 jumper not on A, TX/RX crossed (they must be TX to TX, RX to RX), servo not powered, or servo ID is not 6 |
| `tof=none` | SDA/SCL swapped, XSHUT held low, or sensor not powered from 3V |
| `array=none` | Level converter wiring, array not powered from 5V, or `TACTILE_SEN0705` in `config.h` does not match the array you have |
| Build error about `UART4` pins | UART4 still on PA0/PA1; move it to PC10/PC11 |
