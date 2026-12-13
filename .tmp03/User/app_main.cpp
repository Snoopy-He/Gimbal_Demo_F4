#include "app_main.h"

#include "cdc_uart.hpp"
#include "libxr.hpp"
#include "main.h"
#include "stm32_adc.hpp"
#include "stm32_can.hpp"
#include "stm32_canfd.hpp"
#include "stm32_dac.hpp"
#include "stm32_flash.hpp"
#include "stm32_gpio.hpp"
#include "stm32_i2c.hpp"
#include "stm32_power.hpp"
#include "stm32_pwm.hpp"
#include "stm32_spi.hpp"
#include "stm32_timebase.hpp"
#include "stm32_uart.hpp"
#include "stm32_usb_dev.hpp"
#include "stm32_watchdog.hpp"
#include "flash_map.hpp"
#include "app_framework.hpp"
#include "xrobot_main.hpp"

using namespace LibXR;

/* User Code Begin 1 */
#include "task/gimbal_task.hpp"
#include "RTTPort.hpp"
#include "driver/debug.hpp"
#include "driver/usb_cdc.hpp"
/* User Code End 1 */
// NOLINTBEGIN
// clang-format off
/* 底层硬件句柄声明。 */
extern CAN_HandleTypeDef hcan1;
extern CAN_HandleTypeDef hcan2;
extern IWDG_HandleTypeDef hiwdg;
extern PCD_HandleTypeDef hpcd_USB_OTG_FS;
extern SPI_HandleTypeDef hspi1;
extern TIM_HandleTypeDef htim10;
extern TIM_HandleTypeDef htim7;
extern UART_HandleTypeDef huart1;
extern UART_HandleTypeDef huart3;
extern UART_HandleTypeDef huart6;

/* 直接存储器访问缓冲区。 */
static uint8_t spi1_tx_buf[32];
static uint8_t spi1_rx_buf[32];
static uint8_t usart1_tx_buf[512];
static uint8_t usart1_rx_buf[512];
static uint8_t usart3_rx_buf[512];
static uint8_t usart6_tx_buf[512];
static uint8_t usart6_rx_buf[512];

extern "C" void app_main(void) {
  // clang-format on
  // NOLINTEND
  /* User Code Begin 2 */
  
  /* User Code End 2 */
  // clang-format off
  // NOLINTBEGIN
  STM32TimerTimebase timebase(&htim7);
  PlatformInit(2, 2048);
  STM32PowerManager power_manager;

  /* 通用输入输出引脚配置。 */
  STM32GPIO PA4(GPIOA, GPIO_PIN_4);
  STM32GPIO PB0(GPIOB, GPIO_PIN_0);
  STM32GPIO PC5(GPIOC, GPIO_PIN_5, EXTI9_5_IRQn);


  STM32PWM pwm_tim10_ch1(&htim10, TIM_CHANNEL_1, false);

  STM32SPI spi1(&hspi1, spi1_rx_buf, spi1_tx_buf, 3);

  STM32UART usart1(&huart1,
              usart1_rx_buf, usart1_tx_buf, 5);

  STM32UART usart3(&huart3,
              usart3_rx_buf, {nullptr, 0}, 5);

  STM32UART usart6(&huart6,
              usart6_rx_buf, usart6_tx_buf, 5);

  STM32CAN can1(&hcan1, 5);

  STM32CAN can2(&hcan2, 5);

  STM32Watchdog iwdg(&hiwdg, 512, 250);

  /* 看门狗喂狗定时器。 */

  iwdg.Feed();
  auto iwdg_task = Timer::CreateTask(iwdg.TaskFun, reinterpret_cast<LibXR::Watchdog *>(&iwdg), 250);
  Timer::Add(iwdg_task);
  Timer::Start(iwdg_task);


  LibXR::HardwareContainer peripherals{
    LibXR::Entry<LibXR::PowerManager>({power_manager, {"power_manager"}}),
    LibXR::Entry<LibXR::UART>({usart1, {"usart1"}}),
    LibXR::Entry<LibXR::UART>({usart6, {"usart6"}}),
    LibXR::Entry<LibXR::UART>({usart3, {"sbus_uart", "usart3"}}),
    LibXR::Entry<LibXR::CAN>({can1, {"can1"}}),
    LibXR::Entry<LibXR::CAN>({can2, {"can2"}}),
    LibXR::Entry<LibXR::Watchdog>({iwdg, {"iwdg"}}),
    LibXR::Entry<LibXR::GPIO>({PA4, {"PA4", "bmi088_accl_cs"}}),
    LibXR::Entry<LibXR::GPIO>({PB0, {"PB0", "bmi088_gyro_cs"}}),
    LibXR::Entry<LibXR::GPIO>({PC5, {"PC5", "bmi088_gyro_int"}}),
    LibXR::Entry<LibXR::PWM>({pwm_tim10_ch1, {"pwm_bmi088_heat", "pwm_tim10_ch1"}}),
    LibXR::Entry<LibXR::SPI>({spi1, {"spi1", "spi_bmi088"}})
  };

  // clang-format on
  // NOLINTEND
  /* User Code Begin 3 */
  // 保留模块日志适配但静默消费，不创建 RTT 命令终端；USB 只用于视觉。
  const auto rtt = RTT::InitializeStdioToSeggerRtt();
  drv::MuteRuntimeOutput(*rtt.write);
  if (!drv::InitUsbCdc(peripherals, "vision_uart"))
    XR_LOG_WARN("USB CDC unavailable: check USB OTG FS PCD configuration");
  task::StartGimbal(peripherals);
  while(true) {
    Thread::Sleep(UINT32_MAX);
  }
  /* User Code End 3 */
}
