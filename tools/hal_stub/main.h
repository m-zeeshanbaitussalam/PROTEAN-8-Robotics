// Minimal stand-in for a CubeMX main.h + ST HAL, only so the board glue in
// */port/ can be compile-checked on a PC (tools/check_ports.sh). Not for running.
#pragma once
#include <cstdint>
#include <cstddef>
typedef enum { HAL_OK = 0, HAL_ERROR, HAL_BUSY, HAL_TIMEOUT } HAL_StatusTypeDef;
typedef enum { GPIO_PIN_RESET = 0, GPIO_PIN_SET } GPIO_PinState;
struct GPIO_TypeDef { uint32_t BSRR; };
struct TIM_TypeDef { uint32_t CCR1, CCR2, CCR3, CCR4, BDTR; };
struct ADC_TypeDef { uint32_t ISR; };
struct USART_TypeDef {};
struct FLASH_TypeDef { uint32_t OPTR; };
extern GPIO_TypeDef* GPIOA;
extern TIM_TypeDef *TIM1, *TIM6;
extern ADC_TypeDef* ADC1;
extern USART_TypeDef* USART3;
extern FLASH_TypeDef* FLASH;
#define FLASH_BASE 0x08000000u
#define FLASH_SIZE (512u * 1024u)
#define FLASH_PAGE_SIZE 2048u
#define FLASH_BANK_SIZE (FLASH_SIZE / 2)
#define FLASH_BANK_1 1u
#define FLASH_BANK_2 2u
#define FLASH_OPTR_DBANK (1u << 22)
#define FLASH_TYPEERASE_PAGES 0u
#define FLASH_TYPEPROGRAM_DOUBLEWORD 0u
#define FLASH_FLAG_ALL_ERRORS 0u
#define READ_BIT(r, b) ((r) & (b))
struct FLASH_EraseInitTypeDef { uint32_t TypeErase, Banks, Page, NbPages; };
struct TIM_Base_InitTypeDef { uint32_t Period; };
struct DMA_HandleTypeDef;
struct TIM_HandleTypeDef { TIM_TypeDef* Instance; TIM_Base_InitTypeDef Init; DMA_HandleTypeDef* hdma[7]; };
struct ADC_HandleTypeDef { ADC_TypeDef* Instance; };
struct UART_HandleTypeDef { USART_TypeDef* Instance; };
struct SPI_HandleTypeDef {};
struct IWDG_HandleTypeDef {};
struct FDCAN_HandleTypeDef {};
struct FDCAN_TxHeaderTypeDef { uint32_t Identifier, IdType, TxFrameType, DataLength, ErrorStateIndicator, BitRateSwitch, FDFormat, TxEventFifoControl, MessageMarker; };
struct FDCAN_RxHeaderTypeDef { uint32_t Identifier, IdType, DataLength; };
struct FDCAN_FilterTypeDef { uint32_t IdType, FilterIndex, FilterType, FilterConfig, FilterID1, FilterID2; };
enum : uint32_t { FDCAN_STANDARD_ID, FDCAN_DATA_FRAME, FDCAN_ESI_ACTIVE, FDCAN_BRS_OFF, FDCAN_CLASSIC_CAN,
  FDCAN_NO_TX_EVENTS, FDCAN_RX_FIFO0, FDCAN_FILTER_DUAL, FDCAN_FILTER_RANGE, FDCAN_FILTER_TO_RXFIFO0,
  FDCAN_REJECT, FDCAN_ACCEPT_IN_RX_FIFO0, FDCAN_REJECT_REMOTE, FDCAN_IT_RX_FIFO0_NEW_MESSAGE = 1,
  FDCAN_DLC_BYTES_0 = 0, FDCAN_DLC_BYTES_1, FDCAN_DLC_BYTES_2, FDCAN_DLC_BYTES_3, FDCAN_DLC_BYTES_4,
  FDCAN_DLC_BYTES_5, FDCAN_DLC_BYTES_6, FDCAN_DLC_BYTES_7, FDCAN_DLC_BYTES_8 };
enum : uint32_t { TIM_CHANNEL_1, TIM_CHANNEL_2, TIM_CHANNEL_3, TIM_CHANNEL_4 };
enum : uint32_t { ADC_INJECTED_RANK_1 = 1, ADC_INJECTED_RANK_2, ADC_INJECTED_RANK_3, ADC_INJECTED_RANK_4,
  ADC_SINGLE_ENDED = 0, ADC_FLAG_JEOS = 0x40 };
HAL_StatusTypeDef HAL_FDCAN_AddMessageToTxFifoQ(FDCAN_HandleTypeDef*, FDCAN_TxHeaderTypeDef*, uint8_t*);
uint32_t HAL_FDCAN_GetRxFifoFillLevel(FDCAN_HandleTypeDef*, uint32_t);
HAL_StatusTypeDef HAL_FDCAN_GetRxMessage(FDCAN_HandleTypeDef*, uint32_t, FDCAN_RxHeaderTypeDef*, uint8_t*);
HAL_StatusTypeDef HAL_FDCAN_ConfigFilter(FDCAN_HandleTypeDef*, FDCAN_FilterTypeDef*);
HAL_StatusTypeDef HAL_FDCAN_ConfigGlobalFilter(FDCAN_HandleTypeDef*, uint32_t, uint32_t, uint32_t, uint32_t);
HAL_StatusTypeDef HAL_FDCAN_ActivateNotification(FDCAN_HandleTypeDef*, uint32_t, uint32_t);
HAL_StatusTypeDef HAL_FDCAN_Start(FDCAN_HandleTypeDef*);
GPIO_PinState HAL_GPIO_ReadPin(GPIO_TypeDef*, uint16_t);
void HAL_GPIO_WritePin(GPIO_TypeDef*, uint16_t, GPIO_PinState);
void HAL_GPIO_TogglePin(GPIO_TypeDef*, uint16_t);
HAL_StatusTypeDef HAL_UART_Transmit_IT(UART_HandleTypeDef*, const uint8_t*, uint16_t);
HAL_StatusTypeDef HAL_UART_Receive_IT(UART_HandleTypeDef*, uint8_t*, uint16_t);
HAL_StatusTypeDef HAL_TIM_PWM_Start(TIM_HandleTypeDef*, uint32_t);
HAL_StatusTypeDef HAL_TIMEx_PWMN_Start(TIM_HandleTypeDef*, uint32_t);
HAL_StatusTypeDef HAL_TIM_Base_Start_IT(TIM_HandleTypeDef*);
HAL_StatusTypeDef HAL_IWDG_Refresh(IWDG_HandleTypeDef*);
HAL_StatusTypeDef HAL_SPI_TransmitReceive(SPI_HandleTypeDef*, uint8_t*, uint8_t*, uint16_t, uint32_t);
HAL_StatusTypeDef HAL_ADCEx_Calibration_Start(ADC_HandleTypeDef*, uint32_t);
HAL_StatusTypeDef HAL_ADCEx_InjectedStart(ADC_HandleTypeDef*);
HAL_StatusTypeDef HAL_ADCEx_InjectedStart_IT(ADC_HandleTypeDef*);
uint32_t HAL_ADCEx_InjectedGetValue(ADC_HandleTypeDef*, uint32_t);
HAL_StatusTypeDef HAL_FLASH_Unlock();
HAL_StatusTypeDef HAL_FLASH_Lock();
HAL_StatusTypeDef HAL_FLASHEx_Erase(FLASH_EraseInitTypeDef*, uint32_t*);
HAL_StatusTypeDef HAL_FLASH_Program(uint32_t, uint32_t, uint64_t);
uint32_t HAL_GetTick();
void HAL_Delay(uint32_t);
void __disable_irq();
void __enable_irq();
#define __HAL_TIM_SET_COMPARE(h, ch, v) ((void)(h), (void)(ch), (void)(v))
#define __HAL_TIM_MOE_ENABLE(h) ((void)(h))
#define __HAL_TIM_MOE_DISABLE_UNCONDITIONALLY(h) ((void)(h))
#define __HAL_ADC_GET_FLAG(h, f) (((h)->Instance->ISR & (f)) != 0)
#define __HAL_ADC_CLEAR_FLAG(h, f) ((h)->Instance->ISR = (f))
#define __HAL_FLASH_CLEAR_FLAG(f) ((void)(f))
// pins (both boards)
#define PIN(name) extern GPIO_TypeDef* name##_GPIO_Port; constexpr uint16_t name##_Pin = 1;
PIN(DRV_CS) PIN(DRV_EN) PIN(DRV_FAULT) PIN(CHOPPER) PIN(LED) PIN(DEBUG) PIN(NODE0) PIN(NODE1) PIN(NODE2)
PIN(ESTOP_IN) PIN(POWER_IN) PIN(BRAKE_OUT) PIN(LD1)
