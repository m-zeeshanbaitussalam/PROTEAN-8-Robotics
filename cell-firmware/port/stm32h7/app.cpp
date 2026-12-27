// STM32H743 (Nucleo-H743ZI2) cell controller glue: connects arm::ArmController
// (tested against the full simulated workcell) to FDCAN1 (the eight joint
// drives), USART3 (the PC), the I/O pins and the timers through the ST HAL.
//
// NOT YET BUILT ON HARDWARE. Written against the STM32H7 HAL as CubeMX
// generates it (README.md lists the settings). Expect small fixes on the first
// build and check every pin against the schematic.
//
// Everything runs in the main loop: the 1 kHz timer interrupt only sets a
// flag, the UART interrupt only stores bytes and CAN frames wait in the FDCAN
// FIFO, so the controller never runs from two places at once.
#include "app.h"

#include "main.h"  // CubeMX: HAL, pin names, peripheral handles

#include "arm_controller.hpp"
#include "joint_can_drives.hpp"

extern FDCAN_HandleTypeDef hfdcan1;
extern UART_HandleTypeDef huart3;
extern TIM_HandleTypeDef htim6;
extern TIM_HandleTypeDef htim3;  // gripper servo PWM, channel 1
extern IWDG_HandleTypeDef hiwdg1;

namespace {

using namespace arm;

// ---------------------------------------------------------------- CAN ----
class FdcanPort : public CanPort {
 public:
  bool send(uint16_t id, const uint8_t* data, uint8_t len) override {
    FDCAN_TxHeaderTypeDef h = {};
    h.Identifier = id;
    h.IdType = FDCAN_STANDARD_ID;
    h.TxFrameType = FDCAN_DATA_FRAME;
    h.DataLength = dlc(len);
    h.ErrorStateIndicator = FDCAN_ESI_ACTIVE;
    h.BitRateSwitch = FDCAN_BRS_OFF;
    h.FDFormat = FDCAN_CLASSIC_CAN;
    h.TxEventFifoControl = FDCAN_NO_TX_EVENTS;
    h.MessageMarker = 0;
    return HAL_FDCAN_AddMessageToTxFifoQ(&hfdcan1, &h, const_cast<uint8_t*>(data)) == HAL_OK;
  }

  bool receive(uint16_t& id, uint8_t* data, uint8_t& len) override {
    if (HAL_FDCAN_GetRxFifoFillLevel(&hfdcan1, FDCAN_RX_FIFO0) == 0) return false;
    FDCAN_RxHeaderTypeDef h;
    if (HAL_FDCAN_GetRxMessage(&hfdcan1, FDCAN_RX_FIFO0, &h, data) != HAL_OK) return false;
    id = static_cast<uint16_t>(h.Identifier);
    // Older H7 HAL versions keep the DLC in bits 16-19, newer ones in bits 0-3.
    const uint32_t n = h.DataLength > 0xF ? (h.DataLength >> 16) : h.DataLength;
    len = static_cast<uint8_t>(n > 8 ? 8 : n);
    return true;
  }

 private:
  static uint32_t dlc(uint8_t len) {
    static const uint32_t table[9] = {FDCAN_DLC_BYTES_0, FDCAN_DLC_BYTES_1, FDCAN_DLC_BYTES_2,
                                      FDCAN_DLC_BYTES_3, FDCAN_DLC_BYTES_4, FDCAN_DLC_BYTES_5,
                                      FDCAN_DLC_BYTES_6, FDCAN_DLC_BYTES_7, FDCAN_DLC_BYTES_8};
    return table[len > 8 ? 8 : len];
  }
};

// ------------------------------------------------------------- I/O ----
// Inputs come through PC817 optocouplers, so "low" means the 24 V side is on.
class BoardIo : public Io {
 public:
  bool estop_pressed() override {
    // Normally closed e-stop chain: open (input high) = pressed OR a broken
    // wire, both must stop the arm.
    return HAL_GPIO_ReadPin(ESTOP_IN_GPIO_Port, ESTOP_IN_Pin) == GPIO_PIN_SET;
  }
  bool motor_power_on() override {
    // Auxiliary contact of the 48 V contactor (closed = power on).
    return HAL_GPIO_ReadPin(POWER_IN_GPIO_Port, POWER_IN_Pin) == GPIO_PIN_RESET;
  }
  void set_brake_release(bool release) override {
    // Rev B has no brakes yet; the output is there for when they are added.
    HAL_GPIO_WritePin(BRAKE_OUT_GPIO_Port, BRAKE_OUT_Pin, release ? GPIO_PIN_SET : GPIO_PIN_RESET);
  }
  void set_gripper(bool closed) override {
    // Hobby-servo gripper: 1.0 ms open, 2.0 ms closed (TIM3 at 1 MHz, 20 ms period).
    __HAL_TIM_SET_COMPARE(&htim3, TIM_CHANNEL_1, closed ? 2000 : 1000);
  }
};

// ------------------------------------------------------------ PC link ----
// USART3 is wired to the ST-LINK USB port: /dev/ttyACM0 or COMx on the PC.
constexpr size_t kRxSize = 4096;  // power of two; a POINTS frame is ~780 bytes
volatile uint8_t rx_ring[kRxSize];
volatile size_t rx_head = 0;  // written by the interrupt
size_t rx_tail = 0;           // read by the main loop
uint8_t rx_byte;

constexpr size_t kTxSize = 4096;  // power of two
uint8_t tx_ring[kTxSize];
volatile size_t tx_head = 0, tx_tail = 0;
volatile bool tx_busy = false;
volatile size_t tx_len = 0;

void tx_kick() {
  if (tx_busy || tx_head == tx_tail) return;
  const size_t tail = tx_tail % kTxSize;
  const size_t head = tx_head % kTxSize;
  tx_len = head > tail ? head - tail : kTxSize - tail;  // up to the end of the ring
  tx_busy = true;
  HAL_UART_Transmit_IT(&huart3, &tx_ring[tail], static_cast<uint16_t>(tx_len));
}

class UartHost : public HostOut {
 public:
  void write(const uint8_t* d, size_t n) override {
    for (size_t i = 0; i < n; ++i) {
      if (tx_head - tx_tail >= kTxSize) break;  // full: drop (the PC times out and retries)
      tx_ring[tx_head % kTxSize] = d[i];
      ++tx_head;
    }
    __disable_irq();
    tx_kick();
    __enable_irq();
  }
};

volatile bool tick_due = false;
volatile uint32_t ticks_missed = 0;

FdcanPort g_can;
JointCanDrives g_drives(g_can);
BoardIo g_io;
UartHost g_host;
// All eight axes. For a bench run with fewer drives connected, pass
// ControllerOptions{mask} with one bit per connected axis (bit 0 = J1 ... bit 7 = C).
ArmController g_ctl(g_drives, g_io, g_host, ControllerOptions());

}  // namespace

extern "C" void HAL_TIM_PeriodElapsedCallback(TIM_HandleTypeDef* htim) {
  if (htim->Instance == TIM6) {
    if (tick_due) ++ticks_missed;  // the main loop fell behind: check with the LED / debugger
    tick_due = true;
  }
}

extern "C" void HAL_UART_RxCpltCallback(UART_HandleTypeDef* huart) {
  if (huart->Instance == USART3) {
    rx_ring[rx_head % kRxSize] = rx_byte;
    ++rx_head;
    HAL_UART_Receive_IT(&huart3, &rx_byte, 1);
  }
}

extern "C" void HAL_UART_TxCpltCallback(UART_HandleTypeDef* huart) {
  if (huart->Instance == USART3) {
    tx_tail += tx_len;
    tx_busy = false;
    tx_kick();
  }
}

extern "C" void HAL_UART_ErrorCallback(UART_HandleTypeDef* huart) {
  if (huart->Instance == USART3) HAL_UART_Receive_IT(&huart3, &rx_byte, 1);  // restart after noise
}

extern "C" void app_init(void) {
  // CAN: the drives' STATUS, TELEM and PARAM replies (0x180..0x37F) into FIFO 0.
  FDCAN_FilterTypeDef f = {};
  f.IdType = FDCAN_STANDARD_ID;
  f.FilterIndex = 0;
  f.FilterType = FDCAN_FILTER_RANGE;
  f.FilterConfig = FDCAN_FILTER_TO_RXFIFO0;
  f.FilterID1 = 0x180;
  f.FilterID2 = 0x37F;
  HAL_FDCAN_ConfigFilter(&hfdcan1, &f);
  HAL_FDCAN_ConfigGlobalFilter(&hfdcan1, FDCAN_REJECT, FDCAN_REJECT, FDCAN_REJECT_REMOTE, FDCAN_REJECT_REMOTE);
  HAL_FDCAN_Start(&hfdcan1);

  HAL_TIM_PWM_Start(&htim3, TIM_CHANNEL_1);
  g_io.set_gripper(false);
  HAL_UART_Receive_IT(&huart3, &rx_byte, 1);
  HAL_TIM_Base_Start_IT(&htim6);

  g_ctl.start(HAL_GetTick());
}

extern "C" void app_loop(void) {
  // Bytes from the PC
  uint8_t chunk[128];
  size_t n = 0;
  while (rx_tail != rx_head && n < sizeof(chunk)) {
    chunk[n++] = rx_ring[rx_tail % kRxSize];
    ++rx_tail;
  }
  if (n) g_ctl.on_host_bytes(chunk, n, HAL_GetTick());

  // 1 kHz control tick (reads CAN, every 4th tick sends CMD x 8 + SYNC)
  if (tick_due) {
    tick_due = false;
    g_ctl.tick(HAL_GetTick());
    HAL_IWDG_Refresh(&hiwdg1);
    // LD1 on while READY, blinking in FAULT, off otherwise
    const auto s = g_ctl.state();
    const bool led = s == proto::State::kReady || (s == proto::State::kFault && (HAL_GetTick() / 250) & 1);
    HAL_GPIO_WritePin(LD1_GPIO_Port, LD1_Pin, led ? GPIO_PIN_SET : GPIO_PIN_RESET);
  }
}
