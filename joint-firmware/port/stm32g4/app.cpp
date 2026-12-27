// STM32G4 joint drive board glue: connects jd::JointDrive (tested on the PC
// and in the workcell simulator) to TIM1, ADC1/ADC2, FDCAN1, the DRV8353S over
// SPI3, the BiSS-C output encoder over SPI2 and the parameter flash page.
//
// NOT YET BUILT ON HARDWARE. It is written against the STM32G4 HAL as CubeMX
// generates it (README.md lists every peripheral setting). Expect small fixes
// on the first build, and check every pin against the board schematic.
//
// Interrupt plan (NVIC priority, lower number = more urgent):
//   0  ADC1 injected end of sequence, once per PWM period at the counter peak:
//      reads the currents, Halls, bus and NTCs, runs JointDrive::on_pwm, writes
//      CCR1..3. Must finish in well under 50 us (measure with the DEBUG pin).
//   5  TIM6 1 kHz update: JointDrive::tick_1khz (BiSS read, position loop).
//   5  FDCAN1 interrupt 0 (Rx FIFO 0 new message): JointDrive::on_can.
// TIM6 and FDCAN share a priority so tick_1khz and on_can never interrupt each
// other; only the current loop can cut into them, which the drive is written
// for (motor_angle_ is one 32-bit word, iq_ref_ and vel_ref_ are volatile).
#include "app.h"

#include "main.h"  // CubeMX: HAL, pin names, peripheral handles

#include <cstring>
#include <new>

#include "biss.hpp"
#include "drv8353.hpp"
#include "joint_drive.hpp"
#include "params.hpp"

extern TIM_HandleTypeDef htim1;
extern TIM_HandleTypeDef htim6;
extern ADC_HandleTypeDef hadc1;
extern ADC_HandleTypeDef hadc2;
extern FDCAN_HandleTypeDef hfdcan1;
extern SPI_HandleTypeDef hspi2;  // BiSS-C: MA = SCK, SLO = MISO, through RS422 transceivers
extern SPI_HandleTypeDef hspi3;  // DRV8353S
extern IWDG_HandleTypeDef hiwdg;

namespace {

bool g_drv_ok = false;  // DRV8353S took its settings (read back OK)

// ------------------------------------------------------ parameter flash ----
// Last 2 KB page of the flash. On a 512 KB G474 in dual-bank mode this is
// bank 2, page 127 (0x0807F800); on a 128 KB G431 it is page 63 (0x0801F800).
// Keep this page out of the linker script's FLASH region.
const uint32_t kParamAddr = FLASH_BASE + FLASH_SIZE - FLASH_PAGE_SIZE;

bool flash_load(jd::StoredParams& s) {
  std::memcpy(&s, reinterpret_cast<const void*>(kParamAddr), sizeof s);
  return jd::valid(s);
}

bool flash_save(const jd::StoredParams& s) {
  static_assert(sizeof(jd::StoredParams) <= 2048, "parameters must fit one page");
  HAL_FLASH_Unlock();
  __HAL_FLASH_CLEAR_FLAG(FLASH_FLAG_ALL_ERRORS);
  FLASH_EraseInitTypeDef e = {};
  e.TypeErase = FLASH_TYPEERASE_PAGES;
  const uint32_t off = kParamAddr - FLASH_BASE;
#if defined(FLASH_BANK_2)
  const bool dual = READ_BIT(FLASH->OPTR, FLASH_OPTR_DBANK) != 0;
  e.Banks = (dual && off >= FLASH_BANK_SIZE) ? FLASH_BANK_2 : FLASH_BANK_1;
  e.Page = (dual ? off % FLASH_BANK_SIZE : off) / FLASH_PAGE_SIZE;
#else
  e.Banks = FLASH_BANK_1;
  e.Page = off / FLASH_PAGE_SIZE;
#endif
  e.NbPages = 1;
  uint32_t bad = 0;
  bool ok = HAL_FLASHEx_Erase(&e, &bad) == HAL_OK;
  // Program in 64-bit double words (pad the tail with 0xFF).
  alignas(8) uint8_t buf[(sizeof s + 7) / 8 * 8];
  std::memset(buf, 0xFF, sizeof buf);
  std::memcpy(buf, &s, sizeof s);
  for (size_t i = 0; ok && i < sizeof buf; i += 8) {
    uint64_t dw;
    std::memcpy(&dw, buf + i, 8);
    ok = HAL_FLASH_Program(FLASH_TYPEPROGRAM_DOUBLEWORD, kParamAddr + i, dw) == HAL_OK;
  }
  HAL_FLASH_Lock();
  return ok && std::memcmp(reinterpret_cast<const void*>(kParamAddr), &s, sizeof s) == 0;
}

// ------------------------------------------------------------ DRV8353S ----
uint16_t drv_xfer(uint16_t word) {
  uint16_t rx = 0;
  HAL_GPIO_WritePin(DRV_CS_GPIO_Port, DRV_CS_Pin, GPIO_PIN_RESET);
  HAL_SPI_TransmitReceive(&hspi3, reinterpret_cast<uint8_t*>(&word), reinterpret_cast<uint8_t*>(&rx), 1, 2);
  HAL_GPIO_WritePin(DRV_CS_GPIO_Port, DRV_CS_Pin, GPIO_PIN_SET);
  return rx & 0x07FF;
}

// Writes the set-up and reads every register back. Returns false if one differs.
bool drv_configure() {
  HAL_GPIO_WritePin(DRV_EN_GPIO_Port, DRV_EN_Pin, GPIO_PIN_SET);
  HAL_Delay(2);  // wake-up time from sleep (check t_WAKE in SLVSDY6)
  const auto words = jd::drv8353::config_words();
  for (uint16_t w : words) drv_xfer(w);
  bool ok = true;
  // Skip the unlock (first) and lock (last) words when checking.
  for (size_t i = 1; i + 1 < words.size(); ++i) {
    const uint8_t reg = (words[i] >> 11) & 0x0F;
    if (drv_xfer(jd::drv8353::read_word(reg)) != (words[i] & 0x07FF)) ok = false;
  }
  return ok;
}

// ----------------------------------------------------------- BiSS-C read ----
// SPI2 clocks the encoder: 10 bytes = 80 clocks covers ack + start + CDS +
// 20 data bits + 2 status + 6 CRC with room for the encoder's processing delay.
// At 2.5 MHz the read takes 32 us. The encoder then needs its timeout
// (about 20 us) before the next read, which the 1 ms tick leaves easily.
bool biss_read(uint32_t& raw, int bits) {
  uint8_t tx[10], rx[10];
  std::memset(tx, 0xFF, sizeof tx);
  if (HAL_SPI_TransmitReceive(&hspi2, tx, rx, sizeof rx, 1) != HAL_OK) return false;
  const jd::BissResult r = jd::biss_parse(rx, sizeof rx, bits);
  if (!r.ok || r.error) return false;
  raw = r.position;
  return true;
}

// ------------------------------------------------------------ the board ----
class G4Hw : public jd::JointHw {
 public:
  void set_bridge(bool on) override {
    if (on) {
      __HAL_TIM_SET_COMPARE(&htim1, TIM_CHANNEL_1, htim1.Init.Period / 2);
      __HAL_TIM_SET_COMPARE(&htim1, TIM_CHANNEL_2, htim1.Init.Period / 2);
      __HAL_TIM_SET_COMPARE(&htim1, TIM_CHANNEL_3, htim1.Init.Period / 2);
      __HAL_TIM_MOE_ENABLE(&htim1);
    } else {
      __HAL_TIM_MOE_DISABLE_UNCONDITIONALLY(&htim1);  // all six gates low: motor coasts
    }
  }
  // A gate driver that did not take its settings counts as a gate fault, so
  // the drive never switches the bridge on with unknown protection levels.
  bool gate_fault() override { return !g_drv_ok || HAL_GPIO_ReadPin(DRV_FAULT_GPIO_Port, DRV_FAULT_Pin) == GPIO_PIN_RESET; }
  bool read_output_encoder(uint32_t& raw) override { return biss_read(raw, out_bits); }
  void set_chopper(bool on) override {
    HAL_GPIO_WritePin(CHOPPER_GPIO_Port, CHOPPER_Pin, on ? GPIO_PIN_SET : GPIO_PIN_RESET);
  }
  void can_send(uint16_t id, const uint8_t* data) override {
    FDCAN_TxHeaderTypeDef h = {};
    h.Identifier = id;
    h.IdType = FDCAN_STANDARD_ID;
    h.TxFrameType = FDCAN_DATA_FRAME;
    h.DataLength = FDCAN_DLC_BYTES_8;
    h.ErrorStateIndicator = FDCAN_ESI_ACTIVE;
    h.BitRateSwitch = FDCAN_BRS_OFF;
    h.FDFormat = FDCAN_CLASSIC_CAN;
    h.TxEventFifoControl = FDCAN_NO_TX_EVENTS;
    if (HAL_FDCAN_AddMessageToTxFifoQ(&hfdcan1, &h, const_cast<uint8_t*>(data)) != HAL_OK) ++tx_dropped;
  }
  bool save(const jd::StoredParams& s) override { return flash_save(s); }

  int out_bits = 20;
  uint32_t tx_dropped = 0;
};

// Node number from three solder jumpers (NODE0..2 to ground = 1), used only
// when the flash holds no parameters yet. Node = jumpers + 1 (J1 = 000).
int node_from_jumpers() {
  int n = 0;
  if (HAL_GPIO_ReadPin(NODE0_GPIO_Port, NODE0_Pin) == GPIO_PIN_RESET) n |= 1;
  if (HAL_GPIO_ReadPin(NODE1_GPIO_Port, NODE1_Pin) == GPIO_PIN_RESET) n |= 2;
  if (HAL_GPIO_ReadPin(NODE2_GPIO_Port, NODE2_Pin) == GPIO_PIN_RESET) n |= 4;
  return n + 1;
}

alignas(jd::JointDrive) uint8_t g_drive_mem[sizeof(jd::JointDrive)];
jd::JointDrive* g_drive = nullptr;
G4Hw g_hw;
volatile uint32_t g_ms = 0;
volatile uint32_t g_pwm_overruns = 0;

void write_pwm(const jd::PwmCmd& c) {
  const uint32_t arr = htim1.Init.Period;
  __HAL_TIM_SET_COMPARE(&htim1, TIM_CHANNEL_1, static_cast<uint32_t>(c.a * arr));
  __HAL_TIM_SET_COMPARE(&htim1, TIM_CHANNEL_2, static_cast<uint32_t>(c.b * arr));
  __HAL_TIM_SET_COMPARE(&htim1, TIM_CHANNEL_3, static_cast<uint32_t>(c.c * arr));
}

}  // namespace

// ---- current loop: ADC1 injected sequence done (ADC2 runs in step with it)
extern "C" void HAL_ADCEx_InjectedConvCpltCallback(ADC_HandleTypeDef* hadc) {
  if (hadc->Instance != ADC1 || !g_drive) return;
  HAL_GPIO_WritePin(DEBUG_GPIO_Port, DEBUG_Pin, GPIO_PIN_SET);
  for (int spin = 0; !__HAL_ADC_GET_FLAG(&hadc2, ADC_FLAG_JEOS); ++spin) {
    if (spin > 200) { ++g_pwm_overruns; break; }
  }
  __HAL_ADC_CLEAR_FLAG(&hadc2, ADC_FLAG_JEOS);
  jd::AdcFrame a;
  // ADC1 ranks: 1 phase A shunt, 2 Hall cos, 3 bus voltage, 4 winding NTC
  // ADC2 ranks: 1 phase B shunt, 2 phase C shunt, 3 Hall sin, 4 board NTC
  a.ia = static_cast<uint16_t>(HAL_ADCEx_InjectedGetValue(&hadc1, ADC_INJECTED_RANK_1));
  a.hall_cos = static_cast<uint16_t>(HAL_ADCEx_InjectedGetValue(&hadc1, ADC_INJECTED_RANK_2));
  a.vbus = static_cast<uint16_t>(HAL_ADCEx_InjectedGetValue(&hadc1, ADC_INJECTED_RANK_3));
  a.ntc_winding = static_cast<uint16_t>(HAL_ADCEx_InjectedGetValue(&hadc1, ADC_INJECTED_RANK_4));
  a.ib = static_cast<uint16_t>(HAL_ADCEx_InjectedGetValue(&hadc2, ADC_INJECTED_RANK_1));
  a.ic = static_cast<uint16_t>(HAL_ADCEx_InjectedGetValue(&hadc2, ADC_INJECTED_RANK_2));
  a.hall_sin = static_cast<uint16_t>(HAL_ADCEx_InjectedGetValue(&hadc2, ADC_INJECTED_RANK_3));
  a.ntc_board = static_cast<uint16_t>(HAL_ADCEx_InjectedGetValue(&hadc2, ADC_INJECTED_RANK_4));
  jd::PwmCmd out;
  g_drive->on_pwm(a, out);
  if (out.on) write_pwm(out);
  HAL_GPIO_WritePin(DEBUG_GPIO_Port, DEBUG_Pin, GPIO_PIN_RESET);
}

// ---- 1 kHz: position loop, encoders, protection, state machine
extern "C" void HAL_TIM_PeriodElapsedCallback(TIM_HandleTypeDef* htim) {
  if (htim->Instance != TIM6 || !g_drive) return;
  ++g_ms;
  g_drive->tick_1khz(g_ms);
  // Only refresh the watchdog while the current loop is alive too.
  static uint32_t last_overruns = 0;
  if (g_pwm_overruns == last_overruns) HAL_IWDG_Refresh(&hiwdg);
  last_overruns = g_pwm_overruns;
}

// ---- CAN frames from the cell controller
extern "C" void HAL_FDCAN_RxFifo0Callback(FDCAN_HandleTypeDef* h, uint32_t its) {
  if (!(its & FDCAN_IT_RX_FIFO0_NEW_MESSAGE) || !g_drive) return;
  FDCAN_RxHeaderTypeDef rh;
  uint8_t d[8];
  while (HAL_FDCAN_GetRxFifoFillLevel(h, FDCAN_RX_FIFO0) > 0) {
    if (HAL_FDCAN_GetRxMessage(h, FDCAN_RX_FIFO0, &rh, d) != HAL_OK) break;
    // Older G4 HAL versions keep the DLC in bits 16-19, newer ones in bits 0-3.
    uint32_t len = rh.DataLength > 0xF ? (rh.DataLength >> 16) : rh.DataLength;
    g_drive->on_can(static_cast<uint16_t>(rh.Identifier), d, static_cast<uint8_t>(len > 8 ? 8 : len), g_ms);
  }
}

extern "C" void app_init(void) {
  // Parameters: the flash page, else this axis's Rev B defaults (the drive
  // then reports NO_CALIBRATION until the bench calibration is saved).
  jd::StoredParams s;
  jd::Params p = flash_load(s) ? s.p : jd::defaults_for(node_from_jumpers());
  g_hw.out_bits = static_cast<int>(p.out_bits);

  g_hw.set_bridge(false);
  g_drv_ok = drv_configure();  // if false the gate driver did not take the settings: stay off

  // CAN: take only SYNC, this node's CMD and this node's PARAM.
  const uint8_t node = static_cast<uint8_t>(p.node);
  const uint16_t ids[3] = {ijp::kSync, ijp::id(ijp::kCmd, node), ijp::id(ijp::kParam, node)};
  for (uint32_t i = 0; i < 3; ++i) {
    FDCAN_FilterTypeDef f = {};
    f.IdType = FDCAN_STANDARD_ID;
    f.FilterIndex = i;
    f.FilterType = FDCAN_FILTER_DUAL;
    f.FilterConfig = FDCAN_FILTER_TO_RXFIFO0;
    f.FilterID1 = ids[i];
    f.FilterID2 = ids[i];
    HAL_FDCAN_ConfigFilter(&hfdcan1, &f);
  }
  HAL_FDCAN_ConfigGlobalFilter(&hfdcan1, FDCAN_REJECT, FDCAN_REJECT, FDCAN_REJECT_REMOTE, FDCAN_REJECT_REMOTE);
  HAL_FDCAN_ActivateNotification(&hfdcan1, FDCAN_IT_RX_FIFO0_NEW_MESSAGE, 0);

  g_drive = new (g_drive_mem) jd::JointDrive(g_hw, p);

  // ADCs: calibrate, then injected conversions on TIM1 TRGO2 (counter peak)
  HAL_ADCEx_Calibration_Start(&hadc1, ADC_SINGLE_ENDED);
  HAL_ADCEx_Calibration_Start(&hadc2, ADC_SINGLE_ENDED);
  HAL_ADCEx_InjectedStart(&hadc2);
  HAL_ADCEx_InjectedStart_IT(&hadc1);

  // PWM: channels running with outputs off (MOE low) until the drive enables them.
  HAL_TIM_PWM_Start(&htim1, TIM_CHANNEL_1);
  HAL_TIMEx_PWMN_Start(&htim1, TIM_CHANNEL_1);
  HAL_TIM_PWM_Start(&htim1, TIM_CHANNEL_2);
  HAL_TIMEx_PWMN_Start(&htim1, TIM_CHANNEL_2);
  HAL_TIM_PWM_Start(&htim1, TIM_CHANNEL_3);
  HAL_TIMEx_PWMN_Start(&htim1, TIM_CHANNEL_3);
  HAL_TIM_PWM_Start(&htim1, TIM_CHANNEL_4);  // ADC trigger only, no pin
  g_hw.set_bridge(false);

  HAL_FDCAN_Start(&hfdcan1);
  HAL_TIM_Base_Start_IT(&htim6);
}

extern "C" void app_loop(void) {
  // Everything runs from interrupts. The main loop only shows health on the LED:
  // slow blink = running fine, fast = gate driver set-up failed, on = drive fault.
  const uint32_t t = g_ms;
  bool led;
  if (!g_drv_ok) led = (t / 100) & 1;
  else if (g_drive && g_drive->state() == ijp::State::kFault) led = true;
  else led = (t / 500) & 1;
  HAL_GPIO_WritePin(LED_GPIO_Port, LED_Pin, led ? GPIO_PIN_SET : GPIO_PIN_RESET);
}
