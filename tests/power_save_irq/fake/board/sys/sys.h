// KOVA kova_pandapsirq_1212 test only (tests/power_save_irq/test_power_save_can_irq.py): host stand-ins for what the real
// board/sys/power_saving.h uses, so that file compiles with the host gcc as it is. Found before the real board/sys/sys.h
// because the test puts this folder first on the include path. CAN interrupt and transceiver calls are recorded; the
// registers enter_stop_mode writes are one plain struct (enter_stop_mode is never called here).
#ifndef BOARD_SYS_SYS_H
#define BOARD_SYS_SYS_H

#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>

// ---- harness (board/drivers/drivers.h values)
#define HARNESS_STATUS_NC 0U
#define HARNESS_STATUS_NORMAL 1U
#define HARNESS_STATUS_FLIPPED 2U
struct harness_t { uint8_t status; };
struct harness_t harness = { HARNESS_STATUS_NC };

// ---- safety mode now (opendbc safety.h safety_setup)
struct { uint16_t current_safety_mode; uint16_t current_safety_param; } safety_setup = { 0U, 0U };

// ---- the three FDCAN cores and their interrupts (llfdcan.h llcan_irq_enable / llcan_irq_disable)
typedef struct { int id; } FDCAN_GlobalTypeDef;
FDCAN_GlobalTypeDef fake_fdcan[3] = { {0}, {1}, {2} };
#define FDCAN1 (&fake_fdcan[0])
#define FDCAN2 (&fake_fdcan[1])
#define FDCAN3 (&fake_fdcan[2])
FDCAN_GlobalTypeDef *cans[3] = { FDCAN1, FDCAN2, FDCAN3 };
bool fake_irq_on[3] = { false, false, false };
int fake_irq_calls = 0;
void llcan_irq_disable(const FDCAN_GlobalTypeDef *FDCANx) { fake_irq_on[FDCANx->id] = false; fake_irq_calls += 1; }
void llcan_irq_enable(const FDCAN_GlobalTypeDef *FDCANx) { fake_irq_on[FDCANx->id] = true; fake_irq_calls += 1; }

// ---- board: transceivers 1..4, IR, and what enter_stop_mode touches
typedef struct { volatile uint32_t MODER; } GPIO_TypeDef;
bool fake_xcvr_on[5] = { false, false, false, false, false };
int fake_xcvr_calls = 0;
int fake_ir_calls = 0;
static void fake_enable_can_transceiver(uint8_t transceiver, bool enabled) { fake_xcvr_on[transceiver] = enabled; fake_xcvr_calls += 1; }
static void fake_set_ir_power(uint8_t percentage) { (void)percentage; fake_ir_calls += 1; }
static void fake_set_bootkick(int mode) { (void)mode; }
static void fake_set_amp_enabled(bool enabled) { (void)enabled; }
typedef struct { GPIO_TypeDef *GPIO_SBU1; GPIO_TypeDef *GPIO_SBU2; uint8_t pin_SBU1; uint8_t pin_SBU2; } fake_harness_config_t;
GPIO_TypeDef fake_gpio;
static const fake_harness_config_t fake_harness_config = { &fake_gpio, &fake_gpio, 4U, 1U };
typedef struct {
  void (*enable_can_transceiver)(uint8_t transceiver, bool enabled);
  void (*set_ir_power)(uint8_t percentage);
  void (*set_bootkick)(int mode);
  void (*set_amp_enabled)(bool enabled);
  const fake_harness_config_t *harness_config;
} fake_board_t;
static const fake_board_t fake_board = { fake_enable_can_transceiver, fake_set_ir_power, fake_set_bootkick, fake_set_amp_enabled, &fake_harness_config };
static const fake_board_t *current_board = &fake_board;
int fake_print_calls = 0;
static void print(const char *a) { (void)a; fake_print_calls += 1; }

// ---- registers and CMSIS calls used only by enter_stop_mode (never called in the test)
typedef struct {
  volatile uint32_t MODER, CR, CFGR1, APB4ENR, AHB2LPENR, AHB3LPENR, AHB4LPENR, IMR1, RTSR1, FTSR1, PR1, CPUCR, CR1, SCR;
  volatile uint32_t EXTICR[4];
  volatile uint32_t ICER[8];
  volatile uint32_t ICPR[8];
} fake_periph_t;
fake_periph_t fake_periph;
#define GPIOA ((GPIO_TypeDef *)&fake_periph)
#define GPIOB ((GPIO_TypeDef *)&fake_periph)
#define GPIOC ((GPIO_TypeDef *)&fake_periph)
#define GPIOD ((GPIO_TypeDef *)&fake_periph)
#define GPIOE ((GPIO_TypeDef *)&fake_periph)
#define GPIOF ((GPIO_TypeDef *)&fake_periph)
#define GPIOG ((GPIO_TypeDef *)&fake_periph)
#define ADC1 (&fake_periph)
#define ADC2 (&fake_periph)
#define DTS (&fake_periph)
#define RCC (&fake_periph)
#define SYSCFG (&fake_periph)
#define EXTI (&fake_periph)
#define PWR (&fake_periph)
#define SCB (&fake_periph)
#define NVIC (&fake_periph)
#define BOOT_STANDBY 0
#define MODE_INPUT 0U
#define ADC_CR_ADEN 1U
#define ADC_CR_DEEPPWD 2U
#define DTS_CFGR1_TS1_START 1U
#define DTS_CFGR1_TS1_EN 2U
#define DTS_CFGR1_TS1_SMP_TIME_Msk 4U
#define DTS_CFGR1_REFCLK_SEL_Msk 8U
#define DTS_CFGR1_Q_MEAS_OPT_Msk 16U
#define DTS_CFGR1_HSREF_CLK_DIV_Msk 32U
#define DTS_CFGR1_TS1_INTRIG_SEL_Msk 64U
#define RCC_APB4ENR_DTSEN 1U
#define RCC_CR_HSI48ON 1U
#define RCC_AHB2LPENR_SRAM1LPEN 1U
#define RCC_AHB2LPENR_SRAM2LPEN 2U
#define RCC_AHB4LPENR_SRAM4LPEN 1U
#define RCC_AHB3LPENR_AXISRAMLPEN 1U
#define SYSCFG_EXTICR1_EXTI1_PA 0U
#define SYSCFG_EXTICR2_EXTI4_PC 2U
#define SYSCFG_EXTICR3_EXTI8_PB 1U
#define SYSCFG_EXTICR2_EXTI5_PB 16U
#define SYSCFG_EXTICR4_EXTI12_PD 3U
#define PWR_CPUCR_PDDS_D1 1U
#define PWR_CPUCR_PDDS_D2 2U
#define PWR_CPUCR_PDDS_D3 4U
#define PWR_CR1_SVOS_0 1U
#define PWR_CR1_FLPS 2U
#define PWR_CR1_SVOS 3U
#define SCB_SCR_SLEEPDEEP_Msk 4U
#define EXTI1_IRQn 7
#define EXTI4_IRQn 10
#define EXTI9_5_IRQn 23
#define EXTI15_10_IRQn 40
static void register_set(volatile uint32_t *addr, uint32_t val, uint32_t mask) { *addr = (*addr & ~mask) | (val & mask); }
static void register_set_bits(volatile uint32_t *addr, uint32_t val) { *addr |= val; }
static void register_clear_bits(volatile uint32_t *addr, uint32_t val) { *addr &= ~val; }
static void set_gpio_mode(GPIO_TypeDef *GPIO, unsigned int pin, unsigned int mode) { (void)GPIO; (void)pin; (void)mode; }
static void nvic_disable(int irq) { (void)irq; }
static void NVIC_EnableIRQ(int irq) { (void)irq; }
static void NVIC_SystemReset(void) {}
static bool harness_check_ignition(void) { return false; }
#define __disable_irq() do {} while (0)
#define __DSB() do {} while (0)
#define __ISB() do {} while (0)
#define __WFI() do {} while (0)

#endif
