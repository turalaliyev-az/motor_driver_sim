/*
 * board.h — node lövhələrinin istinad pin xəritəsi və miqyas sabitləri (STM32F407VG, LQFP100, HSE 8 MHz).
 *
 * İki lövhə eyni mənbədən yığılır:  -DBOARD_DC   (fırçalı DC + H-körpü, J1..J4)
 *                                   -DBOARD_STEP (TMC2209 step sürücüsü, J5..J7)
 * Öz sxeminiz fərqlidirsə yalnız bu faylı dəyişin. Hər pinin seçilmə səbəbi docs/EMBEDDED.md-dədir.
 *
 *  Ümumi                         DC lövhəsi                          STEP lövhəsi
 *  PB8/PB9  CAN1 RX/TX (AF9)     PE9/PE8   TIM1 CH1/CH1N (AF1)       PC6  STEP  TIM8 CH1 (AF3)
 *  PB7      CAN STB (0 = işlək)  PE11/PE10 TIM1 CH2/CH2N (AF1)       PC7  DIR
 *  PB12     AS5047P CS           PE15      TIM1 BKIN (nFAULT, AF1)   PC8  EN (0 = aktiv)
 *  PB13/14/15 SPI2 SCK/MISO/MOSI PA0       cərəyan (ADC IN0)         PC9  DIAG (giriş, 1 = xəta)
 *  PA1      Vbus bölücüsü (IN1)  PA6/PA7   motor encoderi TIM3 (AF2) PC11/PC12 MS1/MS2 (UART ünvanı 0)
 *  PA3      NTC (IN3)            PD0       tormoz (1 = açıq)         PA2  TMC UART, USART2 yarım-dupleks
 *  PD12     LED                  PD1       gate driver EN (1 = işlək)
 *  PD13     DEBUG (ISR müddəti)
 *  PA13/14  SWD
 */
#ifndef BOARD_H
#define BOARD_H

#include "stm32f4xx.h"

#if !defined(BOARD_DC) && !defined(BOARD_STEP)
#error "BOARD_DC və ya BOARD_STEP təyin edin"
#endif

#define FW_VERSION ((1u << 16) | (0u << 8) | 0u) /* 1.0.0 */

/* ---- saatlar ---- */
#define HSE_HZ      8000000u
#define SYSCLK_HZ   168000000u
#define APB1_HZ     42000000u  /* CAN, SPI2, USART2         */
#define APB2_HZ     84000000u
#define TIM_APB1_HZ 84000000u  /* TIM3, TIM6 (APB1 ×2)       */
#define TIM_APB2_HZ 168000000u /* TIM1, TIM8 (APB2 ×2)       */

/* ---- idarəetmə ---- */
#define CTRL_HZ    20000u
#define CTRL_ARR   ((TIM_APB2_HZ / CTRL_HZ / 2u) - 1u) /* TIM1 mərkəzə uyğun: 4199 */
#define CAN_BITRATE 1000000u

/* default node ID (flash-da qeyd yoxdursa); make stm32 NODE_ID=3 ilə dəyişir */
#ifndef NODE_ID_DEFAULT
#ifdef BOARD_DC
#define NODE_ID_DEFAULT 1u
#else
#define NODE_ID_DEFAULT 5u
#endif
#endif

/* ---- GPIO köməkçiləri ---- */
#define PIN_SET(port, pin) ((port)->BSRR = (1u << (pin)))
#define PIN_CLR(port, pin) ((port)->BSRR = (1u << ((pin) + 16u)))
#define PIN_GET(port, pin) ((((port)->IDR) >> (pin)) & 1u)

/* ümumi pinlər */
#define CAN_PORT     GPIOB
#define CAN_RX_PIN   8u
#define CAN_TX_PIN   9u
#define CAN_STB_PIN  7u
#define ENC_CS_PORT  GPIOB
#define ENC_CS_PIN   12u
#define ENC_SPI      SPI2
#define LED_PORT     GPIOD
#define LED_PIN      12u
#define DBG_PORT     GPIOD
#define DBG_PIN      13u

/* ---- ADC miqyası (VDDA = VREF+ = 3.3 V) ---- */
#define ADC_VREF     3.3f
#define ADC_FULL     4095.0f
#define VBUS_DIVIDER 11.0f /* 100 kΩ / 10 kΩ, pində 100 nF: maks. 36 V              */
#define ADC_CH_I     0u    /* PA0 */
#define ADC_CH_VBUS  1u    /* PA1 */
#define ADC_CH_NTC   3u    /* PA3 */

/* NTC: 10 kΩ B3950, 10 kΩ pull-up VDDA-ya */
#define NTC_RPU  10000.0f
#define NTC_R0   10000.0f
#define NTC_T0   25.0f
#define NTC_BETA 3950.0f

/* ---- lövhənin limitləri (24 V sistem) ---- */
#define BOARD_VBUS_MIN 10.0f /* V */
#define BOARD_VBUS_MAX 32.0f /* V: rekuperasiya bunu keçirsə körpü söndürülür */
#define BOARD_TEMP_MAX 80.0f /* °C */

#ifdef BOARD_DC
/* cərəyan: INA240A2 (50 V/V) × 2 mΩ shunt = 0.1 V/A, istinad VDDA/2 -> ±16.5 A */
#define I_SENSE_V_PER_A    0.1f
#define I_OFFSET_NOMINAL   2048.0f
#define I_OFFSET_TOL       200.0f /* count: kalibrlənmiş sıfır bundan çox fərqlənsə sensor xətalıdır */
#define I_CAL_SAMPLES      2048u  /* ~100 ms */
#define PWM_PORT           GPIOE
#define BKIN_PIN           15u
#define BRAKE_PORT         GPIOD
#define BRAKE_PIN          0u
#define GATE_EN_PORT       GPIOD
#define GATE_EN_PIN        1u
#define BRAKE_RELEASE_MS   30u
#define BRAKE_ENGAGE_MS    50u
#define DEADTIME_DTG       84u /* 84 / 168 MHz = 500 ns */
#endif

#ifdef BOARD_STEP
#define STEP_PORT     GPIOC
#define STEP_PIN      6u
#define DIR_PIN       7u
#define EN_PIN        8u
#define DIAG_PIN      9u
#define MS1_PIN       11u
#define MS2_PIN       12u
#define TMC_USART     USART2
#define TMC_ADDR      0u
#define TMC_BAUD      115200u
#define TMC_RSENSE    0.11f /* Ω: tipik TMC2209 modulları */
#define STEP_MIN_PERIOD 48u /* TIM8 tiki: 3.5 MHz (TMC2209 maks. f_CLK/2)          */
#define STEP_MIN_HIGH   24u /* 143 ns (TMC2209 tSH ≥ 100 ns)                       */
#endif

#endif /* BOARD_H */
