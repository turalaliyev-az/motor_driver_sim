/*
 * node.h — ümumi node_main.c ilə lövhə portu (port_dc.c / port_step.c) arasındakı interfeys.
 *
 * Kontekstlər və prioritetlər (rəqəm kiçik = yüksək):
 *   0  TIM1_BRK (yalnız DC: BKIN hadisəsini qeyd edir; körpünü aparat artıq söndürüb)
 *   1  idarəetmə ISR-i, 20 kHz (DC: ADC JEOC, step: TIM6) — nüvə, 1 kHz-də CAN RX -> can_node -> node_sys
 *   2  CAN1 RX0 (çərçivəni növbəyə qoyur)
 *   3  CAN1 TX / SCE
 *   -  əsas döngü: IWDG (yalnız ISR "ürək döyüntüsü" artırsa), flash-a yazı, TMC2209 UART, LED, stek
 */
#ifndef NODE_H
#define NODE_H

#include <stdbool.h>
#include <stdint.h>

#include "can_node.h"
#include "node_sys.h"

/* node_main.c verir */
extern volatile uint32_t g_hb; /* idarəetmə ISR-i hər çağırışda artırır */
void node_tick_1ms(const nsys_meas_t *m); /* ISR-dən, 1 kHz */
bool node_brake_release(void);
void node_set_flag(uint32_t flag, bool on); /* ISR kontekstindən */

/* port verir */
void             port_gpio_safe(void);  /* main-in ilk addımı: bütün güc çıxışları təhlükəsiz vəziyyətdə */
void             port_core_init(void);  /* nüvə (mc / sc) default konfiqurasiya ilə                    */
const cn_axis_t *port_inner_axis(void);
uint8_t          port_dev_type(void);
void             port_ext_fault(void *user, uint32_t bits);
void             port_clear_hw(void *user);
void             port_start(void);       /* periferiyalar və idarəetmə ISR-i                           */
void             port_background(uint32_t ms); /* əsas döngüdə (TMC UART və s.)                       */
uint32_t         port_isr_load(void);    /* ‰, maksimum                                                */
uint32_t         port_isr_overrun(void); /* ISR növbəti triggerə çatmayıb                              */
uint32_t         port_enc_errors(void);

#endif
