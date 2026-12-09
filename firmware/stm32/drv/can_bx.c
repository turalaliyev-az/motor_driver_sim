#include "can_bx.h"

#include "board.h"
#include "gpio.h"
#include "periph_calc.h"

#define RXQ 32u
#define TXQ 32u

static cp_frame_t        rxq[RXQ], txq[TXQ];
static volatile uint32_t rx_h, rx_t, tx_h, tx_t;
static volatile can_stats_t st;

static bool wait_bits(volatile uint32_t *reg, uint32_t mask, uint32_t want)
{
    for (uint32_t t = 0u; t < 2000000u; t++) { /* ~50 ms */
        if ((*reg & mask) == want) {
            return true;
        }
    }
    return false;
}

static void pins_and_clock(void)
{
    RCC->AHB1ENR |= RCC_AHB1ENR_GPIOBEN;
    RCC->APB1ENR |= RCC_APB1ENR_CAN1EN;
    (void)RCC->APB1ENR;
    gpio_cfg(CAN_PORT, CAN_RX_PIN, GPIO_AF, GPIO_PP, GPIO_PU, GPIO_HIGH, 9u);
    gpio_cfg(CAN_PORT, CAN_TX_PIN, GPIO_AF, GPIO_PP, GPIO_NOPULL, GPIO_HIGH, 9u);
    gpio_out(CAN_PORT, CAN_STB_PIN, 0u, GPIO_PP); /* transiver işlək rejimdə */
}

/* init rejiminə gir, bit taymingini və rejim bitlərini yaz */
static bool enter_init(uint32_t pclk_hz, uint32_t bitrate, uint32_t mode_bits)
{
    bxcan_timing_t t;
    if (!bxcan_timing(pclk_hz, bitrate, 875u, &t)) {
        return false;
    }
    CAN1->MCR = CAN_MCR_INRQ; /* SLEEP təmizlənir */
    if (!wait_bits(&CAN1->MSR, CAN_MSR_INAK | CAN_MSR_SLAK, CAN_MSR_INAK)) {
        return false;
    }
    /* ABOM: bus-off-dan avtomatik bərpa; TXFP: göndərmə sırası = növbə sırası (eyni ID-li çərçivələr
     * yerini dəyişməsin); NART = 0: ACK olmasa təkrar göndər */
    CAN1->MCR = CAN_MCR_INRQ | CAN_MCR_ABOM | CAN_MCR_TXFP;
    CAN1->BTR = bxcan_btr(&t) | mode_bits;
    return true;
}

static void filters(const uint16_t ids[4])
{
    CAN1->FMR |= CAN_FMR_FINIT;
    CAN1->FA1R &= ~1u;
    CAN1->FS1R &= ~1u; /* bank 0: 16-bit      */
    CAN1->FM1R |= 1u;  /* list rejimi          */
    CAN1->FFA1R &= ~1u; /* FIFO0               */
    CAN1->sFilterRegister[0].FR1 = (uint32_t)bxcan_filter16(ids[0]) | ((uint32_t)bxcan_filter16(ids[1]) << 16);
    CAN1->sFilterRegister[0].FR2 = (uint32_t)bxcan_filter16(ids[2]) | ((uint32_t)bxcan_filter16(ids[3]) << 16);
    CAN1->FA1R |= 1u;
    CAN1->FMR &= ~CAN_FMR_FINIT;
}

bool can_selftest(uint32_t pclk_hz, uint32_t bitrate)
{
    pins_and_clock();
    if (!enter_init(pclk_hz, bitrate, CAN_BTR_LBKM | CAN_BTR_SILM)) {
        return false;
    }
    const uint16_t ids[4] = {0x7E5u, 0x7E5u, 0x7E5u, 0x7E5u};
    filters(ids);
    CAN1->MCR &= ~CAN_MCR_INRQ;
    if (!wait_bits(&CAN1->MSR, CAN_MSR_INAK, 0u)) {
        return false;
    }
    CAN1->sTxMailBox[0].TDTR = 4u;
    CAN1->sTxMailBox[0].TDLR = 0x5AA5C33Cu;
    CAN1->sTxMailBox[0].TDHR = 0u;
    CAN1->sTxMailBox[0].TIR  = bxcan_tir(0x7E5u) | CAN_TI0R_TXRQ;
    bool ok = wait_bits(&CAN1->RF0R, CAN_RF0R_FMP0, (1u << CAN_RF0R_FMP0_Pos));
    if (ok) {
        ok = (CAN1->sFIFOMailBox[0].RIR >> 21) == 0x7E5u && (CAN1->sFIFOMailBox[0].RDTR & 0xFu) == 4u &&
             CAN1->sFIFOMailBox[0].RDLR == 0x5AA5C33Cu;
        CAN1->RF0R = CAN_RF0R_RFOM0;
    }
    CAN1->MCR |= CAN_MCR_RESET; /* master reset: bütün registrlər ilkin vəziyyətə */
    return ok;
}

bool can_init(uint32_t pclk_hz, uint32_t bitrate, const uint16_t ids[4])
{
    pins_and_clock();
    rx_h = rx_t = tx_h = tx_t = 0u;
    if (!enter_init(pclk_hz, bitrate, 0u)) {
        return false;
    }
    filters(ids);
    CAN1->IER = CAN_IER_FMPIE0 | CAN_IER_TMEIE | CAN_IER_ERRIE | CAN_IER_BOFIE;
    NVIC_SetPriority(CAN1_RX0_IRQn, 2u);
    NVIC_SetPriority(CAN1_TX_IRQn, 3u);
    NVIC_SetPriority(CAN1_SCE_IRQn, 3u);
    NVIC_EnableIRQ(CAN1_RX0_IRQn);
    NVIC_EnableIRQ(CAN1_TX_IRQn);
    NVIC_EnableIRQ(CAN1_SCE_IRQn);
    CAN1->MCR &= ~CAN_MCR_INRQ;
    /* bus-a qoşulmaq üçün 11 resessiv bit lazımdır; transiver/bus yoxdursa INAK düşmür */
    return wait_bits(&CAN1->MSR, CAN_MSR_INAK, 0u);
}

bool can_send(const cp_frame_t *f)
{
    const uint32_t h  = tx_h;
    const uint32_t nx = (h + 1u) % TXQ;
    if (nx == tx_t) {
        st.tx_drop++;
        return false;
    }
    txq[h] = *f;
    __DMB();
    tx_h = nx;
    NVIC_SetPendingIRQ(CAN1_TX_IRQn); /* mailbox-ları TX ISR doldurur */
    return true;
}

bool can_recv(cp_frame_t *f)
{
    const uint32_t t = rx_t;
    if (t == rx_h) {
        return false;
    }
    __DMB();
    *f   = rxq[t];
    rx_t = (t + 1u) % RXQ;
    return true;
}

void CAN1_TX_IRQHandler(void)
{
    CAN1->TSR = CAN_TSR_RQCP0 | CAN_TSR_RQCP1 | CAN_TSR_RQCP2; /* TMEIE kəsilməsini təmizlə */
    while (tx_t != tx_h) {
        const uint32_t tsr = CAN1->TSR;
        if ((tsr & (CAN_TSR_TME0 | CAN_TSR_TME1 | CAN_TSR_TME2)) == 0u) {
            break; /* mailbox boşalanda TMEIE yenidən çağıracaq */
        }
        const uint32_t    mb = (tsr & CAN_TSR_CODE) >> CAN_TSR_CODE_Pos;
        const cp_frame_t *f  = &txq[tx_t];
        CAN_TxMailBox_TypeDef *m = &CAN1->sTxMailBox[mb];
        m->TDTR = (uint32_t)(f->len > 8u ? 8u : f->len);
        m->TDLR = (uint32_t)f->data[0] | ((uint32_t)f->data[1] << 8) | ((uint32_t)f->data[2] << 16) |
                  ((uint32_t)f->data[3] << 24);
        m->TDHR = (uint32_t)f->data[4] | ((uint32_t)f->data[5] << 8) | ((uint32_t)f->data[6] << 16) |
                  ((uint32_t)f->data[7] << 24);
        m->TIR = bxcan_tir(f->id) | CAN_TI0R_TXRQ;
        st.n_tx++;
        tx_t = (tx_t + 1u) % TXQ;
    }
}

void CAN1_RX0_IRQHandler(void)
{
    while ((CAN1->RF0R & CAN_RF0R_FMP0) != 0u) {
        const CAN_FIFOMailBox_TypeDef *m   = &CAN1->sFIFOMailBox[0];
        const uint32_t                 rir = m->RIR;
        if ((rir & (CAN_RI0R_IDE | CAN_RI0R_RTR)) == 0u) {
            const uint32_t h  = rx_h;
            const uint32_t nx = (h + 1u) % RXQ;
            if (nx == rx_t) {
                st.rx_drop++;
            } else {
                cp_frame_t    *f   = &rxq[h];
                const uint32_t lo  = m->RDLR, hi = m->RDHR;
                const uint32_t dlc = m->RDTR & 0xFu;
                f->id      = (uint16_t)(rir >> 21);
                f->len     = (uint8_t)(dlc > 8u ? 8u : dlc);
                f->data[0] = (uint8_t)lo;
                f->data[1] = (uint8_t)(lo >> 8);
                f->data[2] = (uint8_t)(lo >> 16);
                f->data[3] = (uint8_t)(lo >> 24);
                f->data[4] = (uint8_t)hi;
                f->data[5] = (uint8_t)(hi >> 8);
                f->data[6] = (uint8_t)(hi >> 16);
                f->data[7] = (uint8_t)(hi >> 24);
                __DMB();
                rx_h = nx;
                st.n_rx++;
            }
        }
        CAN1->RF0R = CAN_RF0R_RFOM0;
    }
    if ((CAN1->RF0R & CAN_RF0R_FOVR0) != 0u) {
        st.fifo_ovr++;
        CAN1->RF0R = CAN_RF0R_FOVR0 | CAN_RF0R_FULL0;
    }
}

void CAN1_SCE_IRQHandler(void)
{
    if ((CAN1->ESR & CAN_ESR_BOFF) != 0u) {
        st.busoff++;
    }
    CAN1->MSR = CAN_MSR_ERRI;
}

void can_get_stats(can_stats_t *s)
{
    s->rx_drop  = st.rx_drop;
    s->fifo_ovr = st.fifo_ovr;
    s->tx_drop  = st.tx_drop;
    s->busoff   = st.busoff;
    s->n_rx     = st.n_rx;
    s->n_tx     = st.n_tx;
}

uint32_t can_err_word(void)
{
    const uint32_t esr = CAN1->ESR;
    const uint32_t tec = (esr & CAN_ESR_TEC) >> CAN_ESR_TEC_Pos;
    const uint32_t rec = (esr & CAN_ESR_REC) >> CAN_ESR_REC_Pos;
    const uint32_t bo  = st.busoff > 0xFFFFu ? 0xFFFFu : st.busoff;
    return tec | (rec << 8) | (bo << 16);
}
