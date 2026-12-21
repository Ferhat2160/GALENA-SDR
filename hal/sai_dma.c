/* sai_dma.c — SAI1 full duplex + DMA2, register values copied from stock 1.10d
 * (0x08009d2c SAI, 0x08009e28 TX DMA, 0x08009ea8 RX DMA):
 *   SAI1_A master TX: DS=16, CKSTR=1, FRL=31, FSALL=15, FSDEF, FSOFF, 2x16-bit slots
 *   SAI1_B slave RX, SYNCEN=01 (synchronous to A), same frame
 *   MCKDIV=0, NODIV=0  -> Fs = SAI1 kernel / 256 = 160 kHz, MCLK 40.96 MHz
 *   DMA2 Stream1 <- DMAMUX1 ch9 = 87 (SAI1_A), mem->periph, DBM, no IRQ
 *   DMA2 Stream5 <- DMAMUX1 ch13 = 88 (SAI1_B), periph->mem, DBM, TC IRQ
 * NOTE: stock does not set CR1.MCKEN. If the codec gets no MCLK on PE2 at the
 * bench, build with -DSAI_FORCE_MCKEN. */
#include "hal.h"

__attribute__((section(".d2_dma"), aligned(32))) static int16_t s_tx[2][SAI_FRAMES * 2];
__attribute__((section(".d2_dma"), aligned(32))) static int16_t s_rx[2][SAI_FRAMES * 2];

#ifdef SAI_FORCE_MCKEN
#define MCKEN_BIT SAI_xCR1_MCKEN
#else
#define MCKEN_BIT 0u
#endif

static void dma_stream(DMA_Stream_TypeDef *s, volatile void *par, void *m0, void *m1, uint32_t cr)
{
    s->CR = 0; while (s->CR & DMA_SxCR_EN) {}
    s->PAR = (uint32_t)par;
    s->M0AR = (uint32_t)m0;
    s->M1AR = (uint32_t)m1;
    s->NDTR = SAI_FRAMES * 2u;
    s->FCR = 0;                                         /* direct mode (stock) */
    s->CR = cr;
}

void sai_dma_start(void)
{
    const uint32_t common = DMA_SxCR_DBM | (2u << DMA_SxCR_PL_Pos) | (1u << DMA_SxCR_MSIZE_Pos)
                          | (1u << DMA_SxCR_PSIZE_Pos) | DMA_SxCR_MINC;      /* = stock 0x62c00 */
    DMAMUX1_Channel9->CCR  = 87;                        /* DMA2 Stream1 <- SAI1_A */
    DMAMUX1_Channel13->CCR = 88;                        /* DMA2 Stream5 <- SAI1_B */
    dma_stream(DMA2_Stream1, &SAI1_Block_A->DR, s_tx[0], s_tx[1], common | (1u << DMA_SxCR_DIR_Pos));
    dma_stream(DMA2_Stream5, &SAI1_Block_B->DR, s_rx[0], s_rx[1], common | DMA_SxCR_TCIE);
    DMA2->HIFCR = DMA_HIFCR_CTCIF5 | DMA_HIFCR_CHTIF5 | DMA_HIFCR_CTEIF5 | DMA_HIFCR_CDMEIF5 | DMA_HIFCR_CFEIF5;
    NVIC_SetPriority(DMA2_Stream5_IRQn, 3);
    NVIC_EnableIRQ(DMA2_Stream5_IRQn);
    DMA2_Stream1->CR |= DMA_SxCR_EN;
    DMA2_Stream5->CR |= DMA_SxCR_EN;

    const uint32_t frcr = (31u << SAI_xFRCR_FRL_Pos) | (15u << SAI_xFRCR_FSALL_Pos) | SAI_xFRCR_FSDEF | SAI_xFRCR_FSOFF;
    const uint32_t slotr = (1u << SAI_xSLOTR_SLOTSZ_Pos) | (1u << SAI_xSLOTR_NBSLOT_Pos) | (3u << SAI_xSLOTR_SLOTEN_Pos);

    SAI1_Block_A->CR1 = 0; SAI1_Block_B->CR1 = 0;
    SAI1_Block_A->CR2 = 4u << SAI_xCR2_FTH_Pos;
    SAI1_Block_A->CR1 = (4u << SAI_xCR1_DS_Pos) | SAI_xCR1_CKSTR | MCKEN_BIT;          /* master TX */
    SAI1_Block_A->FRCR = frcr; SAI1_Block_A->SLOTR = slotr;
    SAI1_Block_B->CR2 = 4u << SAI_xCR2_FTH_Pos;
    SAI1_Block_B->CR1 = (4u << SAI_xCR1_DS_Pos) | SAI_xCR1_CKSTR | (1u << SAI_xCR1_SYNCEN_Pos)
                      | (3u << SAI_xCR1_MODE_Pos);                                    /* slave RX, sync */
    SAI1_Block_B->FRCR = frcr; SAI1_Block_B->SLOTR = slotr;

    SAI1_Block_A->CR1 |= SAI_xCR1_DMAEN;
    SAI1_Block_B->CR1 |= SAI_xCR1_DMAEN | SAI_xCR1_SAIEN;   /* slave first (stock) */
    __DSB();
    SAI1_Block_A->CR1 |= SAI_xCR1_SAIEN;
    __DSB();
}

void DMA2_Stream5_IRQHandler(void)
{
    DMA2->HIFCR = DMA_HIFCR_CTCIF5;
    /* CT = buffer DMA is filling now; the other one just completed. TX runs in
     * lock-step (same FS), so the TX buffer not currently being read is free. */
    const unsigned rx_done = (DMA2_Stream5->CR & DMA_SxCR_CT) ? 0u : 1u;
    const unsigned tx_free = (DMA2_Stream1->CR & DMA_SxCR_CT) ? 0u : 1u;
    app_sai_block(s_rx[rx_done], s_tx[tx_free], SAI_FRAMES);
}
