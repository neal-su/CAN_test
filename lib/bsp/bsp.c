#include "bsp.h"

// --- Global Timers ---
volatile uint32_t last_sync_time = 0;
volatile uint32_t system_ms = 0;
volatile uint32_t timer2_10k_ticks = 0;

// [3-SENSOR MERGE] SPI/MT6835 state is owned by spi.c and mt6835.c of the
// working 3-sensor project. Disabled here to avoid two drivers on one SPI.
#if 0
// --- SPI State Tracking ---
typedef struct {
    const uint8_t *tx_buf;
    uint8_t       *rx_buf;
    uint16_t       length;
    uint16_t       tx_idx;
    uint16_t       rx_idx;
    volatile bool  busy;
} SPI_TransferState_t;

static SPI_TransferState_t spi_state = {0};
static uint8_t mt6835_tx_frame[5] = {0xA0, 0x03, 0x00, 0x00, 0x00};
static uint8_t mt6835_rx_frame[5] = {0};
#endif

// ==============================================================================
// 1. UNIFIED HARDWARE INITIALIZATION
// ==============================================================================
void BSP_Init(void) 
{
    // --- ENABLE ALL CLOCKS ---
    RCC->APB2PCENR |= RCC_APB2Periph_GPIOA | RCC_APB2Periph_GPIOB | RCC_APB2Periph_AFIO | RCC_APB2Periph_SPI1;
    RCC->APB1PCENR |= RCC_APB1Periph_CAN1 | RCC_APB1Periph_I2C1; //| RCC_APB1Periph_TIM2;

    // Force CAN RX/TX Alternate Function Remap to PB8/PB9
    AFIO->PCFR1 &= ~(3 << 13); 
    AFIO->PCFR1 |=  (2 << 13); 

    // [3-SENSOR MERGE] PA4-PA7 are configured by SPI1_Init() (spi.c).
    // BSP_Init() is called AFTER the sensor drivers, so re-writing these pins
    // here (and pulsing CS HIGH) could break an MT6835 transfer in progress.
#if 0
    // --- GPIOA: SPI ---
    GPIOA->CFGLR &= ~((0xF << (4*4)) | (0xF << (5*4)) | (0xF << (6*4)) | (0xF << (7*4)));
    GPIOA->CFGLR |=  ((0x3 << (4*4)) |  // PA4: SPI CS (50MHz Push-Pull)
                      (0xB << (5*4)) |  // PA5: SPI SCK (AF Push-Pull)
                      (0x4 << (6*4)) |  // PA6: SPI MISO (Floating Input)
                      (0xB << (7*4)));  // PA7: SPI MOSI (AF Push-Pull)
#endif

    // --- GPIOB: I2C & RGB LEDs ---
    GPIOB->CFGHR &= ~((0xF << (0 * 4)) | (0xF << (1 * 4)) | (0xF << (4 * 4)) | (0xF << (5 * 4)) | (0xF << (6 * 4)));
    GPIOB->CFGHR |=  ((0x4 << (0 * 4)) | (0xB << (1 * 4)) | (0x1 << (4 * 4)) | (0x1 << (5 * 4)) | (0x1 << (6 * 4)));
    
    // [3-SENSOR MERGE] PB6/PB7 are configured by I2C1_Init() (i2c.c).
    // GPIOB->CFGLR &= ~((0xFF << (4 * 6)));
    // GPIOB->CFGLR |=  ((0xFF << (4 * 6))); // PB6 & PB7 Open Drain AF

    // --- DEFAULT PIN STATES ---
    // GPIOA->BSHR = (1 << 4);  // SPI CS HIGH  -> done by SPI1_Init() (spi.c)
    GPIOA->BSHR = (1 << 8) | (1 << 9) | (1 << 10); // LEDs OFF

    // --- PERIPHERAL CONFIGURATION ---

    // [3-SENSOR MERGE] I2C1 and SPI1 are set up by the working 3-sensor
    // drivers (I2C1_Init for a 36 MHz APB1, SPI1_Init for MT6835 Mode 3).
    // Re-configuring them here would overwrite that working setup.
#if 0
    // I2C1 SETUP (Calculated for flat 72MHz APB1 Clock)
    uint32_t pclk1 = 72000000;
    I2C1->CTLR1 &= ~I2C_CTLR1_PE; 
    I2C1->CTLR2 = (pclk1 / 1000000);
    I2C1->CKCFGR = pclk1 / 200000;
    I2C1->RTR = (pclk1 / 1000000) + 1;
    I2C1->CTLR1 |= I2C_CTLR1_PE; 

    // SPI1 SETUP
    SPI1->CTLR1 = 0;
    SPI1->CTLR1 |= SPI_CTLR1_MSTR | SPI_CTLR1_BR_2 | SPI_CTLR1_BR_1 | SPI_CTLR1_CPOL | SPI_CTLR1_CPHA | SPI_CTLR1_SSM | SPI_CTLR1_SSI;          
    SPI1->CTLR1 |= SPI_CTLR1_SPE; 
    NVIC_EnableIRQ(SPI1_IRQn);
#endif

    // CAN1 SETUP (unchanged from Wheel_steering_new)
    CAN1->CTLR &= ~(uint32_t)CAN_CTLR_SLEEP;
    CAN1->CTLR |= CAN_CTLR_INRQ;
    CAN1->CTLR &= ~(uint32_t)CAN_CTLR_NART;
    while (!(CAN1->STATR & CAN_STATR_INAK));
    
    CAN1->BTIMR = BAUD_500kbps;
    CAN1->FCTLR |= FCTLR_FINIT; 
    CAN1->sFilterRegister[0].FR1 = (SYNC_PULSE << 21);
    CAN1->sFilterRegister[0].FR2 = 0xFFFFFFFF; 
    CAN1->FAFIFOR = (FIFO << 0); 
    CAN1->FMCFGR  = (0 << 0); 
    CAN1->FSCFGR  = (1 << 0); 
    CAN1->FWR     = (1 << 0); 
    CAN1->FCTLR &= ~FCTLR_FINIT; 

    CAN1->INTENR |= CAN_INTENR_FMPIE0;      
    NVIC_EnableIRQ(USB_LP_CAN1_RX0_IRQn);   

    CAN1->CTLR &= ~(uint32_t)CAN_CTLR_INRQ;
    while (CAN1->STATR & CAN_STATR_INAK);
}

// ==============================================================================
// 2. BACKGROUND TIMERS & LEDS
// ==============================================================================
// [3-SENSOR MERGE] DISABLED. TIM2 + TIM2_IRQHandler belong to the Omron speed
// driver (speed.c: 100 kHz timestamp + overflow). Two TIM2 handlers cannot
// exist, and reprogramming TIM2 to 10 kHz would break the speed measurement.
// (Note: this ISR toggled PB8/PB9/PB10 - PB8/PB9 are the CAN pins - so the
// LED breathing never actually reached the LEDs on PB12-PB14 anyway.)
// system_ms is now advanced by the 1 ms main loop in main.c instead.
#if 0
void Background_LED_Init(void) {
    RCC->APB1PCENR |= RCC_APB1Periph_TIM2;
    TIM2->PSC = 72 - 1;         // 1MHz clock
    TIM2->ATRLR = 100 - 1;      // 10kHz interrupt trigger (100us)
    TIM2->DMAINTENR|= (1 << 0); 
    NVIC_EnableIRQ(TIM2_IRQn);
    TIM2->CTLR1 |= TIM_CEN;
}

void TIM2_IRQHandler(void) __attribute__((interrupt));
void TIM2_IRQHandler(void) {
    if(TIM2->INTFR & TIM_UIF) {
        TIM2->INTFR = ~TIM_UIF; 
        
        timer2_10k_ticks++;
        if (timer2_10k_ticks % 10 == 0) system_ms++;

        uint8_t is_healthy = (system_ms - last_sync_time < 50);
        uint32_t cycle = system_ms % 2000; 
        uint32_t brightness = (cycle < 1000) ? cycle : (2000 - cycle);

        uint32_t scaled_brightness = brightness / 10;
        static uint16_t pwm_counter = 0;
        if (++pwm_counter >= 100) pwm_counter = 0;

        if (is_healthy) {
            if (pwm_counter < scaled_brightness) GPIOB->BCR  = (1 << 9);
            else                                 GPIOB->BSHR = (1 << 9); 
            GPIOB->BSHR = (1 << 8) | (1 << 10);
        } else {
            if (pwm_counter < scaled_brightness) GPIOB->BCR  = (1 << 8); 
            else                                 GPIOB->BSHR = (1 << 8); 
            GPIOB->BSHR = (1 << 9) | (1 << 10);
        }
    }
}
#endif



// void TIM2_IRQHandler(void) {
//     if(TIM2->INTFR & TIM_UIF) {
//         TIM2->INTFR = ~TIM_UIF; 
        
//         timer2_10k_ticks++;
//         if (timer2_10k_ticks % 10 == 0) system_ms++; 

//         uint8_t is_healthy = (system_ms - last_sync_time < 50);
//         uint32_t cycle = system_ms % 2000; 
//         uint32_t brightness = (cycle < 1000) ? cycle : (2000 - cycle);

//         uint32_t scaled_brightness = brightness / 10;
//         static uint16_t pwm_counter = 0;
//         if (++pwm_counter >= 100) pwm_counter = 0;

//         if (is_healthy) {
//             // GREEN (PA9 / Pin 30) Breathing
//             if (pwm_counter < scaled_brightness) GPIOA->BCR  = (1 << 9); 
//             else                                 GPIOA->BSHR = (1 << 9); 
//             GPIOA->BSHR = (1 << 8) | (1 << 10); // Keep Red (PA8) & Blue (PA10) OFF
//         } else {
//             // RED (PA8 / Pin 29) Breathing
//             if (pwm_counter < scaled_brightness) GPIOA->BCR  = (1 << 8); // Changed from 10 to 8
//             else                                 GPIOA->BSHR = (1 << 8); // Changed from 10 to 8
//             GPIOA->BSHR = (1 << 9) | (1 << 10); // Keep Green (PA9) & Blue (PA10) OFF
//         }
//     }
// }

// ==============================================================================
// 3. CAN TRANSMISSION CONTROLLERS
// ==============================================================================
void CAN_Receive(CAN_Frame_t *frame, uint8_t fifo) {
    if (CAN_RXMI0R_IDE & CAN1->sFIFOMailBox[fifo].RXMIR)
        frame->id = (CAN_RXMI0R_EXID & CAN1->sFIFOMailBox[fifo].RXMIR) >> 3;
    else
        frame->id = (CAN_RXMI0R_STID & CAN1->sFIFOMailBox[fifo].RXMIR) >> 21;

    frame->dlc = CAN_RXMDT0R_DLC & CAN1->sFIFOMailBox[fifo].RXMDTR;
    frame->data.words[0] = CAN1->sFIFOMailBox[fifo].RXMDLR;
    frame->data.words[1] = CAN1->sFIFOMailBox[fifo].RXMDHR;

    if (fifo == 0) CAN1->RFIFO0 |= CAN_RFIFO0_RFOM0;
    else           CAN1->RFIFO1 |= CAN_RFIFO1_RFOM1;
}

int CAN_Transmit(CAN_Frame_t *frame) {
    int mailbox = -1;

    if (CAN1->TSTATR & CAN_TSTATR_TME0)      mailbox = 0;
    else if (CAN1->TSTATR & CAN_TSTATR_TME1) mailbox = 1;
    else if (CAN1->TSTATR & CAN_TSTATR_TME2) mailbox = 2;

    if (mailbox != -1) {
        CAN1->sTxMailBox[mailbox].TXMIR = (frame->id << 21) & CAN_TXMI0R_STID;
        CAN1->sTxMailBox[mailbox].TXMDTR = frame->dlc & 0x0F;
        
        CAN1->sTxMailBox[mailbox].TXMDLR = frame->data.words[0];
        CAN1->sTxMailBox[mailbox].TXMDHR = frame->data.words[1];
        CAN1->sTxMailBox[mailbox].TXMIR |= CAN_TXMI0R_TXRQ;
    }
    return mailbox;
}

// ==============================================================================
// 4. SPI HARDWARE ENGINE & SENSOR DRIVERS
// ==============================================================================
// [3-SENSOR MERGE] DISABLED (sections 4 and 5). The working 3-sensor project
// already provides SPI1_IRQHandler, SPI1_IsBusy (spi.c), MT6835_TriggerRead,
// MT6835_GetRawAngleIfReady (mt6835.c) and the AS5600/I2C reads (i2c.c,
// main.c). Duplicates would fail to link / fight over the same peripherals.
#if 0
void SPI1_IRQHandler(void)__attribute__((interrupt));
void SPI1_IRQHandler(void) {
    uint16_t statr = SPI1->STATR;

    if ((statr & SPI_STATR_RXNE) && (SPI1->CTLR2 & SPI_CTLR2_RXNEIE)) {
        uint8_t received_byte = SPI1->DATAR;
        if (spi_state.rx_buf != NULL) {
            spi_state.rx_buf[spi_state.rx_idx] = received_byte;
        }
        spi_state.rx_idx++;

        if (spi_state.rx_idx >= spi_state.length) {
            SPI1->CTLR2 &= ~(SPI_CTLR2_RXNEIE | SPI_CTLR2_TXEIE);
            GPIOA->BSHR = (1 << 4); // CS_HIGH
            spi_state.busy = false; 
        }
    }
    if((statr & SPI_STATR_TXE) && (SPI1->CTLR2 & SPI_CTLR2_TXEIE)) {
        if (spi_state.tx_idx < spi_state.length) {
            uint8_t tx_byte = (spi_state.tx_buf != NULL) ? spi_state.tx_buf[spi_state.tx_idx] : 0x00;
            SPI1->DATAR = tx_byte;
            spi_state.tx_idx++;
        } else {
            SPI1->CTLR2 &= ~SPI_CTLR2_TXEIE;
        }
    }
}

bool SPI1_IsBusy(void) { return spi_state.busy; }

bool MT6835_TriggerRead(void) {
    if (spi_state.busy) return false;

    spi_state.tx_buf = mt6835_tx_frame;
    spi_state.rx_buf = mt6835_rx_frame;
    spi_state.length = 5;
    spi_state.tx_idx = 0;
    spi_state.rx_idx = 0;
    spi_state.busy   = true;

    GPIOA->BCR = (1 << 4); // CS_LOW
    SPI1->CTLR2 |= SPI_CTLR2_RXNEIE | SPI_CTLR2_TXEIE;
    return true;
}

bool MT6835_GetRawAngleIfReady(uint32_t *raw_angle) {
    if (spi_state.busy) return false; 
    uint8_t a = mt6835_rx_frame[2];
    uint8_t b = mt6835_rx_frame[3];
    uint8_t c = mt6835_rx_frame[4];
    *raw_angle = ((uint32_t)a << 13) | ((uint32_t)b << 5) | ((uint32_t)c >> 3);
    return true;
}

// ==============================================================================
// 5. I2C SENSOR DRIVERS
// ==============================================================================
void I2C_Bus_Recovery(void) {
    RCC->APB2PCENR |= RCC_APB2Periph_GPIOB;
    uint32_t tmp = GPIOB->CFGLR;
    tmp &= ~(0xFF << (4 * 6));
    tmp |= (0x55 << (4 * 6)); 
    GPIOB->CFGLR = tmp;
    for(int i = 0; i < 9; i++) {
        GPIOB->BSHR = (1<<6); Delay_Us(10);
        GPIOB->BCR = (1<<6);  Delay_Us(10);
    }
    GPIOB->BCR = (1<<7);  Delay_Us(10);
    GPIOB->BSHR = (1<<6); Delay_Us(10);
    GPIOB->BSHR = (1<<7); Delay_Us(10);
    // Return to Open Drain
    tmp = GPIOB->CFGLR;
    tmp &= ~(0xFF << (4 * 6)); 
    tmp |= (0xFF << (4 * 6));  
    GPIOB->CFGLR = tmp;
}

int8_t I2C1_ReadByte(uint8_t dev_addr, uint8_t reg_addr, uint8_t *data) {
    uint32_t timeout = 100000;
    while(I2C1->STAR2 & I2C_STAR2_BUSY) if(--timeout == 0) return -1;
    
    I2C1->CTLR1 |= I2C_CTLR1_START;
    timeout = 100000;
    while(!(I2C1->STAR1 & I2C_STAR1_SB)) if(--timeout == 0) return -2;
    
    I2C1->DATAR = (dev_addr << 1) | 0;
    timeout = 100000;
    while(!(I2C1->STAR1 & I2C_STAR1_ADDR)) if(--timeout == 0) return -3;
    (void)I2C1->STAR1; (void)I2C1->STAR2;
    
    I2C1->DATAR = reg_addr;
    timeout = 100000;
    while(!(I2C1->STAR1 & I2C_STAR1_TXE)) if(--timeout == 0) return -4;
    
    I2C1->CTLR1 |= I2C_CTLR1_START;
    timeout = 100000;
    while(!(I2C1->STAR1 & I2C_STAR1_SB)) if(--timeout == 0) return -5;
    
    I2C1->DATAR = (dev_addr << 1) | 1;
    timeout = 100000;
    while(!(I2C1->STAR1 & I2C_STAR1_ADDR)) if(--timeout == 0) return -6;
    
    I2C1->CTLR1 &= ~I2C_CTLR1_ACK;
    I2C1->CTLR1 |= I2C_CTLR1_STOP;
    (void)I2C1->STAR1; (void)I2C1->STAR2;

    timeout = 100000;
    while(!(I2C1->STAR1 & I2C_STAR1_RXNE)) if(--timeout == 0) return -7;
    
    *data = (uint8_t)I2C1->DATAR;
    return 0;
}

uint16_t AS5600_ReadRawAngle(void) {
    uint8_t high = 0, low = 0;
    if (I2C1_ReadByte(0x36, 0x0E, &high) != 0) return 0xFFFF;
    if (I2C1_ReadByte(0x36, 0x0F, &low) != 0) return 0xFFFF;
    return ((high << 8) | low) & 0x0FFF;
}
#endif

// // ==============================================================================
// // 6. UART DEBUGGING (TEMPORARY)
// // ==============================================================================
// void UART2_Debug_Init(void) {
//     RCC->APB2PCENR |= RCC_APB2Periph_GPIOA;
//     RCC->APB1PCENR |= RCC_APB1Periph_USART2;
    
//     // PA2 as Alternate Function Push-Pull (TX)
//     GPIOA->CFGLR &= ~(0xF << (2 * 4));
//     GPIOA->CFGLR |=  (0xB << (2 * 4)); 
    
//     // Calculate for 115200 Baud on the flat 72MHz APB1 clock
//     USART2->BRR = 72000000 / 115200; 
    
//     // Enable USART and TX
//     USART2->CTLR1 = USART_CTLR1_UE | USART_CTLR1_TE;
// }

// void print_str(const char *str) {
//     while(*str) {
//         while(!(USART2->STATR & USART_STATR_TXE));
//         USART2->DATAR = *str++;
//     }
// }

// void print_int(int32_t num) {
//     char buf[12];
//     int i = 0;
//     if (num == 0) { print_str("0"); return; }
//     if (num < 0)  { print_str("-"); num = -num; }
//     while (num > 0) { buf[i++] = (num % 10) + '0'; num /= 10; }
//     while (i > 0) {
//         while(!(USART2->STATR & USART_STATR_TXE));
//         USART2->DATAR = buf[--i];
//     }
// }