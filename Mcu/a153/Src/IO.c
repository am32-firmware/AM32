/*
 * IO.c
 *
 *  Created on: 14 Nov 2024
 *      Author: Youri
 */

#include "IO.h"
#include "common.h"

char ic_timer_prescaler = (CPU_FREQUENCY_MHZ / 5);	//Used to detect input type (Dshot300, Dshot600 and PWM400). Divide by 8 is best for MCXA153 at 96MHz CPU
char out_put = 0;
uint8_t buffer_padding = 0;

extern volatile uint32_t gcrnumber;
volatile char sync_dshot = 0;

static void startCrsfDma(void)
{
    // CTIMER only requests DMA on matches. Use each GPIO edge to sample
    // the free-running timer with the same DMA channel used for DShot.
    CTIMER0->MCR = 0;
    resetInputCaptureTimer();
    modifyReg32(&INPUT_PIN_PORT->PCR[INPUT_PIN], PORT_PCR_MUX_MASK,
                PORT_PCR_MUX(0) | PORT_PCR_IBE(1));
    DMA0->CH[DMA_CH_DshotPWM].CH_MUX = 0;
    DMA0->CH[DMA_CH_DshotPWM].CH_MUX = kDma0RequestMuxGpio1PinEventRequest0;
    DMA0->CH[DMA_CH_DshotPWM].TCD_CSR = 0;
    DMA0->CH[DMA_CH_DshotPWM].TCD_SADDR = (uint32_t)&CTIMER0->TC;
    DMA0->CH[DMA_CH_DshotPWM].TCD_SOFF = 0;
    DMA0->CH[DMA_CH_DshotPWM].TCD_ATTR = DMA_TCD_ATTR_SSIZE(2) | DMA_TCD_ATTR_DSIZE(2);
    DMA0->CH[DMA_CH_DshotPWM].TCD_NBYTES_MLOFFNO = 4;
    DMA0->CH[DMA_CH_DshotPWM].TCD_DADDR = (uint32_t)signal_capture.crsf;
    DMA0->CH[DMA_CH_DshotPWM].TCD_DLAST_SGA = -(int32_t)sizeof(signal_capture.crsf);
    DMA0->CH[DMA_CH_DshotPWM].TCD_CITER_ELINKNO = CRSF_EDGES;
    DMA0->CH[DMA_CH_DshotPWM].TCD_BITER_ELINKNO = CRSF_EDGES;
    DMA0->CH[DMA_CH_DshotPWM].CH_CSR = DMA_CH_CSR_ERQ(1);
    INPUT_PIN_GPIO->ICR[INPUT_PIN] = GPIO_ICR_ISF(1) | GPIO_ICR_IRQC(3);
}

void receiveDshotDma()
{
	//Set output variable for state machine
	out_put = 0;

	//Set prescaler
	CTIMER0->PR = ic_timer_prescaler;

	//Disable clearing the timer when capture event occurs
	modifyReg32(&CTIMER0->CTCR, CTIMER_CTCR_ENCC_MASK, 0);
	
	//Disable DMA hardware request
	modifyReg32(&DMA0->CH[DMA_CH_DshotPWM].CH_CSR, DMA_CH_CSR_ERQ_MASK, 0);

	if (buffersize == CRSF_EDGES) {
		startCrsfDma();
		return;
	}

	//Set PWM/Dshot input pin to timer capture/compare input
	//Enable input buffer and disable pull-up/down resistor
	modifyReg32(&INPUT_PIN_PORT->PCR[INPUT_PIN],
			PORT_PCR_MUX_MASK | PORT_PCR_IBE_MASK | PORT_PCR_PE_MASK | PORT_PCR_PS_MASK,
			PORT_PCR_MUX(INPUT_PIN_ALT_FUNC) | PORT_PCR_IBE(1) | PORT_PCR_PE(0) | PORT_PCR_PS(1));

	if (buffersize > 3) {
		//Update Match1 event to correct for possible prescaler changes. Should be around 10us.
		CTIMER0->MR[1] = 1000 / (CTIMER0->PR + 1);

		//Reset timer and enable interrupt on Match1 event
		modifyReg32(&CTIMER0->MCR, CTIMER_MCR_MR1I_MASK | CTIMER_MCR_MR1R_MASK, CTIMER_MCR_MR1I(1));

	} else {
		//Disable interrupt and reset on Match1 event
		modifyReg32(&CTIMER0->MCR, CTIMER_MCR_MR1I_MASK | CTIMER_MCR_MR1R_MASK, 0);
	}

	//Set the major loop count and addresses again to prevent unintended DMA request from CTIMER match register
	//Set current and beginning major loop count to 8
	DMA0->CH[DMA_CH_DshotPWM].TCD_CITER_ELINKNO = DMA_TCD_CITER_ELINKNO_CITER(buffersize / 2);

	//Sets the amount of major loop counts after a DMA transfer completes
	//i.e. the CITER register gets this BITER value after DMA transfer complete
	DMA0->CH[DMA_CH_DshotPWM].TCD_BITER_ELINKNO = DMA_TCD_BITER_ELINKNO_BITER(buffersize / 2);

	//Set last destination address adjustment to -8 bytes * the number of DMA requests before transfer complete
	//Adds this value to the destination address when CITER reaches 0 / DMA transfer is complete
	DMA0->CH[DMA_CH_DshotPWM].TCD_DLAST_SGA = -(8 * (buffersize / 2));

	//Set source address
	DMA0->CH[DMA_CH_DshotPWM].TCD_SADDR = (uint32_t)&CTIMER0->CR[1];

	//Set destination address
	DMA0->CH[DMA_CH_DshotPWM].TCD_DADDR = (uint32_t)&dma_buffer;

	//Resets PWM/Dshot timer to 0.
	resetInputCaptureTimer();

	// Wait for timer to be larger than 0, otherwise DMA request is triggered.
	while (CTIMER0->TC == 0)
	{
		// Do nothing
		__asm volatile ("nop");
	}
	
	//Clear CTimer interrupt request to prevent unwanted DMA triggers
	modifyReg32(&CTIMER0->IR, 0, 0xff);

	//Enable DMA hardware request
	modifyReg32(&DMA0->CH[DMA_CH_DshotPWM].CH_CSR, DMA_CH_CSR_ERQ_MASK, DMA_CH_CSR_ERQ(1));

	//Enable clearing the timer when capture event occurs
	modifyReg32(&CTIMER0->CTCR, CTIMER_CTCR_ENCC_MASK, CTIMER_CTCR_ENCC(1));
}

void sendDshotDma()
{
	//Set output variable for state machine
	out_put = 1;

	//Change Dshot pin to SPI0_SDI with pull-up
	modifyReg32(&INPUT_PIN_PORT->PCR[INPUT_PIN],
			PORT_PCR_MUX_MASK | PORT_PCR_IBE_MASK | PORT_PCR_PE_MASK | PORT_PCR_PS_MASK,
			PORT_PCR_MUX(2) | PORT_PCR_IBE(0) | PORT_PCR_PE(1) | PORT_PCR_PS(1));

	//Functional LPSPI0 clock is 12MHz. To get 5/4 x Dshot bit rate, SPI prescaler should be:
	//Dshot600 => 750kbit => prescaler = 8
	//Dshot300 => 375kbit => prescaler = 16

	//Check if Dshot300
	if (ic_timer_prescaler) {
		//Set transmit prescaler to 16 for Dshot300
		//Set framesize to 21 bits
		modifyReg32(&LPSPI0->TCR,
				LPSPI_TCR_PRESCALE_MASK | LPSPI_TCR_FRAMESZ_MASK,
				LPSPI_TCR_PRESCALE(4) | LPSPI_TCR_FRAMESZ(20) | LPSPI_TCR_RXMSK(1));
	//Is Dshot600
	} else {
		//Set transmit prescaler to 8 for Dshot600
		//Set framesize to 21 bits
		modifyReg32(&LPSPI0->TCR,
				LPSPI_TCR_PRESCALE_MASK | LPSPI_TCR_FRAMESZ_MASK,
				LPSPI_TCR_PRESCALE(3) | LPSPI_TCR_FRAMESZ(20) | LPSPI_TCR_RXMSK(1));
	}

	//Send GCR data to LPSPI FIFO
	LPSPI0->TDR = gcrnumber;
}

uint8_t getInputPinState()
{
	//Set INPUT_PIN to a GPIO pin
	modifyReg32(&INPUT_PIN_PORT->PCR[INPUT_PIN],
			PORT_PCR_MUX_MASK | PORT_PCR_IBE_MASK | PORT_PCR_PE_MASK | PORT_PCR_PS_MASK,
			PORT_PCR_MUX(0) | PORT_PCR_IBE(1) | PORT_PCR_PE(0) | PORT_PCR_PS(1));

	//Read INPUT_PIN value
	uint8_t readPinData = INPUT_PIN_GPIO->PDR[INPUT_PIN];

	//Set PWM/Dshot input pin to timer capture/compare input
	//Enable input buffer and disable pull-up/down resistor
	modifyReg32(&INPUT_PIN_PORT->PCR[INPUT_PIN],
			PORT_PCR_MUX_MASK | PORT_PCR_IBE_MASK | PORT_PCR_PE_MASK | PORT_PCR_PS_MASK,
			PORT_PCR_MUX(INPUT_PIN_ALT_FUNC) | PORT_PCR_IBE(1) | PORT_PCR_PE(0) | PORT_PCR_PS(1));

	return readPinData;
}

void setInputPullDown()
{
	//Enable internal pull-down resistor
	modifyReg32(&INPUT_PIN_PORT->PCR[INPUT_PIN],
			PORT_PCR_PE_MASK | PORT_PCR_PS_MASK,
			PORT_PCR_PE(1) | PORT_PCR_PS(0));
}

void setInputPullUp()
{
	//Enable internal pull-up resistor
	modifyReg32(&INPUT_PIN_PORT->PCR[INPUT_PIN],
			PORT_PCR_PE_MASK | PORT_PCR_PS_MASK,
			PORT_PCR_PE(1) | PORT_PCR_PS(1));
}

void setInputPullNone()
{
	//Disable internal pull resistor
	modifyReg32(&INPUT_PIN_PORT->PCR[INPUT_PIN], PORT_PCR_PE_MASK, 0);
}
