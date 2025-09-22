#include <Arduino.h>
#include <sam.h>
#include <math.h>
#include <stdint.h>

static inline void adc_sync(void) { while (ADC->STATUS.bit.SYNCBUSY); }

// -------- Ring buffer for free-run ISR --------
#ifndef ADC_DEAKIN_BUF_LEN
#define ADC_DEAKIN_BUF_LEN 256
#endif
static volatile uint16_t s_buf[ADC_DEAKIN_BUF_LEN];
static volatile uint16_t s_wr = 0, s_rd = 0;
static volatile uint8_t  s_has_data = 0;

uint8_t adc_buf_read(uint16_t* out) {
  if (!s_has_data || s_rd == s_wr) return 0;
  *out = s_buf[s_rd++];
  if (s_rd >= ADC_DEAKIN_BUF_LEN) s_rd = 0;
  return 1;
}
uint8_t adc_buf_peek_latest(uint16_t* out) {
  if (!s_has_data) return 0;
  uint16_t w = s_wr;
  uint16_t idx = (w == 0) ? (ADC_DEAKIN_BUF_LEN - 1) : (w - 1);
  *out = s_buf[idx];
  return 1;
}

// -------- Clocks: build 1 MHz GCLK5 and route to ADC --------
void adc_config_clocks_1mhz_gen5(void) {
  PM->APBCMASK.reg |= PM_APBCMASK_ADC;

  GCLK->GENDIV.reg  = GCLK_GENDIV_ID(5) | GCLK_GENDIV_DIV(48); // 48MHz/48 = 1MHz
  GCLK->GENCTRL.reg = GCLK_GENCTRL_ID(5) | GCLK_GENCTRL_SRC_DFLL48M | GCLK_GENCTRL_GENEN;
  while (GCLK->STATUS.bit.SYNCBUSY);

  GCLK->CLKCTRL.reg = GCLK_CLKCTRL_ID_ADC | GCLK_CLKCTRL_GEN_GCLK5 | GCLK_CLKCTRL_CLKEN;
  while (GCLK->STATUS.bit.SYNCBUSY);
}

// -------- Pin mux for PA02 (AIN0) --------
void adc_config_pinmux_pa02(void) {
  PORT->Group[0].DIRCLR.reg = (1u << 2);
  PORT->Group[0].PINCFG[2].bit.PMUXEN = 1;
  PORT->Group[0].PMUX[1].bit.PMUXE = PORT_PMUX_PMUXE_B_Val; // Function B = ADC
}

// -------- Load factory calibration --------
void adc_load_factory_calib(void) {
  uint32_t bias =
      (*(uint32_t*)ADC_FUSES_BIASCAL_ADDR & ADC_FUSES_BIASCAL_Msk) >> ADC_FUSES_BIASCAL_Pos;
  uint32_t linearity =
      (*(uint32_t*)ADC_FUSES_LINEARITY_0_ADDR & ADC_FUSES_LINEARITY_0_Msk) >> ADC_FUSES_LINEARITY_0_Pos;
  linearity |= ((*(uint32_t*)ADC_FUSES_LINEARITY_1_ADDR & ADC_FUSES_LINEARITY_1_Msk) >> ADC_FUSES_LINEARITY_1_Pos) << 5;

  ADC->CTRLA.bit.ENABLE = 0; adc_sync();
  ADC->CALIB.bit.BIAS_CAL      = bias & 0x7F;
  ADC->CALIB.bit.LINEARITY_CAL = linearity & 0x7F;
  adc_sync();
}

// -------- Core config (reference, mode, resolution) --------
void adc_config_core_common(uint8_t freerun) {
  ADC->CTRLA.bit.ENABLE = 0; adc_sync();

  // Reference: external AREFA (AREF). On Nano 33 IoT this is 3.3 V.
  ADC->REFCTRL.reg = ADC_REFCTRL_REFSEL_AREFA;
  adc_sync();

  uint16_t ctrlb = ADC_CTRLB_RESSEL_12BIT | ADC_CTRLB_PRESCALER_DIV4;
  if (freerun) ctrlb |= ADC_CTRLB_FREERUN;
  ADC->CTRLB.reg = ctrlb; adc_sync();

  ADC->AVGCTRL.reg = 0; adc_sync();                 // no averaging
  ADC->SAMPCTRL.reg = ADC_SAMPCTRL_SAMPLEN(32); adc_sync(); // sample time (refined later)

  ADC->INTFLAG.reg = ADC_INTFLAG_RESRDY | ADC_INTFLAG_OVERRUN; adc_sync();
}

// -------- Input select --------
void adc_set_input_mux(uint8_t muxpos) {
  ADC->INPUTCTRL.bit.MUXPOS = muxpos;                     // 0 = AIN0 (PA02)
  ADC->INPUTCTRL.bit.MUXNEG = ADC_INPUTCTRL_MUXNEG_GND_Val;
  ADC->INPUTCTRL.bit.GAIN   = ADC_INPUTCTRL_GAIN_1X_Val;
  adc_sync();
}

// -------- Timing chooser to approximate requested fs --------
float adc_choose_timing_for_fs(uint32_t fs_hz) {
  static const uint16_t prescVals[8] = {4,8,16,32,64,128,256,512};
  float best_err = 1e9f;
  uint8_t best_presc_idx = 0;
  uint8_t best_samp = 32;
  float best_fs = 0.0f;
  const float gclk = 1e6f; // 1 MHz

  for (uint8_t p = 0; p < 8; ++p) {
    float f_adc = gclk / prescVals[p];
    for (uint8_t samp = 0; samp <= 63; ++samp) {
      float cycles = 13.0f + (samp + 1); // 12-bit conv + track
      float fs_est = f_adc / cycles;
      float err = fabsf(fs_est - (float)fs_hz);
      if (err < best_err) { best_err = err; best_presc_idx = p; best_samp = samp; best_fs = fs_est; }
    }
  }

  uint16_t ctrlb = ADC->CTRLB.reg;
  ctrlb &= ~ADC_CTRLB_PRESCALER_Msk;
  ctrlb |= (best_presc_idx << ADC_CTRLB_PRESCALER_Pos);
  ADC->CTRLB.reg = ctrlb; adc_sync();

  ADC->SAMPCTRL.reg = ADC_SAMPCTRL_SAMPLEN(best_samp); adc_sync();
  return best_fs;
}

// -------- IRQ enable / control helpers --------
void adc_enable_resrdy_irq(uint8_t en) {
  if (en) { ADC->INTENSET.bit.RESRDY = 1; NVIC_SetPriority(ADC_IRQn, 0); NVIC_EnableIRQ(ADC_IRQn); }
  else    { ADC->INTENCLR.bit.RESRDY = 1; }
}

void adc_enable(void)  { ADC->CTRLA.bit.ENABLE = 1; adc_sync(); }
void adc_disable(void) { ADC->CTRLA.bit.ENABLE = 0; adc_sync(); }
void adc_clear_flags(void) { ADC->INTFLAG.reg = ADC_INTFLAG_RESRDY | ADC_INTFLAG_OVERRUN; adc_sync(); }
void adc_start_single(void) { ADC->SWTRIG.bit.START = 1; adc_sync(); }
uint16_t adc_read_result(void) { return ADC->RESULT.reg; }
uint8_t  adc_flag_resrdy(void) { return (uint8_t)ADC->INTFLAG.bit.RESRDY; }

// -------- ISR (define exactly once, here) --------
void ADC_Handler(void) {
  if (ADC->INTFLAG.bit.RESRDY) {
    uint16_t v = ADC->RESULT.reg; // read clears flag
    s_buf[s_wr++] = v;
    if (s_wr >= ADC_DEAKIN_BUF_LEN) s_wr = 0;
    s_has_data = 1;
  }
}
