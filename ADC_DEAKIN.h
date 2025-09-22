#pragma once
#include <Arduino.h>
#include <stdint.h>

#ifndef ADC_INPUTCTRL_MUXPOS_PIN0
// On SAMD21, AIN[0] = PA02 = A0
#define ADC_INPUTCTRL_MUXPOS_PIN0 0
#endif

// -------- C driver API (implemented in ADC_DEAKIN.c) --------
#ifdef __cplusplus
extern "C" {
#endif

void     adc_config_clocks_1mhz_gen5(void);
void     adc_config_pinmux_pa02(void);
void     adc_load_factory_calib(void);
void     adc_config_core_common(uint8_t freerun); // 0/1
void     adc_set_input_mux(uint8_t muxpos);       // 0 = AIN0 (PA02)
float    adc_choose_timing_for_fs(uint32_t fs_hz);// returns effective fs (Hz)
void     adc_enable_resrdy_irq(uint8_t en);
void     adc_enable(void);
void     adc_disable(void);
void     adc_clear_flags(void);
void     adc_start_single(void);
uint16_t adc_read_result(void);
uint8_t  adc_flag_resrdy(void);

// Ring buffer helpers (filled in ISR in free-run)
uint8_t  adc_buf_read(uint16_t* out);         // 1 if popped
uint8_t  adc_buf_peek_latest(uint16_t* out);  // 1 if available

#ifdef __cplusplus
}
#endif

// -------- C++ wrapper (thin) --------
class ADC_DEAKIN {
public:
  enum Mode { SINGLE_SHOT = 0, CONTINUOUS = 1 };

  explicit ADC_DEAKIN(uint8_t muxpos = ADC_INPUTCTRL_MUXPOS_PIN0)
  : _muxpos(muxpos), _mode(SINGLE_SHOT), _eff_fs(0.0f) {}

  bool begin(Mode mode, uint32_t fs_hz) {
    _mode = mode;

    adc_config_clocks_1mhz_gen5();
    adc_config_pinmux_pa02();
    adc_load_factory_calib();
    adc_config_core_common(mode == CONTINUOUS ? 1 : 0);
    adc_set_input_mux(_muxpos);

    _eff_fs = adc_choose_timing_for_fs(fs_hz);

    adc_clear_flags();
    adc_enable_resrdy_irq(mode == CONTINUOUS ? 1 : 0);
    adc_enable();
    return true;
  }

  void start() { adc_enable(); }
  void stop()  { adc_disable(); }

  uint16_t readSingleBlocking() {
    adc_clear_flags();
    adc_start_single();
    while (!adc_flag_resrdy()) {}
    return adc_read_result();
  }

  bool getLatest(uint16_t& sample) const {
    uint16_t v; if (adc_buf_peek_latest(&v)) { sample = v; return true; }
    return false;
  }
  bool readFromBuffer(uint16_t& sample) {
    uint16_t v; if (adc_buf_read(&v)) { sample = v; return true; }
    return false;
  }

  float effectiveFs() const { return _eff_fs; }

private:
  uint8_t _muxpos;
  Mode    _mode;
  float   _eff_fs;
};
