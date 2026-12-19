#pragma once
#include "Arduino.h"
#define BMP5_OK 0
#define BMP5_E_NULL_PTR -1
#define BMP5_OVERSAMPLING_1X 0
#define BMP5_OVERSAMPLING_8X 3
#define BMP5_ENABLE 1
#define BMP5_DISABLE 0
#define BMP5_ODR_50_HZ 0
#define BMP5_IIR_FILTER_BYPASS 0
#define BMP5_IIR_FILTER_COEFF_1 1
#define BMP5_POWERMODE_NORMAL 1
struct bmp5_sensor_data { float pressure; float temperature; };
struct bmp5_osr_odr_press_config { uint8_t osr_t, osr_p, press_en, odr; };
struct bmp5_iir_config { uint8_t set_iir_t, set_iir_p, shdw_set_iir_t, shdw_set_iir_p, iir_flush_forced_en; };
struct bmp5_osr_odr_eff { uint8_t odr_is_valid; float odr; };
class BMP581 {
 public:
  int8_t beginSPI(uint8_t, uint32_t) { return BMP5_OK; }
  int8_t setOSRMultipliers(bmp5_osr_odr_press_config *) { return BMP5_OK; }
  int8_t setODRFrequency(uint8_t) { return BMP5_OK; }
  int8_t setFilterConfig(bmp5_iir_config *) { return BMP5_OK; }
  int8_t setMode(uint8_t) { return BMP5_OK; }
  int8_t getOSREffective(bmp5_osr_odr_eff *e) { e->odr_is_valid = 1; return BMP5_OK; }
  int8_t getSensorData(bmp5_sensor_data *d);
};
