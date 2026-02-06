#ifndef ADXL335_H
#define ADXL335_H

#include "esp_err.h"
#include "esp_adc/adc_oneshot.h"

typedef struct {
    float offset;       
    float scale;        
} adxl335_axis_cal_t;

typedef struct {
    adc_channel_t x_ch;
    adc_channel_t y_ch;
    adc_channel_t z_ch;
    adxl335_axis_cal_t cal_x;
    adxl335_axis_cal_t cal_y;
    adxl335_axis_cal_t cal_z;
} adxl335_config_t;

esp_err_t adxl335_init(adxl335_config_t *config);
esp_err_t adxl335_read_raw(int *x, int *y, int *z);
esp_err_t adxl335_read_g(float *x_g, float *y_g, float *z_g);
adxl335_axis_cal_t adxl335_calculate_cal_data(float raw_plus_1g, float raw_minus_1g);
void apply_high_pass_filter(float raw_x, float raw_y, float raw_z, 
                            float *vib_x, float *vib_y, float *vib_z);

#endif