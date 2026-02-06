#include "adxl335.h"
#include "esp_log.h"

static const char *TAG = "ADXL335";
static adc_oneshot_unit_handle_t s_adc_handle = NULL;
static adxl335_config_t *s_cfg = NULL;

esp_err_t adxl335_init(adxl335_config_t *config)
{
    if (config == NULL) return ESP_ERR_INVALID_ARG;
    
    s_cfg = config;

    // 1. ADC Unit 초기화 (이미 되어있다면 스킵 처리 필요할 수 있음)
    if (s_adc_handle == NULL) {
        adc_oneshot_unit_init_cfg_t init_config = {
            .unit_id = ADC_UNIT_1,
        };
        ESP_ERROR_CHECK(adc_oneshot_new_unit(&init_config, &s_adc_handle));
    }

    // 2. 채널 설정 (보통 11dB 감쇄를 줘야 3.3V까지 측정 가능)
    adc_oneshot_chan_cfg_t config_chan = {
        .bitwidth = ADC_BITWIDTH_DEFAULT,
        .atten = ADC_ATTEN_DB_12, 
    };

    ESP_ERROR_CHECK(adc_oneshot_config_channel(s_adc_handle, s_cfg->x_ch, &config_chan));
    ESP_ERROR_CHECK(adc_oneshot_config_channel(s_adc_handle, s_cfg->y_ch, &config_chan));
    ESP_ERROR_CHECK(adc_oneshot_config_channel(s_adc_handle, s_cfg->z_ch, &config_chan));

    ESP_LOGI(TAG, "Initialized ADXL335 on ADC1");
    return ESP_OK;
}

esp_err_t adxl335_read_raw(int *x, int *y, int *z)
{
    if (s_adc_handle == NULL) return ESP_ERR_INVALID_STATE;

    ESP_ERROR_CHECK(adc_oneshot_read(s_adc_handle, s_cfg->x_ch, x));
    ESP_ERROR_CHECK(adc_oneshot_read(s_adc_handle, s_cfg->y_ch, y));
    ESP_ERROR_CHECK(adc_oneshot_read(s_adc_handle, s_cfg->z_ch, z));

    return ESP_OK;
}

// Raw 값을 g 단위로 변환
static float raw_to_g(int raw, adxl335_axis_cal_t cal) {
    if (cal.scale == 0) return 0.0f; // 0 나누기 방지
    return ((float)raw - cal.offset) / cal.scale;
}

esp_err_t adxl335_read_g(float *x_g, float *y_g, float *z_g)
{
    int rx, ry, rz;
    esp_err_t err = adxl335_read_raw(&rx, &ry, &rz);
    if (err != ESP_OK) return err;

    if (x_g) *x_g = raw_to_g(rx, s_cfg->cal_x);
    if (y_g) *y_g = raw_to_g(ry, s_cfg->cal_y);
    if (z_g) *z_g = raw_to_g(rz, s_cfg->cal_z);

    return ESP_OK;
}

// +1g, -1g 값을 받아서 Offset과 Scale을 계산해서 반환
adxl335_axis_cal_t adxl335_calculate_cal_data(float raw_plus_1g, float raw_minus_1g)
{
    adxl335_axis_cal_t result;
    // Offset = (Max + Min) / 2
    result.offset = (raw_plus_1g + raw_minus_1g) * 0.5f;
    // Scale (Sensitivity) = (Max - Min) / 2 (1g 기준이므로 2g 차이)
    result.scale = (raw_plus_1g - raw_minus_1g) * 0.5f;
    
    return result;
}
