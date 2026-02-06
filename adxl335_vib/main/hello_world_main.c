#include <stdio.h>
#include <string.h>
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "adxl335.h"

// ====== 사용자 설정 영역 ======
// 미리 구한 값이 있다면 여기에 넣으세요. 없다면 0, 1로 두세요.
#define X_OFFSET 1920.01f
#define X_SCALE  406.845f
#define Y_OFFSET 1860.66f
#define Y_SCALE  407.095f
#define Z_OFFSET 1963.66f
#define Z_SCALE  399.405f

static float gravity_x = 0;
static float gravity_y = 0;
static float gravity_z = 0;

#define CAL_SAMPLES 3000

// ADC 채널 매핑
#define ADC_CH_X ADC_CHANNEL_3
#define ADC_CH_Y ADC_CHANNEL_4
#define ADC_CH_Z ADC_CHANNEL_5

static adxl335_config_t my_adxl_conf;

// 평균값 샘플링 함수
float get_avg_raw_sample(adc_channel_t ch) {
    long long sum = 0;
        int raw;
    // 채널을 하나만 읽기 위해 oneshot read를 직접 호출해도 되지만, 
    // 여기서는 편의상 전체 read 후 필요한 것만 씀 (최적화 가능)
    int rx, ry, rz;
    
    for(int i=0; i<CAL_SAMPLES; i++) {
        adxl335_read_raw(&rx, &ry, &rz);
        if (ch == ADC_CH_X) sum += rx;
        else if (ch == ADC_CH_Y) sum += ry;
        else sum += rz;
        // 너무 빠르면 ADC가 못 따라갈 수 있으니 살짝 딜레이
        esp_rom_delay_us(100); 
    }
    return (float)sum / CAL_SAMPLES;
}

void app_main(void)
{
    // 1. 설정 초기화
    my_adxl_conf.x_ch = ADC_CH_X;
    my_adxl_conf.y_ch = ADC_CH_Y;
    my_adxl_conf.z_ch = ADC_CH_Z;

    // 기본 캘리브레이션 값 적용 (초기값)
    my_adxl_conf.cal_x = (adxl335_axis_cal_t){ .offset = X_OFFSET, .scale = X_SCALE };
    my_adxl_conf.cal_y = (adxl335_axis_cal_t){ .offset = Y_OFFSET, .scale = Y_SCALE };
    my_adxl_conf.cal_z = (adxl335_axis_cal_t){ .offset = Z_OFFSET, .scale = Z_SCALE };

    ESP_ERROR_CHECK(adxl335_init(&my_adxl_conf));

    printf("ADXL335 Started. Type 'cal' to enter calibration mode, or just watch logs.\n");

    adxl335_read_g(&gravity_x, &gravity_y, &gravity_z);
    while(1) {
        float xg, yg, zg;
        float vib_x, vib_y, vib_z;
        int xr, yr, zr;

        adxl335_read_raw(&xr, &yr, &zr);
        adxl335_read_g(&xg, &yg, &zg);
        apply_high_pass_filter(xg, yg, zg, &vib_x, &vib_y, &vib_z);
        

        printf(">x_raw:%d\n",xr);
        printf(">y_raw:%d\n",yr);
        printf(">z_raw:%d\n",zr);
        
        printf(">x_g:%.2f\n",xg);
        printf(">y_g:%.2f\n",yg);
        printf(">z_g:%.2f\n",zg);

        printf(">x_vib:%.2f\n",vib_x);
        printf(">y_vib:%.2f\n",vib_y);
        printf(">z_vib:%.2f\n",vib_z);

    
        vTaskDelay(pdMS_TO_TICKS(100));
        
        // 간단한 입력 체크 (Non-blocking으로 구현하려면 UART ISR 써야하지만, 여기선 개념만)
        // 실제로는 별도 Task에서 UART 입력을 받아 플래그를 세우는 것이 좋습니다.
    }
}

// 캘리브레이션 로직을 실행하고 싶다면 이 함수를 호출 (CLI 커맨드 등으로 연결)
void run_calibration_sequence() {
    float z_plus, z_minus;
    
    printf("=== Z Axis Calibration ===\n");
    printf("Step 1: Place Z axis upwards (+1g). Press Enter...\n");
    getchar(); // UART 입력 대기 (구현 필요)
    
    z_plus = get_avg_raw_sample(ADC_CH_Z);
    printf("Measured Z+ (+1g): %.2f\n", z_plus);

    printf("Step 2: Place Z axis downwards (-1g). Press Enter...\n");
    getchar(); 
    
    z_minus = get_avg_raw_sample(ADC_CH_Z);
    printf("Measured Z- (-1g): %.2f\n", z_minus);

    // 계산
    adxl335_axis_cal_t new_cal = adxl335_calculate_cal_data(z_plus, z_minus);
    
    printf("\n=== Result ===\n");
    printf("Offset: %.2f\n", new_cal.offset);
    printf("Scale : %.2f\n", new_cal.scale);
    printf("Copy these values to your #define area!\n");
    
    // 즉시 적용
    my_adxl_conf.cal_z = new_cal;
}

#define ALPHA 0.9f
void apply_high_pass_filter(float raw_x, float raw_y, float raw_z, 
                            float *vib_x, float *vib_y, float *vib_z)
{
    // 1. 중력(저주파 성분) 발라내기 (Low Pass Filter)
    // 이전 중력값에 90% 가중치, 현재 값에 10% 가중치 -> 급격한 변화는 무시됨
    gravity_x = ALPHA * gravity_x + (1.0f - ALPHA) * raw_x;
    gravity_y = ALPHA * gravity_y + (1.0f - ALPHA) * raw_y;
    gravity_z = ALPHA * gravity_z + (1.0f - ALPHA) * raw_z;

    // 2. 전체에서 중력 빼기 (High Pass Filter)
    // 순수 진동 = 원본 - 중력
    *vib_x = raw_x - gravity_x;
    *vib_y = raw_y - gravity_y;
    *vib_z = raw_z - gravity_z;
}

