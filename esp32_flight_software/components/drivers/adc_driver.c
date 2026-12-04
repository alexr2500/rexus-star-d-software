#include "adc_driver.h"
#include "board_pins.h"
#include "esp_adc/adc_oneshot.h"
#include <stddef.h>

static adc_oneshot_unit_handle_t unit;

esp_err_t adc_driver_init(void)
{
    if (unit != NULL) return ESP_OK;

    const adc_oneshot_unit_init_cfg_t ucfg = {
        .unit_id  = POT_ADC_UNIT,
        .ulp_mode = ADC_ULP_MODE_DISABLE,
    };
    esp_err_t err = adc_oneshot_new_unit(&ucfg, &unit);
    if (err != ESP_OK) {
        unit = NULL;
        return err;
    }

    const adc_oneshot_chan_cfg_t ccfg = {
        .atten    = ADC_ATTEN_DB_12,
        .bitwidth = ADC_BITWIDTH_12,
    };
    err = adc_oneshot_config_channel(unit, POT_ADC_CHANNEL, &ccfg);
    if (err != ESP_OK) {
        (void)adc_oneshot_del_unit(unit);
        unit = NULL;
    }
    return err;
}

esp_err_t adc_driver_read_pot(uint16_t *raw_out)
{
    if (raw_out == NULL) return ESP_ERR_INVALID_ARG;
    if (unit == NULL)    return ESP_ERR_INVALID_STATE;

    uint32_t sum = 0;
    for (int i = 0; i < ADC_POT_SAMPLES; i++) {
        int raw = 0;
        const esp_err_t err = adc_oneshot_read(unit, POT_ADC_CHANNEL, &raw);
        if (err != ESP_OK) return err;
        sum += (uint32_t)raw;
    }

    /* Rounded mean. 16 x 4095 fits a uint32 with room to spare. */
    *raw_out = (uint16_t)((sum + ADC_POT_SAMPLES / 2u) / ADC_POT_SAMPLES);
    return ESP_OK;
}
