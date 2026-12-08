#include <string.h>
#include <stdio.h>
#include <stdlib.h>
#include <stdbool.h>
#include "esp_adc/adc_oneshot.h"
#include "driver/gpio.h"
#include "esp_log.h"
#include "esp_event.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "freertos/queue.h"
#include "freertos/timers.h"
#include "freertos/event_groups.h"
#include <esp_rmaker_core.h>
#include <esp_rmaker_standard_types.h>
#include <esp_rmaker_standard_params.h>
#include <esp_rmaker_standard_devices.h>
#include <esp_rmaker_common_events.h>

/* ---------- Hardware ---------- */
#define WL_PWR_GPIO   GPIO_NUM_4
#define WL_ADC_CH     ADC_CHANNEL_3   /* GPIO3 */
#define LED_G_GPIO    GPIO_NUM_5
#define LED_Y_GPIO    GPIO_NUM_6
#define LED_R_GPIO    GPIO_NUM_7
#define BUZZER_GPIO   GPIO_NUM_10

/* ---------- Calibration and thresholds ---------- */
#define RAW_DRY   5
#define RAW_HALF  900
#define RAW_FULL  1250
static const int RISE_AT[3] = { 20, 50, 75 };
#define HYST 5

typedef enum { RISK_NORMAL, RISK_WATCH, RISK_WARNING, RISK_CRITICAL } risk_t;
static const char *RISK_STR[] = { "Normal", "Watch", "Warning", "Critical" };

/* ---------- RTOS objects ---------- */
#define EV_SAMPLE   BIT0   /* sample timer fired            */
#define EV_SETTLED  BIT1   /* sensor power settle finished  */
#define EV_MQTT     BIT2   /* cloud connection is up        */

typedef enum { MSG_RAW, MSG_SIREN } msg_type_t;
typedef struct { msg_type_t type; int value; } in_msg_t;     /* -> process task */
typedef struct { int pct; risk_t risk; } status_t;           /* -> cloud task   */
typedef struct { int pct; risk_t risk; } alert_t;            /* -> notify task  */

static const char *TAG = "flood";
static EventGroupHandle_t s_ev;
static QueueHandle_t s_q_in;      /* raw readings and siren changes */
static QueueHandle_t s_q_status;  /* length 1, always the latest    */
static QueueHandle_t s_q_alert;   /* alerts must not be lost        */
static TimerHandle_t s_sample_timer, s_settle_timer;

static esp_rmaker_param_t *p_level = NULL;
static esp_rmaker_param_t *p_risk  = NULL;
static volatile bool s_siren_on = true;

/* ---------- Network events: set/clear the cloud flag ---------- */
static void net_event_handler(void *arg, esp_event_base_t base, int32_t id, void *data)
{
    if (base != RMAKER_COMMON_EVENT) return;
    if (id == RMAKER_MQTT_EVENT_CONNECTED) {
        xEventGroupSetBits(s_ev, EV_MQTT);
    } else if (id == RMAKER_MQTT_EVENT_DISCONNECTED) {
        xEventGroupClearBits(s_ev, EV_MQTT);
    }
}

/* ---------- Siren switch (voice and app) ---------- */
static esp_err_t siren_write_cb(const esp_rmaker_device_t *device, const esp_rmaker_param_t *param,
                                const esp_rmaker_param_val_t val, void *priv_data,
                                esp_rmaker_write_ctx_t *ctx)
{
    if (strcmp(esp_rmaker_param_get_name(param), ESP_RMAKER_DEF_POWER_NAME) == 0) {
        s_siren_on = val.val.b;
        ESP_LOGI(TAG, "Siren %s", s_siren_on ? "ON" : "OFF");
        esp_rmaker_param_update_and_report(param, val);
        in_msg_t m = { .type = MSG_SIREN, .value = val.val.b };
        xQueueSend(s_q_in, &m, 0);   /* process task re-applies outputs */
    }
    return ESP_OK;
}

/* Call after esp_rmaker_node_init(), before esp_rmaker_start() */
void water_monitor_init(esp_rmaker_node_t *node)
{
    s_ev       = xEventGroupCreate();
    s_q_in     = xQueueCreate(8, sizeof(in_msg_t));
    s_q_status = xQueueCreate(1, sizeof(status_t));
    s_q_alert  = xQueueCreate(4, sizeof(alert_t));
    ESP_ERROR_CHECK(esp_event_handler_register(RMAKER_COMMON_EVENT, ESP_EVENT_ANY_ID,
                                               &net_event_handler, NULL));

    esp_rmaker_device_t *siren = esp_rmaker_switch_device_create("Flood Alarm", NULL, true);
    esp_rmaker_device_add_cb(siren, siren_write_cb, NULL);
    esp_rmaker_node_add_device(node, siren);

    esp_rmaker_device_t *fm = esp_rmaker_device_create("Flood Monitor", "my.device.flood", NULL);
    esp_rmaker_device_add_param(fm, esp_rmaker_name_param_create(ESP_RMAKER_DEF_NAME_PARAM, "Flood Monitor"));

    p_level = esp_rmaker_param_create("Water Level (%)", "my.param.level",
                                      esp_rmaker_int(0), PROP_FLAG_READ);
    esp_rmaker_param_add_ui_type(p_level, ESP_RMAKER_UI_TEXT);
    esp_rmaker_device_add_param(fm, p_level);
    esp_rmaker_device_assign_primary_param(fm, p_level);

    p_risk = esp_rmaker_param_create("Risk", "my.param.risk",
                                     esp_rmaker_str("Normal"), PROP_FLAG_READ);
    esp_rmaker_param_add_ui_type(p_risk, ESP_RMAKER_UI_TEXT);
    esp_rmaker_device_add_param(fm, p_risk);

    esp_rmaker_node_add_device(node, fm);
}

/* ---------- Pure logic ---------- */
static int level_pct(int raw)
{
    if (raw <= RAW_DRY)  return 0;
    if (raw >= RAW_FULL) return 100;
    if (raw <= RAW_HALF) return (raw - RAW_DRY) * 50 / (RAW_HALF - RAW_DRY);
    return 50 + (raw - RAW_HALF) * 50 / (RAW_FULL - RAW_HALF);
}

static risk_t update_risk(risk_t r, int pct)
{
    while (r < RISK_CRITICAL && pct >= RISE_AT[r]) r++;
    while (r > RISK_NORMAL && pct < RISE_AT[r - 1] - HYST) r--;
    return r;
}

static void set_outputs(risk_t r)
{
    gpio_set_level(LED_G_GPIO,  r == RISK_NORMAL);
    gpio_set_level(LED_Y_GPIO,  r == RISK_WATCH || r == RISK_WARNING);
    gpio_set_level(LED_R_GPIO,  r == RISK_CRITICAL);
    gpio_set_level(BUZZER_GPIO, (r == RISK_CRITICAL) && s_siren_on);
}

/* ---------- Timers (callbacks only set flags) ---------- */
static void sample_timer_cb(TimerHandle_t t) { xEventGroupSetBits(s_ev, EV_SAMPLE); }
static void settle_timer_cb(TimerHandle_t t) { xEventGroupSetBits(s_ev, EV_SETTLED); }

/* ---------- Task 1: sensor ---------- */
static void sensor_task(void *arg)
{
    adc_oneshot_unit_handle_t adc1;
    adc_oneshot_unit_init_cfg_t ucfg = { .unit_id = ADC_UNIT_1 };
    adc_oneshot_new_unit(&ucfg, &adc1);
    adc_oneshot_chan_cfg_t ccfg = { .atten = ADC_ATTEN_DB_12, .bitwidth = ADC_BITWIDTH_DEFAULT };
    adc_oneshot_config_channel(adc1, WL_ADC_CH, &ccfg);

    while (1) {
        xEventGroupWaitBits(s_ev, EV_SAMPLE, pdTRUE, pdFALSE, portMAX_DELAY);

        gpio_set_level(WL_PWR_GPIO, 1);              /* power the probe */
        xTimerStart(s_settle_timer, 0);              /* 50 ms one-shot  */
        xEventGroupWaitBits(s_ev, EV_SETTLED, pdTRUE, pdFALSE, portMAX_DELAY);

        int sum = 0, raw = 0;
        for (int i = 0; i < 16; i++) {
            adc_oneshot_read(adc1, WL_ADC_CH, &raw);
            sum += raw;
        }
        gpio_set_level(WL_PWR_GPIO, 0);              /* cut power (anti-corrosion) */

        in_msg_t m = { .type = MSG_RAW, .value = sum / 16 };
        xQueueSend(s_q_in, &m, 0);
    }
}

/* ---------- Task 2: processing, LEDs and buzzer ---------- */
static void process_task(void *arg)
{
    risk_t risk = RISK_NORMAL;
    int pct = 0;

    while (1) {
        in_msg_t m;
        xQueueReceive(s_q_in, &m, portMAX_DELAY);

        if (m.type == MSG_RAW) {
            pct = level_pct(m.value);
            risk_t prev = risk;
            risk = update_risk(risk, pct);
            ESP_LOGI(TAG, "raw=%d level=%d%% risk=%s", m.value, pct, RISK_STR[risk]);

            status_t st = { .pct = pct, .risk = risk };
            xQueueOverwrite(s_q_status, &st);         /* cloud task gets the latest */

            if (risk > prev && risk >= RISK_WARNING) {
                alert_t a = { .pct = pct, .risk = risk };
                xQueueSend(s_q_alert, &a, 0);
            }
        }
        /* MSG_SIREN and MSG_RAW both end here: refresh the outputs */
        set_outputs(risk);
    }
}

/* ---------- Task 3: cloud updates ---------- */
static void cloud_task(void *arg)
{
    int last_pct = -100;
    int last_risk = -1;

    while (1) {
        xEventGroupWaitBits(s_ev, EV_MQTT, pdFALSE, pdTRUE, portMAX_DELAY);

        status_t st;
        xQueueReceive(s_q_status, &st, portMAX_DELAY);

        if (abs(st.pct - last_pct) >= 2) {
            esp_rmaker_param_update_and_report(p_level, esp_rmaker_int(st.pct));
            last_pct = st.pct;
        }
        if ((int)st.risk != last_risk) {
            esp_rmaker_param_update_and_report(p_risk, esp_rmaker_str(RISK_STR[st.risk]));
            last_risk = st.risk;
        }
    }
}

/* ---------- Task 4: push notifications ---------- */
static void notify_task(void *arg)
{
    while (1) {
        xEventGroupWaitBits(s_ev, EV_MQTT, pdFALSE, pdTRUE, portMAX_DELAY);

        alert_t a;
        xQueueReceive(s_q_alert, &a, portMAX_DELAY);

        char msg[96];
        snprintf(msg, sizeof(msg), "Warning! Flood risk %s - water level %d%%",
                 RISK_STR[a.risk], a.pct);
        ESP_LOGI(TAG, "Alert: %s", msg);
        esp_rmaker_raise_alert(msg);
    }
}

/* Call at the end of app_main() */
void water_monitor_start(void)
{
    gpio_num_t outs[] = { WL_PWR_GPIO, LED_G_GPIO, LED_Y_GPIO, LED_R_GPIO, BUZZER_GPIO };
    for (int i = 0; i < 5; i++) {
        gpio_reset_pin(outs[i]);
        gpio_set_direction(outs[i], GPIO_MODE_OUTPUT);
        gpio_set_level(outs[i], 0);
    }

    s_sample_timer = xTimerCreate("sample", pdMS_TO_TICKS(1000), pdTRUE, NULL, sample_timer_cb);
    s_settle_timer = xTimerCreate("settle", pdMS_TO_TICKS(50),   pdFALSE, NULL, settle_timer_cb);

    xTaskCreate(sensor_task,  "sensor",  3072, NULL, 5, NULL);
    xTaskCreate(process_task, "process", 3072, NULL, 5, NULL);
    xTaskCreate(cloud_task,   "cloud",   4096, NULL, 4, NULL);
    xTaskCreate(notify_task,  "notify",  4096, NULL, 4, NULL);

    xTimerStart(s_sample_timer, 0);

    ESP_LOGI(TAG, "Flood monitor firmware v1.7 started");
}