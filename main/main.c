#include <stdio.h>
#include <string.h>
#include <math.h>

#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

#include "driver/gpio.h"
#include "driver/i2c_master.h"
#include "esp_adc/adc_oneshot.h"
#include "esp_sleep.h"
#include "esp_pm.h"
#include "esp_log.h"
#include "esp_timer.h"
#include "esp_http_client.h"
#include "esp_wifi.h"
#include "esp_event.h"
#include "esp_netif.h"
#include "nvs_flash.h"
#include "esp_sntp.h"
#include <time.h>
#include "driver/rtc_io.h"

/* Wi-Fi */

#define WIFI_SSID          "---"
#define WIFI_PASSWORD      "---"



#define WIFI_CONNECT_TIMEOUT_MS  10000

/* InfluxDB */
#define INFLUXDB_HOST      "http://sr-labor.ddns.net:8881"
#define INFLUXDB_ORG       "362fecc62545b612"
#define INFLUXDB_BUCKET    "irrigation_data"
#define INFLUXDB_TOKEN     "---"

// from line 38, import and secret credentials dont change, for easy paste

// no.6 deep sleep ,dc wifi, disable other wake sources, disble rtc peripherals , rtc fast mem for timing variabes stay functional, turn off crystal clock
// remove i2c devices, delete i2c master bus
// isolate gpios funct
// disconnect powerrail with mosfet


/* ADC */
#define ADC_CHANNEL        ADC_CHANNEL_6   // GPIO7
#define ADC_ATTEN          ADC_ATTEN_DB_12 /* 0–3.3 V */
#define SOIL_MOISTURE_THRESHOLD 45.0

/* I2C */
#define I2C_PORT           I2C_NUM_0
#define I2C_SDA_PIN        GPIO_NUM_8
#define I2C_SCL_PIN        GPIO_NUM_9
#define I2C_FREQ_HZ        400000
#define I2C_SENSOR_ADDR    0x44          
#define I2C_TIMEOUT_MS     100

/* Motor */
#define MOTOR_PIN          GPIO_NUM_1
#define MOTOR_ON_MS        4000   // amt ms to put motor pin high
#define MOTOR_SLEEP_PIN    GPIO_NUM_2

/* HX711 */
#define HX711_DOUT_PIN     GPIO_NUM_12
#define HX711_SCK_PIN      GPIO_NUM_41
#define HX711_GAIN_PULSES  1   /* 1 = ch A gain 128 | 2 = ch B gain 32 | 3 = ch A gain 64 */
#define HX711_SAMPLES      5   /* averaged readings per measurement */

#define HX711_GRAMS_DIVIDER 417.3f 
#define HX711_TARE_RAW 21250


/* Deep sleep */
#define DEEP_SLEEP_SEC 3600 /* 3600  seconds to sleep between cycles - 1 hour*/
#define SENSOR_PWR_GPIO GPIO_NUM_5
#define SENSOR_SETTLE_MS 50

/* Influx Data */
#define DEVICE_ID "ENERGY_MEASUREMENT_TH_LOGIC"

static const char *TAG = "sensor_node";

static i2c_master_bus_handle_t i2c_bus = NULL;
static i2c_master_dev_handle_t i2c_dev = NULL;

static char s_http_response_buf[512];
static int  s_http_response_len = 0;

/* ── Uptime tracking and autosave to rtc memory, GLOBAL rtc vars ─────────────────────────────────── */

static RTC_DATA_ATTR int64_t rtc_t_boot = 0;
static RTC_DATA_ATTR int64_t rtc_t_sensors_done = 0;
static RTC_DATA_ATTR int64_t rtc_t_logic_begin = 0;
static RTC_DATA_ATTR int64_t rtc_t_logic_end = 0;
static RTC_DATA_ATTR int64_t rtc_t_wifi_start = 0;
static RTC_DATA_ATTR int64_t rtc_t_sleep_entry = 0;

static RTC_DATA_ATTR bool rtc_timing_valid   = false;

/* ── Data structures ─────────────────────────────────── */

typedef struct {
    int      adc_raw;
    float    adc_voltage;
    int16_t  i2c_raw;        // T ticks
    float    temperature_c;  
    float    humidity_rh; 
    int32_t  hx711_pre;
} sensor_dataset_t;

typedef struct {
    int32_t  hx711_post;     /* HX711 reading after actuation          */
    uint32_t motor_on_ms;    /* actual HIGH duration in ms             */
} actuation_dataset_t;


/* ── Wi-Fi helpers ───────────────────────────────────── */

static EventGroupHandle_t s_wifi_event_group;
#define WIFI_CONNECTED_BIT BIT0
#define WIFI_FAIL_BIT      BIT1

static void wifi_event_handler(void *arg, esp_event_base_t base,
                                int32_t id, void *data)
{
    if (base == WIFI_EVENT && id == WIFI_EVENT_STA_START) {
        esp_wifi_connect();
    } else if (base == WIFI_EVENT && id == WIFI_EVENT_STA_DISCONNECTED) {
        ESP_LOGW(TAG, "Wi-Fi disconnected");
        xEventGroupSetBits(s_wifi_event_group, WIFI_FAIL_BIT);
    } else if (base == IP_EVENT && id == IP_EVENT_STA_GOT_IP) {
        ip_event_got_ip_t *event = (ip_event_got_ip_t *)data;
        ESP_LOGI(TAG, "Got IP: " IPSTR, IP2STR(&event->ip_info.ip));
        xEventGroupSetBits(s_wifi_event_group, WIFI_CONNECTED_BIT);
    }
}

static esp_err_t wifi_connect(void)
{
    s_wifi_event_group = xEventGroupCreate();

    ESP_ERROR_CHECK(esp_netif_init());
    ESP_ERROR_CHECK(esp_event_loop_create_default());
    esp_netif_create_default_wifi_sta();

    wifi_init_config_t cfg = WIFI_INIT_CONFIG_DEFAULT();
    ESP_ERROR_CHECK(esp_wifi_init(&cfg));

    ESP_ERROR_CHECK(esp_event_handler_register(WIFI_EVENT, ESP_EVENT_ANY_ID,
                                               wifi_event_handler, NULL));
    ESP_ERROR_CHECK(esp_event_handler_register(IP_EVENT, IP_EVENT_STA_GOT_IP,
                                               wifi_event_handler, NULL));

    wifi_config_t wifi_cfg = {
        .sta = {
            .ssid     = WIFI_SSID,
            .password = WIFI_PASSWORD,
        },
    };
    ESP_ERROR_CHECK(esp_wifi_set_mode(WIFI_MODE_STA));
    ESP_ERROR_CHECK(esp_wifi_set_config(WIFI_IF_STA, &wifi_cfg));
    ESP_ERROR_CHECK(esp_wifi_start());

    EventBits_t bits = xEventGroupWaitBits(s_wifi_event_group,
                                           WIFI_CONNECTED_BIT | WIFI_FAIL_BIT,
                                           pdFALSE, pdFALSE,
                                           pdMS_TO_TICKS(WIFI_CONNECT_TIMEOUT_MS));
    if (bits & WIFI_CONNECTED_BIT) {
        return ESP_OK;
    }
    ESP_LOGE(TAG, "Wi-Fi connection failed");
    return ESP_FAIL;
}

static void wifi_disconnect(void)
{
    esp_wifi_stop();
    esp_wifi_deinit();
    esp_event_loop_delete_default();
    vEventGroupDelete(s_wifi_event_group);
}

/* ── ADC ─────────────────────────────────────────────── */

static float soil_raw_to_pct(int raw)
{
    float pct = 218.79f + raw * (-0.0705f); // result of linear regression
    if (pct > 100.0f) pct = 100.0f;
    if (pct <   0.0f) pct =   0.0f;
    return pct;
}

static esp_err_t adc_read(int *raw_out, float *voltage_out) // read pin 7 - soil moisture sensor
{
    adc_oneshot_unit_handle_t adc_handle;
    adc_oneshot_unit_init_cfg_t unit_cfg = {
        .unit_id  = ADC_UNIT_1,
        .ulp_mode = ADC_ULP_MODE_DISABLE,
    };
    ESP_ERROR_CHECK(adc_oneshot_new_unit(&unit_cfg, &adc_handle));

    adc_oneshot_chan_cfg_t chan_cfg = {
        .bitwidth = ADC_BITWIDTH_DEFAULT,  // 13-bit on S2
        .atten    = ADC_ATTEN,
    };
    ESP_ERROR_CHECK(adc_oneshot_config_channel(adc_handle, ADC_CHANNEL, &chan_cfg));

    int raw13;
    ESP_ERROR_CHECK(adc_oneshot_read(adc_handle, ADC_CHANNEL, &raw13));
    adc_oneshot_del_unit(adc_handle);

    *raw_out     = raw13 >> 1;                          // scale to 12-bit (0–4095)
    *voltage_out = (float)(*raw_out) * 3.3f / 4095.0f; // voltage unchanged

    ESP_LOGI(TAG, "ADC raw=%d  voltage=%.3fV", *raw_out, *voltage_out);
    return ESP_OK;
}

/* ── I2C ─────────────────────────────────────────────── */

static esp_err_t i2c_sensor_init(void)
{
    i2c_master_bus_config_t bus_cfg = {
        .i2c_port                    = I2C_PORT,
        .sda_io_num                  = I2C_SDA_PIN,
        .scl_io_num                  = I2C_SCL_PIN,
        .clk_source                  = I2C_CLK_SRC_DEFAULT,
        .glitch_ignore_cnt           = 7,
        .flags.enable_internal_pullup = true,
    };
    ESP_ERROR_CHECK(i2c_new_master_bus(&bus_cfg, &i2c_bus));

    i2c_device_config_t dev_cfg = {
    .dev_addr_length = I2C_ADDR_BIT_LEN_7,
    .device_address  = I2C_SENSOR_ADDR,
    .scl_speed_hz    = I2C_FREQ_HZ,
    .scl_wait_us     = 20000,   // allow up to 20ms clock stretching
};

    esp_err_t ret = i2c_master_bus_add_device(i2c_bus, &dev_cfg, &i2c_dev);

    vTaskDelay(pdMS_TO_TICKS(10));  // SHT40 power-on settling time

    return ret;
}

static esp_err_t i2c_sensor_read(int16_t *t_ticks_out, float *temp_out, float *rh_out)
{
    /* 1. Send measure command (high precision) */
    uint8_t cmd = 0xFD;
    esp_err_t ret = i2c_master_transmit(i2c_dev, &cmd, 1, I2C_TIMEOUT_MS);
    if (ret != ESP_OK) {
        ESP_LOGE(TAG, "SHT40 command write failed: %s", esp_err_to_name(ret));
        return ret;
    }

    /* 2. Wait for measurement (10ms per datasheet, but didnt work originally) */
    vTaskDelay(pdMS_TO_TICKS(15));

    /* 3. Read 6 bytes: [T_MSB, T_LSB, T_CRC, RH_MSB, RH_LSB, RH_CRC] */
    uint8_t buf[6];
    ret = i2c_master_receive(i2c_dev, buf, 6, I2C_TIMEOUT_MS);
    if (ret != ESP_OK) {
        ESP_LOGE(TAG, "SHT40 read failed: %s", esp_err_to_name(ret));
        return ret;
    }

    /* 4. Convert (CRC bytes at index 2 and 5 are skipped) */
    uint16_t t_ticks  = (buf[0] << 8) | buf[1];
    uint16_t rh_ticks = (buf[3] << 8) | buf[4];

    float temp_c = -45.0f + 175.0f * (float)t_ticks  / 65535.0f;
    float rh     =  -6.0f + 125.0f * (float)rh_ticks / 65535.0f;

    if (rh > 100.0f) rh = 100.0f;
    if (rh <   0.0f) rh =   0.0f;

    *t_ticks_out = (int16_t)t_ticks;
    *temp_out    = temp_c;
    *rh_out      = rh;

    ESP_LOGI(TAG, "SHT40  temp=%.2f°C  rh=%.2f%%", temp_c, rh);
    return ESP_OK;
}

/* ── HX711 ───────────────────────────────────────────── */

static void hx711_init(void)
{
    gpio_config_t io = {
        .pin_bit_mask = (1ULL << HX711_SCK_PIN),
        .mode         = GPIO_MODE_OUTPUT,
        .pull_up_en   = GPIO_PULLUP_DISABLE,
        .pull_down_en = GPIO_PULLDOWN_DISABLE,
        .intr_type    = GPIO_INTR_DISABLE,
    };
    gpio_config(&io);

    io.pin_bit_mask = (1ULL << HX711_DOUT_PIN);
    io.mode         = GPIO_MODE_INPUT;
    io.pull_up_en   = GPIO_PULLUP_ENABLE;
    gpio_config(&io);

    gpio_set_level(HX711_SCK_PIN, 0);   /* SCK low = powered on */
}

static bool hx711_is_ready(void)
{
    return gpio_get_level(HX711_DOUT_PIN) == 0;
}

static int32_t hx711_read_raw(void)
{
    TickType_t deadline = xTaskGetTickCount() + pdMS_TO_TICKS(500);
    while (!hx711_is_ready()) {
        if (xTaskGetTickCount() > deadline) {
            ESP_LOGE(TAG, "HX711 timeout");
            return INT32_MIN;
        }
        vTaskDelay(1);
    }

    int32_t value = 0;

    for (int i = 0; i < 24; i++) {
        gpio_set_level(HX711_SCK_PIN, 1);
        esp_rom_delay_us(1);
        value = (value << 1) | gpio_get_level(HX711_DOUT_PIN);
        gpio_set_level(HX711_SCK_PIN, 0);
        esp_rom_delay_us(1);
    }

    /* Gain selection pulses for next reading */
    for (int i = 0; i < HX711_GAIN_PULSES; i++) {
        gpio_set_level(HX711_SCK_PIN, 1);
        esp_rom_delay_us(1);
        gpio_set_level(HX711_SCK_PIN, 0);
        esp_rom_delay_us(1);
    }

    /* Sign extend 24-bit two's complement to 32-bit */
    if (value & 0x800000) {
        value |= (int32_t)0xFF000000;
    }

    ESP_LOGI(TAG, "%d", value);

    return value;
}

static int32_t hx711_read_averaged(int samples)
{
    int64_t sum = 0;
    int     valid = 0;
    for (int i = 0; i < samples; i++) {
        int32_t r = hx711_read_raw();
        if (r != INT32_MIN) {
            sum += r;
            valid++;
        }
    }
    if (valid == 0) return INT32_MIN;
    return (int32_t)(sum / valid);
}

/* ── Motor driver ────────────────────────────────────── */

static void motor_pin_init(void)
{
    gpio_config_t io = {
        .pin_bit_mask = (1ULL << MOTOR_PIN) | (1ULL << MOTOR_SLEEP_PIN),
        .mode         = GPIO_MODE_OUTPUT,
        .pull_up_en   = GPIO_PULLUP_DISABLE,
        .pull_down_en = GPIO_PULLDOWN_ENABLE,
        .intr_type    = GPIO_INTR_DISABLE,
    };
    gpio_config(&io);
    gpio_set_level(MOTOR_SLEEP_PIN, 1);  // pull HIGH to wake the driver
    gpio_set_level(MOTOR_PIN, 0);
}

static uint32_t motor_activate(uint32_t ms)
{
    gpio_set_level(MOTOR_PIN, 1);
    vTaskDelay(pdMS_TO_TICKS(ms));
    gpio_set_level(MOTOR_PIN, 0);
    gpio_set_level(MOTOR_SLEEP_PIN, 0);  // driver back to sleep
    return ms;
}

/* ── InfluxDB upload ──────────────────────────────────── */

/* HTTP event handler  */
static esp_err_t http_event_handler(esp_http_client_event_t *evt)
{
    switch (evt->event_id) {
        case HTTP_EVENT_ERROR:
            ESP_LOGE(TAG, "HTTP error");
            break;
        case HTTP_EVENT_ON_CONNECTED:
            s_http_response_len = 0;
            memset(s_http_response_buf, 0, sizeof(s_http_response_buf));
            break;
        case HTTP_EVENT_ON_DATA:
            if (!esp_http_client_is_chunked_response(evt->client)) {
                int avail    = (int)sizeof(s_http_response_buf) - s_http_response_len - 1;
int copy_len = (int)evt->data_len < avail ? (int)evt->data_len : avail;
                if (copy_len > 0) {
                    memcpy(s_http_response_buf + s_http_response_len, evt->data, copy_len);
                    s_http_response_len += copy_len;
                }
            }
            break;
        default:
            break;
    }
    return ESP_OK;
}

static esp_err_t influx_post(const char *line_protocol)
{
    char url[256];
    snprintf(url, sizeof(url),
             "%s/api/v2/write?org=%s&bucket=%s&precision=s",
             INFLUXDB_HOST, INFLUXDB_ORG, INFLUXDB_BUCKET);

    char auth_header[128];
    snprintf(auth_header, sizeof(auth_header), "Token %s", INFLUXDB_TOKEN);

    esp_http_client_config_t config = {
        .url            = url,
        .method         = HTTP_METHOD_POST,
        .event_handler  = http_event_handler,
        .timeout_ms     = 5000,
        .skip_cert_common_name_check = true, /* set false + add cert for prod */
    };
    esp_http_client_handle_t client = esp_http_client_init(&config);

    esp_http_client_set_header(client, "Authorization", auth_header);
    esp_http_client_set_header(client, "Content-Type", "text/plain; charset=utf-8");
    esp_http_client_set_post_field(client, line_protocol, strlen(line_protocol));

   esp_err_t ret = esp_http_client_perform(client);
    if (ret == ESP_OK) {
        int status = esp_http_client_get_status_code(client);
        if (s_http_response_len > 0) {
            ESP_LOGI(TAG, "InfluxDB response: %s", s_http_response_buf);
        }
        ESP_LOGI(TAG, "InfluxDB HTTP %d", status);
        if (status != 204) {
            ESP_LOGW(TAG, "Unexpected status (expected 204 No Content)");
            ret = ESP_FAIL;
        }
    }
    esp_http_client_cleanup(client);
    return ret;
}

static esp_err_t upload_datasets(const sensor_dataset_t *s,
                                  const actuation_dataset_t *a)
{
    float  load_pre_g  = (float)(s->hx711_pre  - HX711_TARE_RAW) / HX711_GRAMS_DIVIDER;
    float  load_post_g = (float)(a->hx711_post - HX711_TARE_RAW) / HX711_GRAMS_DIVIDER;
    int    water_used  = (int)(load_pre_g - load_post_g);
    float  soil_pct    = soil_raw_to_pct(s->adc_raw);

    char body[640]; // bit more than double, for safety, enough space anyways
    int  offset = 0;

    /* ── pre point ── */
    offset += snprintf(body + offset, sizeof(body) - offset,
        "plant_watering,device=%s,phase=pre "
        "temp_c=%.2f,"
        "humidity_rh=%.2f,"
        "soil_raw=%di,"
        "soil_pct=%.1f,"
        "load_grams=%di\n",
        DEVICE_ID,
        s->temperature_c,
        s->humidity_rh,
        s->adc_raw,
        soil_pct,
        (int)load_pre_g);

    /* ── post point ── */
    offset += snprintf(body + offset, sizeof(body) - offset,
        "plant_watering,device=%s,phase=post "
        "load_grams=%di,"
        "water_used=%di,"
        "pump_used=%di,"
        "pump_ms=%di\n",
        DEVICE_ID,
        (int)load_post_g,
        water_used,
        (a->motor_on_ms > 0) ? 1 : 0,
        (int)a->motor_on_ms);

    /* ── timing point — only if previous cycle data exists ── */
    if (rtc_timing_valid) {
        int prev_sensor_ms = (int)((rtc_t_sensors_done - rtc_t_boot)/ 1000LL); //time to read the pre sensors after booting and initialising
        int prev_pump_and_post_sensor_ms= (int)((rtc_t_wifi_start - rtc_t_logic_end)/1000LL); // activation pump duration + hx711 read
        int prev_logic_ms = (int)((rtc_t_logic_end - rtc_t_logic_begin)/ 1000LL); // time of decision logic
        int prev_wifi_ms = (int)((rtc_t_sleep_entry - rtc_t_wifi_start)/1000LL); // upload time
        int prev_total_awake_ms = (int)((rtc_t_sleep_entry - rtc_t_boot)/1000LL); // total uptime

        offset += snprintf(body + offset, sizeof(body) - offset,
            "plant_watering,device=%s,phase=timing "
            "sensor_ms=%di,"
            "pump_and_post_sensor_ms=%di,"
            "logic_ms=%di,"
            "wifi_ms=%di,"
            "total_awake_ms=%di\n",
            DEVICE_ID,
            prev_sensor_ms,
            prev_pump_and_post_sensor_ms,
            prev_logic_ms,
            prev_wifi_ms,
            prev_total_awake_ms);
    }

    ESP_LOGI(TAG, "Line protocol body:\n%s", body);
    return influx_post(body);
}

/* ── Deep sleep ──────────────────────────────────────── */

static void enter_deep_sleep(uint32_t seconds)
{   
    esp_sleep_disable_wakeup_source(ESP_SLEEP_WAKEUP_ALL); // disable other wake sources
    esp_sleep_pd_config(ESP_PD_DOMAIN_RTC_PERIPH,ESP_PD_OPTION_OFF); // disble rtc peripherals , rtc fast mem for timing variabes stay functional
    esp_sleep_pd_config(ESP_PD_DOMAIN_XTAL,ESP_PD_OPTION_OFF); // turn off crystal clock, only rtc timer for wakeup needed
    ESP_ERROR_CHECK(esp_sleep_enable_timer_wakeup((uint64_t)seconds * 1000000ULL)); // convert to microseconds
    esp_deep_sleep_start();
}
/* ── isolate pins, reduce current draw ──────────────────────────────────────── */
static void isolate_gpios(void)
{
    gpio_pullup_dis(I2C_SDA_PIN);  // SDA
    gpio_pulldown_dis(I2C_SDA_PIN);
    gpio_pullup_dis(I2C_SCL_PIN);  // SCL
    gpio_pulldown_dis(I2C_SCL_PIN);  

    gpio_set_level(MOTOR_PIN, 0);
    gpio_set_level(MOTOR_SLEEP_PIN, 0);  // driver back to sleep
    gpio_hold_en(MOTOR_SLEEP_PIN);
    gpio_set_level(HX711_SCK_PIN, 0);

    /* Isolate all pins exept 5 (MOSFET) */
    for (int i = 0; i <= 21; i++) {
        if (i == SENSOR_PWR_GPIO || i == MOTOR_SLEEP_PIN) continue;
        rtc_gpio_isolate(i);
    }
}

/* ── app_main ─────────────────────────────────────────── */

void app_main(void)
{
    int64_t t_boot = esp_timer_get_time();

    gpio_hold_dis(SENSOR_PWR_GPIO);
    gpio_deep_sleep_hold_dis();

        gpio_config_t cfg = {
        .pin_bit_mask = 1ULL << SENSOR_PWR_GPIO,
        .mode = GPIO_MODE_OUTPUT,
    };

    gpio_config(&cfg);

    gpio_set_level(SENSOR_PWR_GPIO, 0);    // turn ON powerrail through mosfet
    vTaskDelay(pdMS_TO_TICKS(SENSOR_SETTLE_MS)); // delay

// not needed bc directly set in sdkconfig
//     // change processor speed to 80mhz instead 240, energy save
//     ESP_ERROR_CHECK(esp_pm_configure(&(esp_pm_config_t){
//     .max_freq_mhz = 80,
//     .min_freq_mhz = 80,
//     .light_sleep_enable = false,
// }));

    /* ── NVS (required by Wi-Fi) ── */
    esp_err_t nvs_ret = nvs_flash_init();
    if (nvs_ret == ESP_ERR_NVS_NO_FREE_PAGES ||
        nvs_ret == ESP_ERR_NVS_NEW_VERSION_FOUND) {
        ESP_ERROR_CHECK(nvs_flash_erase());
        nvs_ret = nvs_flash_init();
    }
    ESP_ERROR_CHECK(nvs_ret);

    /* ── Peripheral init ── */
    hx711_init();
    motor_pin_init();
    ESP_ERROR_CHECK(i2c_sensor_init());

    /* ── DATASET 1: pre-actuation readings ── */
    sensor_dataset_t sensors = {0};

    ESP_ERROR_CHECK(adc_read(&sensors.adc_raw, &sensors.adc_voltage));
    if (i2c_sensor_read(&sensors.i2c_raw, &sensors.temperature_c, &sensors.humidity_rh) != ESP_OK) {
    ESP_LOGW(TAG, "SHT40 read failed, continuing with zero values");
    sensors.i2c_raw       = 0;
    sensors.temperature_c = 0.0f;
    sensors.humidity_rh   = 0.0f;
}

    sensors.hx711_pre = hx711_read_averaged(HX711_SAMPLES);
    if (sensors.hx711_pre == INT32_MIN) {
        ESP_LOGE(TAG, "HX711 pre-read failed");
    } else {
        ESP_LOGI(TAG, "HX711 pre = %"PRId32, sensors.hx711_pre);
    }

    int64_t t_sensors_done = esp_timer_get_time();

    
    /* ── DATASET 2: post-actuation readings ── */
    actuation_dataset_t actuation = {0};

    int64_t t_logic_begin = esp_timer_get_time();
    int64_t t_logic_end = 0;
        /* ─ THRESHOLD LOGIC ─ THRESHOLD LOGIC ─ THRESHOLD LOGIC ─ THRESHOLD LOGIC ─ THRESHOLD LOGIC ─ THRESHOLD LOGIC ─ THRESHOLD LOGIC ─ THRESHOLD LOGIC   */
    if (soil_raw_to_pct(sensors.adc_raw) <= SOIL_MOISTURE_THRESHOLD) { 
        ESP_LOGI(TAG, "Pump cycle — activating for %d ms", MOTOR_ON_MS);
        t_logic_end = esp_timer_get_time();
        actuation.motor_on_ms = motor_activate(MOTOR_ON_MS);
        actuation.hx711_post  = hx711_read_averaged(HX711_SAMPLES);

    } else {
        t_logic_end = esp_timer_get_time();
        actuation.motor_on_ms = 0;
        actuation.hx711_post  = sensors.hx711_pre;
    }
    /* ── THRESHOLD LOGIC ─ THRESHOLD LOGIC ─ THRESHOLD LOGIC ─ THRESHOLD LOGIC ─ THRESHOLD LOGIC ─ THRESHOLD LOGIC ─ THRESHOLD LOGIC ─ THRESHOLD LOGIC ─ THRESHOLD LOGIC   */

    int64_t t_wifi_start = esp_timer_get_time();

    gpio_set_level(SENSOR_PWR_GPIO, 1); // disable sensors, not needed anymore  
 
    // Hold GPIO state through deep sleep so MOSFET stays off.
    gpio_hold_en(SENSOR_PWR_GPIO);
    gpio_deep_sleep_hold_en();

    /* ── Upload via Wi-Fi ── */
    if (wifi_connect() == ESP_OK) {
        upload_datasets(&sensors, &actuation);
        wifi_disconnect();
    } else {
        ESP_LOGE(TAG, "Skipping upload – no Wi-Fi");
    }

    // save for next wake cycle

    rtc_t_boot         = t_boot;
    rtc_t_sensors_done = t_sensors_done;
    rtc_t_wifi_start   = t_wifi_start;
    rtc_t_logic_begin = t_logic_begin;
    rtc_t_logic_end = t_logic_end;
    rtc_t_sleep_entry  = esp_timer_get_time();
    rtc_timing_valid   = true;

    /* ── Deep sleep ── */
    i2c_master_bus_rm_device(i2c_dev);
    i2c_del_master_bus(i2c_bus);

    isolate_gpios();
    enter_deep_sleep(DEEP_SLEEP_SEC);
}