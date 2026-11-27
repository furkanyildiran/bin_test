/*
 * ESP32-S3 -> Intiface Central (Buttplug) BLE cihazı
 *
 * Cihaz kendini Lovense (LVS-*) olarak tanıtır. Intiface tarama yaptığında
 * cihazı bulur, bağlanır ve TX karakteristiğine metin komutları yazar
 * ("DeviceType;", "Battery;", "Vibrate:10;" ...). Gelen her komut
 * ESP_LOGI ile seri monitöre basılır.
 */
#include <stdio.h>
#include <string.h>
#include <stdlib.h>
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "esp_log.h"
#include "nvs_flash.h"
#include "esp_bt.h"
#include "esp_bt_main.h"
#include "esp_bt_defs.h"
#include "esp_gap_ble_api.h"
#include "esp_gatts_api.h"
#include "esp_gatt_defs.h"
#include "esp_gatt_common_api.h"
#include "driver/ledc.h"

/* ---- Yapılandırma ---- */
#define DEVICE_NAME        "LVS-ESP32"   /* Intiface Lovense eşleşmesi için LVS- ile başlamalı */

/* "DeviceType;" cevabı: <tip>:<firmware>:<mac>;
 * S = Lush (tek motor) -> Intiface "Vibrate:N;" gönderir. */
#define LOVENSE_DEVICE_TYPE_RESP "S:11:0082059AD3BD;"
#define LOVENSE_BATTERY_RESP     "85;"

/* Lovense BLE GATT (16-bit UUID -> 0000fff0-0000-1000-8000-00805f9b34fb) */
#define LOVENSE_SVC_UUID   0xFFF0
#define LOVENSE_RX_UUID    0xFFF1   /* cihaz -> host (notify) */
#define LOVENSE_TX_UUID    0xFFF2   /* host -> cihaz (write)  */

/* ---- PWM çıkışı (LEDC) ----
 * MOTOR_GPIOS: PWM'in çıkacağı pinler. Hepsi aynı timer ve aynı duty ile
 *             birebir aynı (senkron) sinyali verir. Pin eklemek/çıkarmak için
 *             listeyi düzenleyin (en fazla 8). Motoru doğrudan pine BAĞLAMAYIN;
 *             bir MOSFET / motor sürücü (örn. AO3400, IRLZ44N, DRV8833) kullanın.
 * MOTOR_FREQ_HZ: 20 kHz üstü motordan duyulabilir ötme sesini engeller.
 * MOTOR_MIN_DUTY_PCT: Motorlar düşük duty'de dönmeye başlamaz; Vibrate:1
 *             gelince en az bu yüzde uygulanır (0 = kapalı). */
static const gpio_num_t MOTOR_GPIOS[] = { GPIO_NUM_2, GPIO_NUM_4 };
#define MOTOR_COUNT        (sizeof(MOTOR_GPIOS) / sizeof(MOTOR_GPIOS[0]))
#define MOTOR_LEDC_TIMER   LEDC_TIMER_0
#define MOTOR_FREQ_HZ      20000
#define MOTOR_RES          LEDC_TIMER_10_BIT
#define MOTOR_MIN_DUTY_PCT 0
/* MOTOR_INVERT: P-MOSFET gibi ters mantıklı sürücüler için 1 yapın. */
#define MOTOR_INVERT       0

#define APP_ID             0

static const char *TAG = "LVS";

/* ---------------- GATT attribute tablosu ---------------- */
enum {
    IDX_SVC,
    IDX_RX_CHAR,
    IDX_RX_VAL,
    IDX_RX_CCCD,
    IDX_TX_CHAR,
    IDX_TX_VAL,
    IDX_NB,
};

static const uint16_t primary_service_uuid = ESP_GATT_UUID_PRI_SERVICE;
static const uint16_t char_decl_uuid       = ESP_GATT_UUID_CHAR_DECLARE;
static const uint16_t cccd_uuid            = ESP_GATT_UUID_CHAR_CLIENT_CONFIG;
static const uint16_t svc_uuid             = LOVENSE_SVC_UUID;
static const uint16_t rx_uuid              = LOVENSE_RX_UUID;
static const uint16_t tx_uuid              = LOVENSE_TX_UUID;

static const uint8_t prop_rx = ESP_GATT_CHAR_PROP_BIT_READ | ESP_GATT_CHAR_PROP_BIT_NOTIFY;
static const uint8_t prop_tx = ESP_GATT_CHAR_PROP_BIT_WRITE | ESP_GATT_CHAR_PROP_BIT_WRITE_NR;

static uint8_t rx_value[20]   = {0};
static uint8_t cccd_value[2]  = {0x00, 0x00};
static uint8_t tx_value[128]  = {0};

static const esp_gatts_attr_db_t gatt_db[IDX_NB] = {
    [IDX_SVC] = {{ESP_GATT_AUTO_RSP}, {ESP_UUID_LEN_16, (uint8_t *)&primary_service_uuid,
                  ESP_GATT_PERM_READ, sizeof(uint16_t), sizeof(svc_uuid), (uint8_t *)&svc_uuid}},

    /* RX: cihaz -> Intiface (notify) */
    [IDX_RX_CHAR] = {{ESP_GATT_AUTO_RSP}, {ESP_UUID_LEN_16, (uint8_t *)&char_decl_uuid,
                      ESP_GATT_PERM_READ, sizeof(uint8_t), sizeof(uint8_t), (uint8_t *)&prop_rx}},
    [IDX_RX_VAL]  = {{ESP_GATT_AUTO_RSP}, {ESP_UUID_LEN_16, (uint8_t *)&rx_uuid,
                      ESP_GATT_PERM_READ, sizeof(rx_value), sizeof(rx_value), rx_value}},
    [IDX_RX_CCCD] = {{ESP_GATT_AUTO_RSP}, {ESP_UUID_LEN_16, (uint8_t *)&cccd_uuid,
                      ESP_GATT_PERM_READ | ESP_GATT_PERM_WRITE, sizeof(cccd_value),
                      sizeof(cccd_value), cccd_value}},

    /* TX: Intiface -> cihaz (write) */
    [IDX_TX_CHAR] = {{ESP_GATT_AUTO_RSP}, {ESP_UUID_LEN_16, (uint8_t *)&char_decl_uuid,
                      ESP_GATT_PERM_READ, sizeof(uint8_t), sizeof(uint8_t), (uint8_t *)&prop_tx}},
    [IDX_TX_VAL]  = {{ESP_GATT_AUTO_RSP}, {ESP_UUID_LEN_16, (uint8_t *)&tx_uuid,
                      ESP_GATT_PERM_WRITE, sizeof(tx_value), 0, NULL}},
};

static uint16_t handle_table[IDX_NB];
static esp_gatt_if_t g_gatts_if = ESP_GATT_IF_NONE;
static uint16_t g_conn_id = 0;
static bool g_connected = false;
static bool g_notify_enabled = false;

/* ---------------- Motor (LEDC PWM) ---------------- */
#define MOTOR_MAX_DUTY ((1u << MOTOR_RES) - 1)

static bool s_pwm_running = false;

/* Duty'yi pine uygula. 0 ise PWM tamamen durdurulur ve pin LOW'a sabitlenir
 * (MOTOR_INVERT=1 ise GPIO matrisi bunu HIGH yapar = sürücü kapalı). */
static void motor_apply_duty(uint32_t duty)
{
    if (duty == 0) {
        if (s_pwm_running) {
            for (int i = 0; i < MOTOR_COUNT; i++) {
                ESP_ERROR_CHECK(ledc_stop(LEDC_LOW_SPEED_MODE, (ledc_channel_t)i, 0));
            }
            s_pwm_running = false;
        }
    } else {
        for (int i = 0; i < MOTOR_COUNT; i++) {
            ESP_ERROR_CHECK(ledc_set_duty(LEDC_LOW_SPEED_MODE, (ledc_channel_t)i, duty));
            ESP_ERROR_CHECK(ledc_update_duty(LEDC_LOW_SPEED_MODE, (ledc_channel_t)i));
        }
        s_pwm_running = true;
    }
}

static void motor_init(void)
{
    ledc_timer_config_t t = {
        .speed_mode      = LEDC_LOW_SPEED_MODE,
        .duty_resolution = MOTOR_RES,
        .timer_num       = MOTOR_LEDC_TIMER,
        .freq_hz         = MOTOR_FREQ_HZ,
        .clk_cfg         = LEDC_AUTO_CLK,
    };
    ESP_ERROR_CHECK(ledc_timer_config(&t));

    /* Her pin kendi kanalını alır (kanal i = MOTOR_GPIOS[i]), hepsi aynı timer */
    for (int i = 0; i < MOTOR_COUNT; i++) {
        ledc_channel_config_t c = {
            .gpio_num   = MOTOR_GPIOS[i],
            .speed_mode = LEDC_LOW_SPEED_MODE,
            .channel    = (ledc_channel_t)i,
            .timer_sel  = MOTOR_LEDC_TIMER,
            .duty       = 0,
            .hpoint     = 0,
            .flags.output_invert = MOTOR_INVERT,
        };
        ESP_ERROR_CHECK(ledc_channel_config(&c));
        ESP_LOGI(TAG, "PWM hazir: GPIO%d (kanal %d)", MOTOR_GPIOS[i], i);
    }

    /* Başlangıçta PWM kapalı, pinler kesin olarak LOW */
    s_pwm_running = true;
    motor_apply_duty(0);

    ESP_LOGI(TAG, "PWM: %d pin, %lu Hz, %d-bit, invert=%d", (int)MOTOR_COUNT,
             (unsigned long)ledc_get_freq(LEDC_LOW_SPEED_MODE, MOTOR_LEDC_TIMER),
             MOTOR_RES, MOTOR_INVERT);
}

/* speed: 0..20 (Lovense ölçeği) -> PWM duty, anında uygulanır */
static void motor_set_speed(int speed)
{
    if (speed < 0)  speed = 0;
    if (speed > 20) speed = 20;

    const uint32_t min_duty = MOTOR_MAX_DUTY * MOTOR_MIN_DUTY_PCT / 100;
    uint32_t duty = 0;
    if (speed > 0) {
        /* 1..20 -> min_duty..max_duty */
        duty = min_duty + (MOTOR_MAX_DUTY - min_duty) * (uint32_t)speed / 20;
    }
    motor_apply_duty(duty);

    ESP_LOGI(TAG, "PWM: hiz=%d/20 -> duty=%lu/%lu (%%%lu) [%d pin]",
             speed, (unsigned long)duty, (unsigned long)MOTOR_MAX_DUTY,
             (unsigned long)(duty * 100 / MOTOR_MAX_DUTY), (int)MOTOR_COUNT);
}

/* ---------------- Bildirim gönder (RX notify) ---------------- */
static void notify_send(const char *str)
{
    if (!g_connected) return;
    if (!g_notify_enabled) {
        ESP_LOGW(TAG, "Notify henuz acilmadi, yine de gonderiliyor: %s", str);
    }
    esp_err_t rc = esp_ble_gatts_send_indicate(g_gatts_if, g_conn_id,
                                               handle_table[IDX_RX_VAL],
                                               strlen(str), (uint8_t *)str, false);
    if (rc != ESP_OK) {
        ESP_LOGE(TAG, "notify hata: %s", esp_err_to_name(rc));
    } else {
        ESP_LOGI(TAG, "<- Cevap: %s", str);
    }
}

/* ---------------- Tek bir komutu işle ---------------- */
static void handle_one_command(char *cmd)
{
    ESP_LOGI(TAG, "-> Komut: \"%s\"", cmd);

    if (strncmp(cmd, "Vibrate1:", 9) == 0) {
        motor_set_speed(atoi(cmd + 9));
        notify_send("OK;");
    } else if (strncmp(cmd, "Vibrate2:", 9) == 0) {
        ESP_LOGI(TAG, "Motor2 hiz = %d (kullanilmiyor)", atoi(cmd + 9));
        notify_send("OK;");
    } else if (strncmp(cmd, "Vibrate:", 8) == 0) {
        motor_set_speed(atoi(cmd + 8));
        notify_send("OK;");
    } else if (strcmp(cmd, "DeviceType") == 0) {
        notify_send(LOVENSE_DEVICE_TYPE_RESP);
    } else if (strcmp(cmd, "Battery") == 0) {
        notify_send(LOVENSE_BATTERY_RESP);
    } else if (strcmp(cmd, "PowerOff") == 0) {
        motor_set_speed(0);
        notify_send("OK;");
    } else if (strncmp(cmd, "Status:", 7) == 0) {
        notify_send("2;");
    } else {
        ESP_LOGW(TAG, "Bilinmeyen komut");
        notify_send("OK;");   /* Intiface'i bekletmemek için yine OK dön */
    }
}

/* Gelen veri birden fazla ';' ile ayrılmış komut içerebilir */
static void handle_write(const uint8_t *data, uint16_t len)
{
    ESP_LOG_BUFFER_HEX_LEVEL(TAG, data, len, ESP_LOG_DEBUG);

    char buf[129];
    uint16_t n = (len < sizeof(buf) - 1) ? len : (sizeof(buf) - 1);
    memcpy(buf, data, n);
    buf[n] = '\0';

    ESP_LOGI(TAG, "RAW (%u bayt): %s", (unsigned)len, buf);

    char *save = NULL;
    for (char *tok = strtok_r(buf, ";", &save); tok; tok = strtok_r(NULL, ";", &save)) {
        /* baştaki/sondaki boşlukları temizle */
        while (*tok == ' ' || *tok == '\r' || *tok == '\n') tok++;
        char *end = tok + strlen(tok);
        while (end > tok && (end[-1] == ' ' || end[-1] == '\r' || end[-1] == '\n')) *--end = '\0';
        if (*tok) handle_one_command(tok);
    }
}

/* ---------------- GAP (advertising) ---------------- */
/* Bluedroid servis UUID'sini 128-bit (16*n bayt) ister; 16-bit'e kendisi kısaltır.
 * 0000fff0-0000-1000-8000-00805f9b34fb (little-endian) */
static uint8_t adv_svc_uuid[16] = {
    0xfb, 0x34, 0x9b, 0x5f, 0x80, 0x00, 0x00, 0x80,
    0x00, 0x10, 0x00, 0x00,
    LOVENSE_SVC_UUID & 0xFF, LOVENSE_SVC_UUID >> 8, 0x00, 0x00,
};

static esp_ble_adv_data_t adv_data = {
    .set_scan_rsp        = false,
    .include_name        = true,
    .include_txpower     = false,
    .min_interval        = 0x0006,
    .max_interval        = 0x0010,
    .appearance          = 0x00,
    .manufacturer_len    = 0,
    .p_manufacturer_data = NULL,
    .service_data_len    = 0,
    .p_service_data      = NULL,
    .service_uuid_len    = sizeof(adv_svc_uuid),
    .p_service_uuid      = adv_svc_uuid,
    .flag = (ESP_BLE_ADV_FLAG_GEN_DISC | ESP_BLE_ADV_FLAG_BREDR_NOT_SPT),
};

static esp_ble_adv_params_t adv_params = {
    .adv_int_min       = 0x20,
    .adv_int_max       = 0x40,
    .adv_type          = ADV_TYPE_IND,
    .own_addr_type     = BLE_ADDR_TYPE_PUBLIC,
    .channel_map       = ADV_CHNL_ALL,
    .adv_filter_policy = ADV_FILTER_ALLOW_SCAN_ANY_CON_ANY,
};

static void gap_event_handler(esp_gap_ble_cb_event_t event, esp_ble_gap_cb_param_t *param)
{
    switch (event) {
    case ESP_GAP_BLE_ADV_DATA_SET_COMPLETE_EVT:
        ESP_LOGI(TAG, "Adv data ayarlandi (status=%d), advertising baslatiliyor",
                 param->adv_data_cmpl.status);
        {
            esp_err_t e = esp_ble_gap_start_advertising(&adv_params);
            if (e != ESP_OK) ESP_LOGE(TAG, "start_advertising hata: %s", esp_err_to_name(e));
        }
        break;
    case ESP_GAP_BLE_ADV_START_COMPLETE_EVT:
        if (param->adv_start_cmpl.status == ESP_BT_STATUS_SUCCESS) {
            ESP_LOGI(TAG, "Advertising basladi (%s) - Intiface'te 'Start Scanning' yap", DEVICE_NAME);
        } else {
            ESP_LOGE(TAG, "Advertising baslatilamadi: %d", param->adv_start_cmpl.status);
        }
        break;
    case ESP_GAP_BLE_UPDATE_CONN_PARAMS_EVT:
        ESP_LOGI(TAG, "Baglanti parametreleri: int=%d latency=%d timeout=%d",
                 param->update_conn_params.conn_int,
                 param->update_conn_params.latency,
                 param->update_conn_params.timeout);
        break;
    default:
        break;
    }
}

/* ---------------- GATTS ---------------- */
static void gatts_event_handler(esp_gatts_cb_event_t event, esp_gatt_if_t gatts_if,
                                esp_ble_gatts_cb_param_t *param)
{
    switch (event) {
    case ESP_GATTS_REG_EVT:
        if (param->reg.status != ESP_GATT_OK) {
            ESP_LOGE(TAG, "GATT app kayit hatasi: %d", param->reg.status);
            return;
        }
        g_gatts_if = gatts_if;
        ESP_LOGI(TAG, "GATT kayit: if=%d", gatts_if);
        {
            esp_err_t e = esp_ble_gap_set_device_name(DEVICE_NAME);
            if (e != ESP_OK) ESP_LOGE(TAG, "set_device_name hata: %s", esp_err_to_name(e));
            e = esp_ble_gap_config_adv_data(&adv_data);
            if (e != ESP_OK) ESP_LOGE(TAG, "config_adv_data hata: %s", esp_err_to_name(e));
        }
        esp_ble_gatts_create_attr_tab(gatt_db, gatts_if, IDX_NB, 0);
        break;

    case ESP_GATTS_CREAT_ATTR_TAB_EVT:
        if (param->add_attr_tab.status != ESP_GATT_OK || param->add_attr_tab.num_handle != IDX_NB) {
            ESP_LOGE(TAG, "Attribute tablosu olusturulamadi: status=%d num=%d",
                     param->add_attr_tab.status, param->add_attr_tab.num_handle);
            return;
        }
        memcpy(handle_table, param->add_attr_tab.handles, sizeof(handle_table));
        ESP_LOGI(TAG, "Servis hazir: RX(val)=%d CCCD=%d TX(val)=%d",
                 handle_table[IDX_RX_VAL], handle_table[IDX_RX_CCCD], handle_table[IDX_TX_VAL]);
        esp_ble_gatts_start_service(handle_table[IDX_SVC]);
        break;

    case ESP_GATTS_START_EVT:
        ESP_LOGI(TAG, "Servis baslatildi");
        break;

    case ESP_GATTS_CONNECT_EVT:
        g_conn_id = param->connect.conn_id;
        g_connected = true;
        g_notify_enabled = false;
        ESP_LOGI(TAG, "Baglandi: conn_id=%d, adres=" ESP_BD_ADDR_STR,
                 g_conn_id, ESP_BD_ADDR_HEX(param->connect.remote_bda));
        break;

    case ESP_GATTS_DISCONNECT_EVT:
        g_connected = false;
        g_notify_enabled = false;
        ESP_LOGI(TAG, "Baglanti koptu (reason=0x%x), tekrar advertising", param->disconnect.reason);
        motor_set_speed(0);
        esp_ble_gap_start_advertising(&adv_params);
        break;

    case ESP_GATTS_MTU_EVT:
        ESP_LOGI(TAG, "MTU = %d", param->mtu.mtu);
        break;

    case ESP_GATTS_WRITE_EVT:
        if (param->write.is_prep) {
            ESP_LOGW(TAG, "Prepare write desteklenmiyor");
            break;
        }
        if (param->write.handle == handle_table[IDX_RX_CCCD] && param->write.len == 2) {
            uint16_t v = param->write.value[0] | (param->write.value[1] << 8);
            g_notify_enabled = (v & 0x0001) != 0;
            ESP_LOGI(TAG, "Notify %s", g_notify_enabled ? "ACIK" : "KAPALI");
        } else if (param->write.handle == handle_table[IDX_TX_VAL]) {
            handle_write(param->write.value, param->write.len);
        } else {
            ESP_LOGW(TAG, "Bilinmeyen handle'a yazma: %d", param->write.handle);
        }
        break;

    case ESP_GATTS_READ_EVT:
        ESP_LOGI(TAG, "Okuma istegi: handle=%d", param->read.handle);
        break;

    case ESP_GATTS_CONF_EVT:
        if (param->conf.status != ESP_GATT_OK) {
            ESP_LOGW(TAG, "Notify onayi hata: status=%d", param->conf.status);
        }
        break;

    default:
        ESP_LOGI(TAG, "GATTS olay: %d", event);
        break;
    }
}

/* ---------------- BLE başlat ---------------- */
static void ble_init(void)
{
    ESP_ERROR_CHECK(esp_bt_controller_mem_release(ESP_BT_MODE_CLASSIC_BT));

    esp_bt_controller_config_t bt_cfg = BT_CONTROLLER_INIT_CONFIG_DEFAULT();
    ESP_ERROR_CHECK(esp_bt_controller_init(&bt_cfg));
    ESP_ERROR_CHECK(esp_bt_controller_enable(ESP_BT_MODE_BLE));
    ESP_ERROR_CHECK(esp_bluedroid_init());
    ESP_ERROR_CHECK(esp_bluedroid_enable());

    ESP_ERROR_CHECK(esp_ble_gap_register_callback(gap_event_handler));
    ESP_ERROR_CHECK(esp_ble_gatts_register_callback(gatts_event_handler));
    ESP_ERROR_CHECK(esp_ble_gatts_app_register(APP_ID));
    esp_ble_gatt_set_local_mtu(185);
}

void app_main(void)
{
    esp_err_t ret = nvs_flash_init();
    if (ret == ESP_ERR_NVS_NO_FREE_PAGES || ret == ESP_ERR_NVS_NEW_VERSION_FOUND) {
        ESP_ERROR_CHECK(nvs_flash_erase());
        ret = nvs_flash_init();
    }
    ESP_ERROR_CHECK(ret);

    motor_init();
    ble_init();

    while (1) {
        vTaskDelay(pdMS_TO_TICKS(1000));
    }
}
