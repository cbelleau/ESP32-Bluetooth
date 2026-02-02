#include "esp_bt.h"
#include "esp_bt_main.h"
#include "esp_gap_ble_api.h"
#include "esp_gatts_api.h"
#include "esp_log.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "led_strip.h"
#include "nvs_flash.h"
#include <stdio.h>
#include <string.h>

#define TAG "M5_RGB_BT"

// --- DEL Configuration ---
#define BLINK_GPIO 2
static led_strip_handle_t led_strip;

// --- Paramètres Globaux LED ---
// Par défaut: Vert (R=0, G=255, B=0), Intensité 100% (255)
static uint8_t current_r = 0;
static uint8_t current_g = 255;
static uint8_t current_b = 0;
static uint8_t current_brightness = 50; // On démarre doucement (20%)

typedef enum { APP_STATE_ADVERTISING, APP_STATE_CONNECTED } app_state_t;

static volatile app_state_t app_state = APP_STATE_ADVERTISING;

// --- Bluetooth UUIDs ---
// Service: 000000FF-0000-1000-8000-00805F9B34FB
static uint8_t service_uuid128[16] = {
    0xfb, 0x34, 0x9b, 0x5f, 0x80, 0x00, 0x00, 0x80,
    0x00, 0x10, 0x00, 0x00, 0xFF, 0x00, 0x00, 0x00,
};

// Characteristic: 0000FF01-0000-1000-8000-00805F9B34FB
static uint8_t char_uuid128[16] = {
    0xfb, 0x34, 0x9b, 0x5f, 0x80, 0x00, 0x00, 0x80,
    0x00, 0x10, 0x00, 0x00, 0x01, 0xFF, 0x00, 0x00,
};

static uint16_t service_handle = 0;
static uint16_t char_handle = 0;

// --- GAP Data ---
static esp_ble_adv_data_t adv_data = {
    .set_scan_rsp = false,
    .include_name = true,
    .include_txpower = true,
    .min_interval = 0x0006,
    .max_interval = 0x0010,
    .appearance = 0x00,
    .manufacturer_len = 0,
    .p_manufacturer_data = NULL,
    .service_data_len = 0,
    .p_service_data = NULL,
    .service_uuid_len = 16,
    .p_service_uuid = service_uuid128,
    .flag = (ESP_BLE_ADV_FLAG_GEN_DISC | ESP_BLE_ADV_FLAG_BREDR_NOT_SPT),
};

static esp_ble_adv_params_t adv_params = {
    .adv_int_min = 0x20,
    .adv_int_max = 0x40,
    .adv_type = ADV_TYPE_IND,
    .own_addr_type = BLE_ADDR_TYPE_PUBLIC,
    .channel_map = ADV_CHNL_ALL,
    .adv_filter_policy = ADV_FILTER_ALLOW_SCAN_ANY_CON_ANY,
};

// --- GAP Handler ---
static void gap_event_handler(esp_gap_ble_cb_event_t event,
                              esp_ble_gap_cb_param_t *param) {
  switch (event) {
  case ESP_GAP_BLE_ADV_DATA_SET_COMPLETE_EVT:
    esp_ble_gap_start_advertising(&adv_params);
    break;
  case ESP_GAP_BLE_ADV_START_COMPLETE_EVT:
    if (param->adv_start_cmpl.status != ESP_BT_STATUS_SUCCESS) {
      ESP_LOGE(TAG, "Advertising start failed");
    } else {
      ESP_LOGI(TAG, "Advertising started");
      app_state = APP_STATE_ADVERTISING;
    }
    break;
  case ESP_GAP_BLE_SEC_REQ_EVT:
    ESP_LOGI(TAG, "Security Request - Accepting");
    esp_ble_gap_security_rsp(param->ble_security.ble_req.bd_addr, true);
    break;
  default:
    break;
  }
}

// --- GATTS Handler ---
static void gatts_event_handler(esp_gatts_cb_event_t event,
                                esp_gatt_if_t gatts_if,
                                esp_ble_gatts_cb_param_t *param) {
  switch (event) {
  case ESP_GATTS_REG_EVT: {
    esp_gatt_srvc_id_t service_id;
    service_id.is_primary = true;
    service_id.id.inst_id = 0x00;
    service_id.id.uuid.len = ESP_UUID_LEN_128;
    memcpy(service_id.id.uuid.uuid.uuid128, service_uuid128, ESP_UUID_LEN_128);

    esp_ble_gatts_create_service(gatts_if, &service_id, 16);
    break;
  }
  case ESP_GATTS_CREATE_EVT: {
    ESP_LOGI(TAG, "Service Created, handle %d", param->create.service_handle);
    service_handle = param->create.service_handle;
    esp_ble_gatts_start_service(service_handle); // BACK TO HERE

    esp_bt_uuid_t char_uuid = {0}; // Initialize to zero
    char_uuid.len = ESP_UUID_LEN_128;
    memcpy(char_uuid.uuid.uuid128, char_uuid128, ESP_UUID_LEN_128);

    esp_gatt_char_prop_t property =
        ESP_GATT_CHAR_PROP_BIT_READ | ESP_GATT_CHAR_PROP_BIT_WRITE;
    esp_gatt_perm_t perm = ESP_GATT_PERM_READ | ESP_GATT_PERM_WRITE;

    // Initialiser la valeur (Vert par défaut) pour que la Stack alloue la
    // mémoire
    uint8_t init_val[4] = {0, 255, 0, 50};
    esp_attr_value_t attr_val = {
        .attr_max_len = 4,
        .attr_len = 4,
        .attr_value = init_val,
    };
    esp_attr_control_t control = {.auto_rsp = ESP_GATT_AUTO_RSP};

    esp_err_t add_ret = esp_ble_gatts_add_char(service_handle, &char_uuid, perm,
                                               property, &attr_val, &control);
    if (add_ret) {
      ESP_LOGE(TAG, "add char failed, error code =%x", add_ret);
    }
    break;
  }
  case ESP_GATTS_ADD_CHAR_EVT:
    char_handle = param->add_char.attr_handle;
    ESP_LOGI(TAG, "Characteristic added, handle %d", char_handle);
    break;

  case ESP_GATTS_CONNECT_EVT:
    ESP_LOGI(TAG, "Connected");
    app_state = APP_STATE_CONNECTED;
    // On remet la LED au vert par défaut pour confirmer la connexion
    // current_r = 0; current_g = 255; current_b = 0; current_brightness = 50;
    esp_ble_set_encryption(param->connect.remote_bda,
                           ESP_BLE_SEC_ENCRYPT_NO_MITM);
    break;

  case ESP_GATTS_DISCONNECT_EVT:
    ESP_LOGI(TAG, "Disconnected");
    app_state = APP_STATE_ADVERTISING;
    esp_ble_gap_start_advertising(&adv_params);
    break;

  case ESP_GATTS_WRITE_EVT: {
    ESP_LOGI(TAG, "Write Event len=%d", param->write.len);
    if (param->write.len >= 4) {
      current_r = param->write.value[0];
      current_g = param->write.value[1];
      current_b = param->write.value[2];
      current_brightness = param->write.value[3];
      ESP_LOGI(TAG, "New Color: R%d G%d B%d Brightness%d", current_r, current_g,
               current_b, current_brightness);
    }
    break;
  }
  default:
    break;
  }
}

static void configure_bt_security(void) {
  esp_ble_auth_req_t auth_req = ESP_LE_AUTH_BOND;
  esp_ble_io_cap_t iocap = ESP_IO_CAP_NONE;
  uint8_t key_size = 16;
  uint8_t init_key = ESP_BLE_ENC_KEY_MASK | ESP_BLE_ID_KEY_MASK;
  uint8_t rsp_key = ESP_BLE_ENC_KEY_MASK | ESP_BLE_ID_KEY_MASK;
  uint8_t auth_option = ESP_BLE_ONLY_ACCEPT_SPECIFIED_AUTH_DISABLE;

  esp_ble_gap_set_security_param(ESP_BLE_SM_AUTHEN_REQ_MODE, &auth_req,
                                 sizeof(uint8_t));
  esp_ble_gap_set_security_param(ESP_BLE_SM_IOCAP_MODE, &iocap,
                                 sizeof(uint8_t));
  esp_ble_gap_set_security_param(ESP_BLE_SM_MAX_KEY_SIZE, &key_size,
                                 sizeof(uint8_t));
  esp_ble_gap_set_security_param(ESP_BLE_SM_ONLY_ACCEPT_SPECIFIED_SEC_AUTH,
                                 &auth_option, sizeof(uint8_t));
  esp_ble_gap_set_security_param(ESP_BLE_SM_SET_INIT_KEY, &init_key,
                                 sizeof(uint8_t));
  esp_ble_gap_set_security_param(ESP_BLE_SM_SET_RSP_KEY, &rsp_key,
                                 sizeof(uint8_t));
}

void app_main(void) {
  // 1. Initialisation NVS
  esp_err_t ret = nvs_flash_init();
  if (ret == ESP_ERR_NVS_NO_FREE_PAGES ||
      ret == ESP_ERR_NVS_NEW_VERSION_FOUND) {
    ESP_ERROR_CHECK(nvs_flash_erase());
    ret = nvs_flash_init();
  }
  ESP_ERROR_CHECK(ret);

  // 2. Initialisation LED
  led_strip_config_t strip_config = {
      .strip_gpio_num = BLINK_GPIO,
      .max_leds = 1,
  };
  led_strip_rmt_config_t rmt_config = {
      .resolution_hz = 10 * 1000 * 1000,
      .flags.with_dma = false,
  };
  ESP_ERROR_CHECK(
      led_strip_new_rmt_device(&strip_config, &rmt_config, &led_strip));
  led_strip_clear(led_strip);

  // 3. Initialisation BT Controller + Bluedroid
  ESP_ERROR_CHECK(esp_bt_controller_mem_release(ESP_BT_MODE_CLASSIC_BT));
  esp_bt_controller_config_t bt_cfg = BT_CONTROLLER_INIT_CONFIG_DEFAULT();
  ESP_ERROR_CHECK(esp_bt_controller_init(&bt_cfg));
  ESP_ERROR_CHECK(esp_bt_controller_enable(ESP_BT_MODE_BLE));
  ESP_ERROR_CHECK(esp_bluedroid_init());
  ESP_ERROR_CHECK(esp_bluedroid_enable());

  // 4. Config Security & Callbacks
  configure_bt_security();
  ESP_ERROR_CHECK(esp_ble_gap_register_callback(gap_event_handler));
  ESP_ERROR_CHECK(esp_ble_gatts_register_callback(gatts_event_handler));
  ESP_ERROR_CHECK(esp_ble_gatts_app_register(0));

  // 5. Config Advertising
  esp_ble_gap_set_device_name("Test-ESP32");
  esp_ble_gap_config_adv_data(&adv_data);

  // 6. Main Loop
  while (1) {
    if (app_state == APP_STATE_ADVERTISING) {
      // Clignotement Bleu
      led_strip_set_pixel(led_strip, 0, 0, 0, 50);
      led_strip_refresh(led_strip);
      vTaskDelay(pdMS_TO_TICKS(500));

      led_strip_clear(led_strip);
      led_strip_refresh(led_strip);
      vTaskDelay(pdMS_TO_TICKS(500));
    } else {
      // Connecté : Affiche la couleur stockée avec l'intensité
      // On applique l'intensité manuellement (scaling simple)
      uint32_t r = (uint32_t)current_r * current_brightness / 255;
      uint32_t g = (uint32_t)current_g * current_brightness / 255;
      uint32_t b = (uint32_t)current_b * current_brightness / 255;

      led_strip_set_pixel(led_strip, 0, r, g, b);
      led_strip_refresh(led_strip);
      vTaskDelay(pdMS_TO_TICKS(100));
    }
  }
}
