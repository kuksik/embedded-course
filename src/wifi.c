#include <stdio.h>
#include "esp_wifi.h"
#include "esp_event.h"
#include "esp_netif.h"
#include "nvs_flash.h"
#include "esp_err.h"
#include "wifi.h"
#include "secrets.h"

static volatile bool connected = false;

// ESP-IDF calls this function when something happens with the network
static void on_event(void *arg, esp_event_base_t base, int32_t id, void *data)
{
    if (base == WIFI_EVENT && id == WIFI_EVENT_STA_START) {
        printf("Wi-Fi: start, finding networks\n");
        esp_wifi_scan_start(NULL, false);       // scan first

    } else if (base == WIFI_EVENT && id == WIFI_EVENT_SCAN_DONE) {
        static wifi_ap_record_t ap[20];
        uint16_t n = 20;
        esp_wifi_scan_get_ap_records(&n, ap);
        for (int i = 0; i < n; i++) {
            printf("  [%s] channel %d, signal %d Dbm\n",
                   (char *)ap[i].ssid, ap[i].primary, ap[i].rssi);
        }
        printf("Wi-Fi: connecting to [%s]\n", WIFI_SSID);
        esp_wifi_connect();

    } else if (base == WIFI_EVENT && id == WIFI_EVENT_STA_CONNECTED) {
        printf("Wi-Fi: password approved, waiting IP\n");

    } else if (base == WIFI_EVENT && id == WIFI_EVENT_STA_DISCONNECTED) {
        wifi_event_sta_disconnected_t *e = data;
        connected = false;
        printf("Wi-Fi: rejection, reason %d\n", e->reason);
        esp_wifi_connect();

    } else if (base == IP_EVENT && id == IP_EVENT_STA_GOT_IP) {
        ip_event_got_ip_t *e = data;
        connected = true;
        printf("Wi-Fi: IP " IPSTR "\n", IP2STR(&e->ip_info.ip));
    }
}

void wifi_start(void)
{
    printf("wifi_start \n");
    ESP_ERROR_CHECK(nvs_flash_init());                  // storage, required by Wi-Fi
    ESP_ERROR_CHECK(esp_netif_init());                  // network stack (TCP/IP)
    ESP_ERROR_CHECK(esp_event_loop_create_default());   // event loop
    esp_netif_create_default_wifi_sta();                // network interface

    wifi_init_config_t init = WIFI_INIT_CONFIG_DEFAULT();
    ESP_ERROR_CHECK(esp_wifi_init(&init));              // Wi-Fi driver

    // subscribing to events, like emitter.on(...) in Node.js
    ESP_ERROR_CHECK(esp_event_handler_register(WIFI_EVENT, ESP_EVENT_ANY_ID, on_event, NULL));
    ESP_ERROR_CHECK(esp_event_handler_register(IP_EVENT, IP_EVENT_STA_GOT_IP, on_event, NULL));

    wifi_config_t cfg = {
        .sta = { .ssid = WIFI_SSID, .password = WIFI_PASS },
    };

    ESP_ERROR_CHECK(esp_wifi_set_mode(WIFI_MODE_STA));  // we're a client, not an access point
    ESP_ERROR_CHECK(esp_wifi_set_config(WIFI_IF_STA, &cfg));
    ESP_ERROR_CHECK(esp_wifi_start());
}

bool wifi_is_connected(void)
{
    return connected;
}