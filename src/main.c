/*
 * ESP32 WiFi CSI Radar — Motion Detection Firmware
 * ==================================================
 * This firmware turns an ESP32 into a passive radar that detects
 * human motion using WiFi Channel State Information (CSI).
 *
 * HOW IT WORKS:
 *   1. ESP32 connects to your WiFi router.
 *   2. It continuously pings the gateway + broadcast address.
 *   3. Each received WiFi frame contains CSI data — amplitude &
 *      phase of every OFDM subcarrier.
 *   4. When a person moves between the router and ESP32, the
 *      multipath reflections change, causing CSI fluctuations.
 *   5. CSI data is streamed as CSV over UART (serial) at 921600
 *      baud to a Python visualizer.
 *
 * CSI CAPTURE STRATEGY:
 *   - Promiscuous mode for maximum frame capture
 *   - WiFi power saving disabled for consistent signal
 *   - 20 Hz ICMP ping to gateway + 10 Hz broadcast probe
 *   - All LTF types enabled (LLTF + HTLTF + STBC)
 *
 * OUTPUT FORMAT (25-column CSV over UART at 921600 baud):
 *   CSI_DATA,seq,mac,rssi,rate,sig_mode,mcs,bandwidth,smoothing,
 *   not_sounding,aggregation,stbc,fec_coding,sgi,noise_floor,
 *   ampdu_cnt,channel,secondary_channel,local_timestamp,ant,
 *   sig_len,rx_state,len,first_word,"[i0,q0,i1,q1,...]"
 *
 * REQUIREMENTS:
 *   - ESP32-WROOM-32 (or compatible)
 *   - WiFi router within range
 *   - PlatformIO with ESP-IDF framework
 */

#include <stdio.h>
#include <string.h>
#include <stdlib.h>
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "freertos/event_groups.h"
#include "esp_system.h"
#include "esp_wifi.h"
#include "esp_event.h"
#include "esp_log.h"
#include "nvs_flash.h"
#include "esp_netif.h"
#include "lwip/inet.h"
#include "lwip/sockets.h"
#include "lwip/ip4_addr.h"
#include "ping/ping_sock.h"
#include "esp_mac.h"
#include "esp_rom_sys.h"
#include "esp_timer.h"

static const char *TAG = "csi_radar";

/* ---------- WiFi credentials ---------- */
/* Set your WiFi SSID and Password here, or pass via build flags:
 *   build_flags = -DWIFI_SSID=\"YourNetwork\" -DWIFI_PASS=\"YourPassword\"
 */
#ifndef WIFI_SSID
#define WIFI_SSID "YOUR_WIFI_SSID"
#endif
#ifndef WIFI_PASS
#define WIFI_PASS "YOUR_WIFI_PASSWORD"
#endif

/* ---------- Advanced Configuration ---------- */
#define PING_INTERVAL_MS         50    /* Gateway ping interval: 50ms = 20 Hz CSI rate */
#define PING_TIMEOUT_MS          40    /* Ping timeout, must be < PING_INTERVAL_MS     */
#define PING_DATA_SIZE           32    /* ICMP payload bytes                           */
#define BROADCAST_PROBE_INTERVAL 100   /* Broadcast probe every 100ms = 10 Hz extra    */
#define MAX_RETRY                15    /* Max WiFi reconnection attempts               */

/* ---------- Event group ---------- */
static EventGroupHandle_t s_wifi_event_group;
#define WIFI_CONNECTED_BIT BIT0
#define WIFI_FAIL_BIT      BIT1

static int s_retry_num = 0;

/* ---------- CSI Statistics ---------- */
static volatile int s_csi_count = 0;
static volatile int s_csi_errors = 0;
static bool s_header_printed = false;
static int64_t s_start_time_us = 0;

/* ============================================================
 * WiFi Event Handler
 * Handles STA_START, DISCONNECTED, and GOT_IP events.
 * Implements exponential back-off reconnection.
 * ============================================================ */
static void wifi_event_handler(void *arg, esp_event_base_t event_base,
                               int32_t event_id, void *event_data)
{
    if (event_base == WIFI_EVENT && event_id == WIFI_EVENT_STA_START) {
        ESP_LOGI(TAG, "WiFi STA started, connecting...");
        esp_wifi_connect();
    } else if (event_base == WIFI_EVENT && event_id == WIFI_EVENT_STA_DISCONNECTED) {
        if (s_retry_num < MAX_RETRY) {
            vTaskDelay(pdMS_TO_TICKS(500 * (s_retry_num + 1)));
            esp_wifi_connect();
            s_retry_num++;
            ESP_LOGW(TAG, "Retrying WiFi (%d/%d)...", s_retry_num, MAX_RETRY);
        } else {
            xEventGroupSetBits(s_wifi_event_group, WIFI_FAIL_BIT);
            ESP_LOGE(TAG, "WiFi connection failed after %d retries", MAX_RETRY);
        }
    } else if (event_base == IP_EVENT && event_id == IP_EVENT_STA_GOT_IP) {
        ip_event_got_ip_t *event = (ip_event_got_ip_t *)event_data;
        ESP_LOGI(TAG, "Connected! IP: " IPSTR, IP2STR(&event->ip_info.ip));
        ESP_LOGI(TAG, "Gateway: " IPSTR, IP2STR(&event->ip_info.gw));
        ESP_LOGI(TAG, "Netmask: " IPSTR, IP2STR(&event->ip_info.netmask));
        s_retry_num = 0;
        xEventGroupSetBits(s_wifi_event_group, WIFI_CONNECTED_BIT);
    }
}

/* ============================================================
 * WiFi Station Initialization
 * Configures WiFi in STA mode with settings optimized for CSI:
 *   - Power saving OFF (consistent signal strength)
 *   - 802.11n protocol (enables HT-LTF CSI subcarriers)
 *   - HT20 bandwidth (cleaner per-subcarrier resolution)
 * ============================================================ */
static esp_netif_t *wifi_init_sta(void)
{
    s_wifi_event_group = xEventGroupCreate();
    esp_netif_t *netif = esp_netif_create_default_wifi_sta();

    wifi_init_config_t cfg = WIFI_INIT_CONFIG_DEFAULT();
    ESP_ERROR_CHECK(esp_wifi_init(&cfg));

    ESP_ERROR_CHECK(esp_event_handler_instance_register(
        WIFI_EVENT, ESP_EVENT_ANY_ID, &wifi_event_handler, NULL, NULL));
    ESP_ERROR_CHECK(esp_event_handler_instance_register(
        IP_EVENT, IP_EVENT_STA_GOT_IP, &wifi_event_handler, NULL, NULL));

    wifi_config_t wifi_config = {
        .sta = {
            .ssid = WIFI_SSID,
            .password = WIFI_PASS,
            .threshold.authmode = WIFI_AUTH_WPA2_PSK,
        },
    };

    ESP_ERROR_CHECK(esp_wifi_set_mode(WIFI_MODE_STA));
    ESP_ERROR_CHECK(esp_wifi_set_config(WIFI_IF_STA, &wifi_config));

    /* Critical: Disable WiFi power saving for consistent CSI */
    ESP_ERROR_CHECK(esp_wifi_set_ps(WIFI_PS_NONE));

    /* Set WiFi protocol to 802.11n for HT-LTF CSI */
    ESP_ERROR_CHECK(esp_wifi_set_protocol(WIFI_IF_STA,
        WIFI_PROTOCOL_11B | WIFI_PROTOCOL_11G | WIFI_PROTOCOL_11N));

    /* Set HT20 bandwidth for cleaner subcarrier data */
    ESP_ERROR_CHECK(esp_wifi_set_bandwidth(WIFI_IF_STA, WIFI_BW_HT20));

    ESP_ERROR_CHECK(esp_wifi_start());

    ESP_LOGI(TAG, "Connecting to SSID: %s", WIFI_SSID);

    EventBits_t bits = xEventGroupWaitBits(s_wifi_event_group,
        WIFI_CONNECTED_BIT | WIFI_FAIL_BIT,
        pdFALSE, pdFALSE, pdMS_TO_TICKS(30000));

    if (bits & WIFI_CONNECTED_BIT) {
        ESP_LOGI(TAG, "WiFi connected successfully");
        ESP_ERROR_CHECK(esp_wifi_set_ps(WIFI_PS_NONE));
    } else {
        ESP_LOGE(TAG, "WiFi connection FAILED");
    }

    return netif;
}

/* ============================================================
 * CSI Receive Callback
 * Called by the WiFi driver for every frame with CSI data.
 * Outputs a CSV row with all metadata + raw I/Q samples:
 *   - I/Q pairs represent amplitude & phase per subcarrier
 *   - Data is printed via esp_rom_printf for minimal latency
 * ============================================================ */
static void wifi_csi_rx_cb(void *ctx, wifi_csi_info_t *info)
{
    if (!info || !info->buf || info->len < 2) {
        s_csi_errors++;
        return;
    }

    if (!s_header_printed) {
        esp_rom_printf("type,id,mac,rssi,rate,sig_mode,mcs,bandwidth,smoothing,"
                   "not_sounding,aggregation,stbc,fec_coding,sgi,noise_floor,"
                   "ampdu_cnt,channel,secondary_channel,local_timestamp,ant,"
                   "sig_len,rx_state,len,first_word,data\n");
        s_header_printed = true;
        s_start_time_us = esp_timer_get_time();
    }

    char mac_str[20];
    sprintf(mac_str, "%02x:%02x:%02x:%02x:%02x:%02x",
            info->mac[0], info->mac[1], info->mac[2],
            info->mac[3], info->mac[4], info->mac[5]);

    esp_rom_printf("CSI_DATA,%d,%s,%d,%d,%d,%d,%d,%d,%d,%d,%d,%d,%d,%d,%d,%d,%d,%u,%d,%d,%d,%d,%d,\"[",
               s_csi_count++,
               mac_str,
               info->rx_ctrl.rssi,
               info->rx_ctrl.rate,
               info->rx_ctrl.sig_mode,
               info->rx_ctrl.mcs,
               info->rx_ctrl.cwb,
               info->rx_ctrl.smoothing,
               info->rx_ctrl.not_sounding,
               info->rx_ctrl.aggregation,
               info->rx_ctrl.stbc,
               info->rx_ctrl.fec_coding,
               info->rx_ctrl.sgi,
               info->rx_ctrl.noise_floor,
               info->rx_ctrl.ampdu_cnt,
               info->rx_ctrl.channel,
               info->rx_ctrl.secondary_channel,
               info->rx_ctrl.timestamp,
               info->rx_ctrl.ant,
               info->rx_ctrl.sig_len,
               info->rx_ctrl.rx_state,
               info->len,
               info->first_word_invalid);

    int8_t *buf = (int8_t *)info->buf;
    for (int i = 0; i < info->len; i++) {
        if (i > 0) esp_rom_printf(",");
        esp_rom_printf("%d", buf[i]);
    }
    esp_rom_printf("]\"\n");
}

/* ============================================================
 * Promiscuous Mode Callback
 * Enabling promiscuous mode makes the WiFi driver generate
 * CSI for ALL received frames (not just addressed to us),
 * significantly increasing the CSI sample rate.
 * ============================================================ */
static void wifi_promiscuous_rx_cb(void *buf, wifi_promiscuous_pkt_type_t type)
{
    /* Promiscuous mode triggers CSI callbacks for more frame types */
    (void)buf;
    (void)type;
}

/* ============================================================
 * ICMP Ping Task
 * Sends continuous ICMP echo requests to a target IP.
 * Each ping-reply round trip generates a CSI callback.
 * We ping both the gateway and broadcast address for 2x rate.
 * ============================================================ */
static void ping_success_cb(esp_ping_handle_t hdl, void *args) { }

static void ping_timeout_cb(esp_ping_handle_t hdl, void *args) { }

static void ping_end_cb(esp_ping_handle_t hdl, void *args)
{
    ESP_LOGI(TAG, "Ping session ended, restarting...");
    esp_ping_start(hdl);
}

static esp_ping_handle_t start_ping(esp_ip4_addr_t target_ip, uint32_t interval_ms)
{
    ip_addr_t target_addr;
    memset(&target_addr, 0, sizeof(target_addr));
    target_addr.type = IPADDR_TYPE_V4;
    target_addr.u_addr.ip4.addr = target_ip.addr;

    esp_ping_config_t ping_config = ESP_PING_DEFAULT_CONFIG();
    ping_config.target_addr = target_addr;
    ping_config.interval_ms = interval_ms;
    ping_config.timeout_ms = PING_TIMEOUT_MS;
    ping_config.data_size = PING_DATA_SIZE;
    ping_config.count = 0;
    ping_config.task_stack_size = 4096;
    ping_config.task_prio = 5;

    esp_ping_callbacks_t cbs = {
        .on_ping_success = ping_success_cb,
        .on_ping_timeout = ping_timeout_cb,
        .on_ping_end     = ping_end_cb,
        .cb_args         = NULL,
    };

    esp_ping_handle_t ping_handle = NULL;
    esp_err_t err = esp_ping_new_session(&ping_config, &cbs, &ping_handle);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "Failed to create ping session: %s", esp_err_to_name(err));
        return NULL;
    }
    ESP_ERROR_CHECK(esp_ping_start(ping_handle));

    char ip_str[16];
    esp_ip4addr_ntoa(&target_ip, ip_str, sizeof(ip_str));
    ESP_LOGI(TAG, "Pinging %s every %ums", ip_str, (unsigned)interval_ms);
    return ping_handle;
}

/* ============================================================
 * Statistics Task
 * Logs CSI packet rate and uptime every 5 seconds to the
 * ESP32 console (visible in PlatformIO serial monitor).
 * ============================================================ */
static void stats_task(void *arg)
{
    int prev_count = 0;
    while (1) {
        vTaskDelay(pdMS_TO_TICKS(5000));
        int cur = s_csi_count;
        int rate = (cur - prev_count) / 5;
        int64_t uptime_s = (esp_timer_get_time() - s_start_time_us) / 1000000;
        prev_count = cur;
        ESP_LOGI(TAG, "CSI: %d total | %d/sec | errors: %d | uptime: %llds",
                 cur, rate, s_csi_errors, uptime_s);
    }
}

/* ============================================================
 * Main Entry Point (app_main)
 * 1. Initialize NVS flash, networking, and event loop
 * 2. Connect to WiFi
 * 3. Enable promiscuous mode + CSI collection
 * 4. Start dual-ping tasks (gateway + broadcast)
 * 5. Launch statistics reporting task
 * ============================================================ */
void app_main(void)
{
    ESP_LOGI(TAG, "=== WiFi CSI Advanced Motion Detection v2.0 ===");
    ESP_LOGI(TAG, "High-Sensitivity Radar Firmware");

    /* Initialize NVS */
    esp_err_t ret = nvs_flash_init();
    if (ret == ESP_ERR_NVS_NO_FREE_PAGES || ret == ESP_ERR_NVS_NEW_VERSION_FOUND) {
        ESP_ERROR_CHECK(nvs_flash_erase());
        ret = nvs_flash_init();
    }
    ESP_ERROR_CHECK(ret);

    ESP_ERROR_CHECK(esp_netif_init());
    ESP_ERROR_CHECK(esp_event_loop_create_default());

    /* Connect to WiFi */
    esp_netif_t *netif = wifi_init_sta();

    /* Enable Promiscuous Mode for extra CSI capture */
    ESP_ERROR_CHECK(esp_wifi_set_promiscuous_rx_cb(wifi_promiscuous_rx_cb));
    ESP_ERROR_CHECK(esp_wifi_set_promiscuous(true));
    ESP_LOGI(TAG, "Promiscuous mode ENABLED");

    /* Advanced CSI Configuration */
    wifi_csi_config_t csi_config = {
        .lltf_en           = true,   /* Legacy Long Training Field */
        .htltf_en          = true,   /* HT Long Training Field (11n) */
        .stbc_htltf2_en    = true,   /* STBC HT-LTF2 */
        .ltf_merge_en      = true,   /* Merge LTF for better SNR */
        .channel_filter_en = true,   /* Hardware channel filter */
        .manu_scale        = false,  /* Auto-scale I/Q values */
    };

    ESP_ERROR_CHECK(esp_wifi_set_csi_config(&csi_config));
    ESP_ERROR_CHECK(esp_wifi_set_csi_rx_cb(wifi_csi_rx_cb, NULL));
    ESP_ERROR_CHECK(esp_wifi_set_csi(true));
    ESP_LOGI(TAG, "CSI ENABLED (LLTF+HTLTF+STBC, filter ON, merge ON)");

    /* Get network info */
    esp_netif_ip_info_t ip_info;
    ESP_ERROR_CHECK(esp_netif_get_ip_info(netif, &ip_info));

    /* Primary ping to gateway (20 Hz) */
    start_ping(ip_info.gw, PING_INTERVAL_MS);

    /* Secondary ping to broadcast (10 Hz) for more CSI frames */
    esp_ip4_addr_t broadcast_ip;
    broadcast_ip.addr = (ip_info.ip.addr | ~ip_info.netmask.addr);
    start_ping(broadcast_ip, BROADCAST_PROBE_INTERVAL);

    /* Statistics task */
    xTaskCreate(stats_task, "csi_stats", 2048, NULL, 1, NULL);

    ESP_LOGI(TAG, "System RUNNING — CSI streaming at 921600 baud");
    ESP_LOGI(TAG, "Gateway ping: %dms | Broadcast probe: %dms",
             PING_INTERVAL_MS, BROADCAST_PROBE_INTERVAL);
    ESP_LOGI(TAG, "Move near the ESP32 to see signal changes!");

    while (1) {
        vTaskDelay(pdMS_TO_TICKS(30000));
    }
}
