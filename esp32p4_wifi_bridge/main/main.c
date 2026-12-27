/*
 * UTi690B Wireless Radiometric Bridge — Waveshare ESP32-P4-WIFI6
 *
 * Bridges the UTi690B thermal camera's High-Speed USB-C CDC-ACM console
 * (1d6b:0106) over Wi-Fi 6 (onboard ESP32-C6 via 4-bit SDIO) to
 * UTi690B Thermal Studio on TCP port 6900, with mDNS + UDP auto-discovery
 * (port 6901) and a 100% bit-exact lossless delta-int8 codec (~2x smaller,
 * ~9.4 Mbps @ 24 FPS).
 */

#include <errno.h>
#include <inttypes.h>
#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>
#include <string.h>
#include <sys/socket.h>
#include <netinet/in.h>
#include <netinet/tcp.h>
#include <arpa/inet.h>
#include <unistd.h>

#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "freertos/event_groups.h"
#include "freertos/semphr.h"

#include "esp_err.h"
#include "esp_event.h"
#include "esp_heap_caps.h"
#include "esp_log.h"
#include "esp_netif.h"
#include "esp_system.h"
#include "esp_timer.h"
#include "esp_wifi.h"
#include "nvs_flash.h"
#include "mdns.h"

#include "usb/usb_host.h"
#include "usb/cdc_acm_host.h"

#include "wifi_secrets.h"

static const char *TAG = "UTi690B_BRIDGE";

/* Camera USB gadget VID/PID (Linux 3.14 Composite Gadget ACM + MS) */
#define UTI_VID                 0x1d6b
#define UTI_PID                 0x0106
#define UTI_CDC_IFACE_IDX       0

/* Camera radiometric frame constants (verified V1.2.28 irayRaw @ 0x0012ce54) */
#define NATIVE_W                192
#define NATIVE_H                256
#define NATIVE_PIXELS           (NATIVE_W * NATIVE_H)   /* 49,152 */
#define RAW_BYTES               (NATIVE_PIXELS * 2)     /* 98,304 */
#define RAW_OFFSET              3668
#define CHUNK_BYTES             102400                  /* 25 * 4096 */
#define CAM_MAGIC               "IRAYF001"
#define CAM_MAGIC_LEN           8
#define CAM_FRAME_LEN           (CAM_MAGIC_LEN + CHUNK_BYTES)

/* Bridge network & wire protocol constants */
#define BRIDGE_TCP_PORT         6900
#define BRIDGE_UDP_BEACON_PORT  6901
#define BRIDGE_MDNS_HOST        "uti690b-bridge"
#define WIRE_MAGIC_DELTA        "IRAYD001"
#define WIRE_MAGIC_STATUS       "IRAYSTAT"

/* Wi-Fi event group */
#define WIFI_CONNECTED_BIT      BIT0
static EventGroupHandle_t s_wifi_events;
static char s_ip_str[32] = "0.0.0.0";

/* USB CDC-ACM state */
static SemaphoreHandle_t s_usb_disc_sem;
static SemaphoreHandle_t s_cdc_tx_mtx;
static cdc_acm_dev_hdl_t s_cdc_dev = NULL;
static volatile bool s_usb_attached = false;
static volatile bool s_cam_logged_in = false;
static volatile bool s_streaming = false;
static volatile bool s_client_connected = false;
static volatile float s_live_fps = 0.0f;

/* Console RX buffer (used during login handshake) */
#define CON_BUF_SIZE 2048
static char s_con_buf[CON_BUF_SIZE];
static size_t s_con_len = 0;
static portMUX_TYPE s_con_mux = portMUX_INITIALIZER_UNLOCKED;

/* Stream assembly buffer (in PSRAM) */
#define RX_ASM_CAP (CAM_FRAME_LEN * 2 + 32768)
static uint8_t *s_rx_asm = NULL;
static size_t s_rx_asm_len = 0;

/* Double-buffered latest raw 192x256 frame (in PSRAM) */
static uint16_t *s_frame_slots[2] = {NULL, NULL};
static volatile int s_latest_slot = 0;
static volatile uint32_t s_frame_seq = 0;
static SemaphoreHandle_t s_frame_mtx = NULL;
static TaskHandle_t s_tcp_task_hdl = NULL;

/* Lossless delta-int8 encoded output buffer (worst case 2 + 3*49152 = 147458 B) */
#define ENC_BUF_CAP (12 + 2 + NATIVE_PIXELS * 3 + 64)
static uint8_t *s_enc_buf = NULL;
static uint16_t *s_tx_frame_copy = NULL;

/* ---------------- Console Helper ---------------- */
static void con_clear(void) {
    portENTER_CRITICAL(&s_con_mux);
    s_con_len = 0;
    s_con_buf[0] = '\0';
    portEXIT_CRITICAL(&s_con_mux);
}

static void con_append(const uint8_t *data, size_t len) {
    portENTER_CRITICAL(&s_con_mux);
    if (len >= CON_BUF_SIZE - 1) {
        data += len - (CON_BUF_SIZE - 1);
        len = CON_BUF_SIZE - 1;
        s_con_len = 0;
    } else if (s_con_len + len >= CON_BUF_SIZE - 1) {
        size_t drop = (s_con_len + len) - (CON_BUF_SIZE - 1);
        memmove(s_con_buf, s_con_buf + drop, s_con_len - drop);
        s_con_len -= drop;
    }
    memcpy(s_con_buf + s_con_len, data, len);
    s_con_len += len;
    s_con_buf[s_con_len] = '\0';
    portEXIT_CRITICAL(&s_con_mux);
}

static bool con_contains(const char *needle) {
    bool found;
    portENTER_CRITICAL(&s_con_mux);
    found = (strstr(s_con_buf, needle) != NULL);
    portEXIT_CRITICAL(&s_con_mux);
    return found;
}

static esp_err_t cdc_send_str(const char *s) {
    if (!s_cdc_dev || !s_usb_attached) return ESP_ERR_INVALID_STATE;
    esp_err_t err = ESP_FAIL;
    if (xSemaphoreTake(s_cdc_tx_mtx, pdMS_TO_TICKS(1000)) == pdTRUE) {
        if (s_cdc_dev && s_usb_attached) {
            err = cdc_acm_host_data_tx_blocking(s_cdc_dev, (const uint8_t *)s, strlen(s), 1000);
        }
        xSemaphoreGive(s_cdc_tx_mtx);
    }
    return err;
}

/* ---------------- Bit-Exact Lossless Delta-Int8 Codec ---------------- */
static size_t encode_delta_u16(const uint16_t *pix, uint8_t *dst) {
    /* First pixel stored verbatim (little-endian uint16) */
    uint16_t prev = pix[0];
    dst[0] = (uint8_t)(prev & 0xFF);
    dst[1] = (uint8_t)(prev >> 8);
    size_t pos = 2;

    for (size_t i = 1; i < NATIVE_PIXELS; i++) {
        uint16_t cur = pix[i];
        int32_t d = (int32_t)cur - (int32_t)prev;
        prev = cur;
        if (d >= -127 && d <= 127) {
            dst[pos++] = (uint8_t)(int8_t)d;
        } else {
            dst[pos++] = 0x80; /* -128 escape */
            dst[pos++] = (uint8_t)(cur & 0xFF);
            dst[pos++] = (uint8_t)(cur >> 8);
        }
    }
    return pos;
}

/* ---------------- USB Frame Parser ---------------- */
static uint8_t *find_magic(uint8_t *hay, size_t hay_len) {
    if (hay_len < CAM_MAGIC_LEN) return NULL;
    uint8_t *p = hay;
    uint8_t *end = hay + hay_len - CAM_MAGIC_LEN + 1;
    while (p < end) {
        uint8_t *m = (uint8_t *)memchr(p, 'I', (size_t)(end - p));
        if (!m) return NULL;
        if (memcmp(m, CAM_MAGIC, CAM_MAGIC_LEN) == 0) return m;
        p = m + 1;
    }
    return NULL;
}

static bool sanity_check_frame(const uint16_t *pix) {
    uint16_t mn = 65535, mx = 0;
    /* Stride-4 sample check (12k pixels) takes < 0.05 ms */
    for (size_t i = 0; i < NATIVE_PIXELS; i += 4) {
        uint16_t v = pix[i];
        if (v < mn) mn = v;
        if (v > mx) mx = v;
    }
    return (mn >= 3000 && mx <= 16000);
}

static void process_stream_bytes(const uint8_t *data, size_t len) {
    static int64_t s_fps_t0 = 0;
    static int s_fps_cnt = 0;

    if (!s_rx_asm) return;
    if (len > RX_ASM_CAP) {
        data += len - RX_ASM_CAP;
        len = RX_ASM_CAP;
        s_rx_asm_len = 0;
    } else if (s_rx_asm_len + len > RX_ASM_CAP) {
        s_rx_asm_len = 0;
    }
    memcpy(s_rx_asm + s_rx_asm_len, data, len);
    s_rx_asm_len += len;

    while (s_rx_asm_len >= CAM_MAGIC_LEN) {
        uint8_t *m = find_magic(s_rx_asm, s_rx_asm_len);
        if (!m) {
            if (s_rx_asm_len > 8) {
                memmove(s_rx_asm, s_rx_asm + s_rx_asm_len - 8, 8);
                s_rx_asm_len = 8;
            }
            break;
        }
        size_t idx = (size_t)(m - s_rx_asm);
        if (idx > 0) {
            memmove(s_rx_asm, m, s_rx_asm_len - idx);
            s_rx_asm_len -= idx;
        }

        /* Check if a newer magic appeared inside an incomplete frame (dropped bytes) */
        size_t search_lim = s_rx_asm_len < CAM_FRAME_LEN ? s_rx_asm_len : CAM_FRAME_LEN;
        if (search_lim > CAM_MAGIC_LEN) {
            uint8_t *next_m = find_magic(s_rx_asm + CAM_MAGIC_LEN, search_lim - CAM_MAGIC_LEN);
            if (next_m) {
                size_t skip = (size_t)(next_m - s_rx_asm);
                memmove(s_rx_asm, next_m, s_rx_asm_len - skip);
                s_rx_asm_len -= skip;
                continue;
            }
        }

        if (s_rx_asm_len < CAM_FRAME_LEN) {
            break;
        }

        const uint16_t *cand = (const uint16_t *)(s_rx_asm + CAM_MAGIC_LEN + RAW_OFFSET);
        if (sanity_check_frame(cand)) {
            int write_slot = 1 - s_latest_slot;
            memcpy(s_frame_slots[write_slot], cand, RAW_BYTES);
            if (xSemaphoreTake(s_frame_mtx, pdMS_TO_TICKS(5)) == pdTRUE) {
                s_latest_slot = write_slot;
                s_frame_seq++;
                xSemaphoreGive(s_frame_mtx);
            }

            if (s_tcp_task_hdl) {
                xTaskNotifyGive(s_tcp_task_hdl);
            }

            s_fps_cnt++;
            int64_t now = esp_timer_get_time();
            if (s_fps_t0 == 0) s_fps_t0 = now;
            if (now - s_fps_t0 >= 2000000) {
                s_live_fps = (float)s_fps_cnt * 1000000.0f / (float)(now - s_fps_t0);
                ESP_LOGI(TAG, "USB RX %.1f FPS (client=%d, IP=%s)", s_live_fps, s_client_connected ? 1 : 0, s_ip_str);
                s_fps_cnt = 0;
                s_fps_t0 = now;
            }
        }

        memmove(s_rx_asm, s_rx_asm + CAM_FRAME_LEN, s_rx_asm_len - CAM_FRAME_LEN);
        s_rx_asm_len -= CAM_FRAME_LEN;
    }
}

/* ---------------- USB Host CDC-ACM Callbacks & Tasks ---------------- */
static bool handle_usb_rx(const uint8_t *data, size_t data_len, void *arg) {
    if (s_streaming) {
        process_stream_bytes(data, data_len);
    } else {
        con_append(data, data_len);
    }
    return true;
}

static void handle_usb_event(const cdc_acm_host_dev_event_data_t *event, void *user_ctx) {
    switch (event->type) {
    case CDC_ACM_HOST_ERROR:
        ESP_LOGE(TAG, "CDC-ACM error: %d", event->data.error);
        break;
    case CDC_ACM_HOST_DEVICE_DISCONNECTED:
        ESP_LOGW(TAG, "UTi690B USB disconnected");
        s_streaming = false;
        s_cam_logged_in = false;
        s_usb_attached = false;
        s_live_fps = 0.0f;
        if (xSemaphoreTake(s_cdc_tx_mtx, pdMS_TO_TICKS(500)) == pdTRUE) {
            s_cdc_dev = NULL;
            xSemaphoreGive(s_cdc_tx_mtx);
        }
        ESP_ERROR_CHECK_WITHOUT_ABORT(cdc_acm_host_close(event->data.cdc_hdl));
        xSemaphoreGive(s_usb_disc_sem);
        break;
    case CDC_ACM_HOST_SERIAL_STATE:
        ESP_LOGD(TAG, "CDC serial state: 0x%04X", event->data.serial_state.val);
        break;
    default:
        break;
    }
}

static void usb_lib_task(void *arg) {
    while (1) {
        uint32_t event_flags = 0;
        usb_host_lib_handle_events(portMAX_DELAY, &event_flags);
        if (event_flags & USB_HOST_LIB_EVENT_FLAGS_NO_CLIENTS) {
            usb_host_device_free_all();
        }
    }
}

static bool wait_console_marker(const char *m1, const char *m2, const char *m3, int timeout_ms) {
    int waited = 0;
    while (waited < timeout_ms && s_usb_attached) {
        if ((m1 && con_contains(m1)) || (m2 && con_contains(m2)) || (m3 && con_contains(m3))) {
            vTaskDelay(pdMS_TO_TICKS(100));
            return true;
        }
        vTaskDelay(pdMS_TO_TICKS(50));
        waited += 50;
    }
    return false;
}

static bool camera_login_console(void) {
    ESP_LOGI(TAG, "Logging into UTi690B USB-C console...");
    con_clear();
    cdc_send_str("\x03\nstty sane 2>/dev/null\n");
    vTaskDelay(pdMS_TO_TICKS(350));

    for (int attempt = 0; attempt < 6 && s_usb_attached; attempt++) {
        con_clear();
        cdc_send_str("\n");
        wait_console_marker("root@UNIT", "login:", "Password:", 1600);
        if (con_contains("root@UNIT")) return true;

        if (con_contains("Password:")) {
            con_clear();
            cdc_send_str("\n");
            wait_console_marker("login:", "root@UNIT", NULL, 2500);
            if (con_contains("root@UNIT")) return true;
        }

        con_clear();
        cdc_send_str("root\n");
        wait_console_marker("Password:", "root@UNIT", NULL, 1800);
        if (con_contains("root@UNIT")) return true;

        if (con_contains("Password:")) {
            con_clear();
            cdc_send_str("uti160e\n");
            wait_console_marker("root@UNIT", "Login incorrect", NULL, 2400);
            if (con_contains("root@UNIT")) return true;
        }
    }
    return false;
}

static void usb_cam_task(void *arg) {
    const cdc_acm_host_device_config_t dev_cfg = {
        .connection_timeout_ms = 2000,
        .out_buffer_size = 512,
        .in_buffer_size = 16384,
        .user_arg = NULL,
        .event_cb = handle_usb_event,
        .data_cb = handle_usb_rx,
    };

    while (1) {
        cdc_acm_dev_hdl_t dev = NULL;
        esp_err_t err = cdc_acm_host_open(UTI_VID, UTI_PID, UTI_CDC_IFACE_IDX, &dev_cfg, &dev);
        if (err != ESP_OK) {
            vTaskDelay(pdMS_TO_TICKS(500));
            continue;
        }

        ESP_LOGI(TAG, "UTi690B attached on High-Speed USB (1d6b:0106)!");
        cdc_acm_host_desc_print(dev);

        if (xSemaphoreTake(s_cdc_tx_mtx, pdMS_TO_TICKS(1000)) == pdTRUE) {
            s_cdc_dev = dev;
            s_usb_attached = true;
            xSemaphoreGive(s_cdc_tx_mtx);
        }

        /* Configure 115200 8N1 & assert DTR so BusyBox getty wakes cleanly */
        cdc_acm_line_coding_t lc = {
            .dwDTERate = 115200,
            .bCharFormat = 0,
            .bParityType = 0,
            .bDataBits = 8,
        };
        cdc_acm_host_line_coding_set(dev, &lc);
        cdc_acm_host_set_control_line_state(dev, true, false);
        vTaskDelay(pdMS_TO_TICKS(300));

        if (camera_login_console()) {
            ESP_LOGI(TAG, "UTi690B root console READY!");
            s_cam_logged_in = true;
        } else {
            ESP_LOGW(TAG, "UTi690B login did not see root@UNIT prompt (will retry if client connects)");
        }

        /* Wait until disconnected, retrying login if needed while attached */
        while (s_usb_attached) {
            if (xSemaphoreTake(s_usb_disc_sem, pdMS_TO_TICKS(2000)) == pdTRUE) {
                break;
            }
            if (s_usb_attached && !s_cam_logged_in && !s_streaming) {
                if (camera_login_console()) {
                    ESP_LOGI(TAG, "UTi690B root console READY (retry)!");
                    s_cam_logged_in = true;
                }
            }
        }
        vTaskDelay(pdMS_TO_TICKS(400));
    }
}

/* ---------------- Wi-Fi + mDNS + UDP Auto-Discovery ---------------- */
static void wifi_event_handler(void *arg, esp_event_base_t base, int32_t id, void *data) {
    if (base == WIFI_EVENT && id == WIFI_EVENT_STA_START) {
        esp_wifi_connect();
    } else if (base == WIFI_EVENT && id == WIFI_EVENT_STA_DISCONNECTED) {
        xEventGroupClearBits(s_wifi_events, WIFI_CONNECTED_BIT);
        snprintf(s_ip_str, sizeof(s_ip_str), "0.0.0.0");
        ESP_LOGW(TAG, "Wi-Fi disconnected — reconnecting...");
        vTaskDelay(pdMS_TO_TICKS(1000));
        esp_wifi_connect();
    } else if (base == IP_EVENT && id == IP_EVENT_STA_GOT_IP) {
        ip_event_got_ip_t *ev = (ip_event_got_ip_t *)data;
        snprintf(s_ip_str, sizeof(s_ip_str), IPSTR, IP2STR(&ev->ip_info.ip));
        ESP_LOGI(TAG, "Wi-Fi connected! IP: %s (TCP :%d, mDNS %s.local)", s_ip_str, BRIDGE_TCP_PORT, BRIDGE_MDNS_HOST);
        xEventGroupSetBits(s_wifi_events, WIFI_CONNECTED_BIT);
    }
}

static void start_wifi_and_mdns(void) {
    s_wifi_events = xEventGroupCreate();
    ESP_ERROR_CHECK(esp_netif_init());
    ESP_ERROR_CHECK(esp_event_loop_create_default());
    esp_netif_create_default_wifi_sta();

    wifi_init_config_t cfg = WIFI_INIT_CONFIG_DEFAULT();
    ESP_ERROR_CHECK(esp_wifi_init(&cfg));

    ESP_ERROR_CHECK(esp_event_handler_register(WIFI_EVENT, ESP_EVENT_ANY_ID, &wifi_event_handler, NULL));
    ESP_ERROR_CHECK(esp_event_handler_register(IP_EVENT, IP_EVENT_STA_GOT_IP, &wifi_event_handler, NULL));

    wifi_config_t wcfg = {0};
    strncpy((char *)wcfg.sta.ssid, WIFI_SSID, sizeof(wcfg.sta.ssid) - 1);
    strncpy((char *)wcfg.sta.password, WIFI_PASS, sizeof(wcfg.sta.password) - 1);
    wcfg.sta.threshold.authmode = WIFI_AUTH_WPA2_PSK;
    wcfg.sta.pmf_cfg.capable = true;
    wcfg.sta.pmf_cfg.required = false;

    ESP_ERROR_CHECK(esp_wifi_set_mode(WIFI_MODE_STA));
    ESP_ERROR_CHECK(esp_wifi_set_config(WIFI_IF_STA, &wcfg));
    ESP_ERROR_CHECK(esp_wifi_start());
    ESP_ERROR_CHECK(esp_wifi_set_ps(WIFI_PS_NONE));

    /* mDNS advertisement */
    if (mdns_init() == ESP_OK) {
        mdns_hostname_set(BRIDGE_MDNS_HOST);
        mdns_instance_name_set("UTi690B Thermal P4 Wi-Fi Bridge");
        mdns_service_add("UTi690B Thermal Bridge", "_uti690b", "_tcp", BRIDGE_TCP_PORT, NULL, 0);
        ESP_LOGI(TAG, "mDNS registered: %s.local (_uti690b._tcp:%d)", BRIDGE_MDNS_HOST, BRIDGE_TCP_PORT);
    }
}

static void udp_beacon_task(void *arg) {
    int sock = -1;
    struct sockaddr_in bcast = {
        .sin_family = AF_INET,
        .sin_port = htons(BRIDGE_UDP_BEACON_PORT),
        .sin_addr.s_addr = htonl(INADDR_BROADCAST),
    };
    char msg[220];

    while (1) {
        xEventGroupWaitBits(s_wifi_events, WIFI_CONNECTED_BIT, pdFALSE, pdTRUE, portMAX_DELAY);
        if (sock < 0) {
            sock = socket(AF_INET, SOCK_DGRAM, IPPROTO_UDP);
            if (sock >= 0) {
                int yes = 1;
                setsockopt(sock, SOL_SOCKET, SO_BROADCAST, &yes, sizeof(yes));
            }
        }
        if (sock >= 0) {
            int n = snprintf(msg, sizeof(msg),
                "{\"name\":\"UTi690B-P4-Bridge\",\"ip\":\"%s\",\"port\":%d,\"usb\":%d,\"cam\":%d,\"fps\":%.1f,\"codec\":\"IRAYD001\"}",
                s_ip_str, BRIDGE_TCP_PORT, s_usb_attached ? 1 : 0, s_cam_logged_in ? 1 : 0, s_live_fps);
            sendto(sock, msg, n, 0, (struct sockaddr *)&bcast, sizeof(bcast));
        }
        vTaskDelay(pdMS_TO_TICKS(1500));
    }
}

/* ---------------- TCP Radiometric Streamer Server ---------------- */
static bool send_all_tcp(int sock, const uint8_t *buf, size_t len) {
    size_t sent = 0;
    while (sent < len) {
        ssize_t r = send(sock, buf + sent, len - sent, 0);
        if (r <= 0) {
            if (r < 0 && (errno == EINTR || errno == EAGAIN || errno == EWOULDBLOCK)) {
                vTaskDelay(pdMS_TO_TICKS(2));
                continue;
            }
            return false;
        }
        sent += (size_t)r;
    }
    return true;
}

static bool send_status_pkt(int sock, const char *status_text) {
    uint8_t hdr[12];
    uint32_t slen = (uint32_t)strlen(status_text);
    memcpy(hdr, WIRE_MAGIC_STATUS, 8);
    hdr[8]  = (uint8_t)(slen & 0xFF);
    hdr[9]  = (uint8_t)((slen >> 8) & 0xFF);
    hdr[10] = (uint8_t)((slen >> 16) & 0xFF);
    hdr[11] = (uint8_t)((slen >> 24) & 0xFF);
    return send_all_tcp(sock, hdr, 12) && send_all_tcp(sock, (const uint8_t *)status_text, slen);
}

static void tcp_server_task(void *arg) {
    s_tcp_task_hdl = xTaskGetCurrentTaskHandle();
    xEventGroupWaitBits(s_wifi_events, WIFI_CONNECTED_BIT, pdFALSE, pdTRUE, portMAX_DELAY);

    int listen_fd = socket(AF_INET, SOCK_STREAM, IPPROTO_IP);
    int opt = 1;
    setsockopt(listen_fd, SOL_SOCKET, SO_REUSEADDR, &opt, sizeof(opt));

    struct sockaddr_in addr = {
        .sin_family = AF_INET,
        .sin_port = htons(BRIDGE_TCP_PORT),
        .sin_addr.s_addr = htonl(INADDR_ANY),
    };
    ESP_ERROR_CHECK(bind(listen_fd, (struct sockaddr *)&addr, sizeof(addr)) == 0 ? ESP_OK : ESP_FAIL);
    ESP_ERROR_CHECK(listen(listen_fd, 2) == 0 ? ESP_OK : ESP_FAIL);
    ESP_LOGI(TAG, "TCP radiometric server listening on %s:%d", s_ip_str, BRIDGE_TCP_PORT);

    while (1) {
        struct sockaddr_in cli_addr;
        socklen_t cli_len = sizeof(cli_addr);
        int cli = accept(listen_fd, (struct sockaddr *)&cli_addr, &cli_len);
        if (cli < 0) {
            vTaskDelay(pdMS_TO_TICKS(100));
            continue;
        }

        int nodelay = 1;
        int sndbuf = 65536;
        struct timeval tv = { .tv_sec = 3, .tv_usec = 0 };
        setsockopt(cli, IPPROTO_TCP, TCP_NODELAY, &nodelay, sizeof(nodelay));
        setsockopt(cli, SOL_SOCKET, SO_SNDBUF, &sndbuf, sizeof(sndbuf));
        setsockopt(cli, SOL_SOCKET, SO_SNDTIMEO, &tv, sizeof(tv));

        char cli_ip[32];
        inet_ntop(AF_INET, &cli_addr.sin_addr, cli_ip, sizeof(cli_ip));
        ESP_LOGI(TAG, "Thermal Studio client connected from %s", cli_ip);
        s_client_connected = true;

        bool started_cam_stream = false;
        uint32_t last_sent_seq = s_frame_seq;
        int64_t last_status_us = 0;

        while (1) {
            /* Start camera stream once UTi690B is attached & logged in */
            if (!started_cam_stream && s_usb_attached && s_cam_logged_in) {
                s_rx_asm_len = 0;
                s_streaming = true;
                cdc_send_str("/etc/rc.d/iray_stream.sh 0\n");
                started_cam_stream = true;
                ESP_LOGI(TAG, "Started UTi690B iray_stream.sh for wireless client");
                if (!send_status_pkt(cli, "Streaming live over ESP32-P4 Wi-Fi 6 (lossless delta-int8)")) {
                    break;
                }
            }

            if (!s_usb_attached || !s_cam_logged_in) {
                started_cam_stream = false;
                s_streaming = false;
                int64_t now = esp_timer_get_time();
                if (now - last_status_us > 1000000) {
                    last_status_us = now;
                    const char *msg = s_usb_attached
                        ? "ESP32-P4 connected — logging into UTi690B USB-C console..."
                        : "ESP32-P4 Wi-Fi ready — plug UTi690B into P4 USB-OTG (USB Disk mode)...";
                    if (!send_status_pkt(cli, msg)) break;
                }
                vTaskDelay(pdMS_TO_TICKS(100));
                continue;
            }

            /* Wait for next frame notification (up to 500 ms so we notice disconnects) */
            ulTaskNotifyTake(pdTRUE, pdMS_TO_TICKS(500));

            uint32_t cur_seq = last_sent_seq;
            if (xSemaphoreTake(s_frame_mtx, pdMS_TO_TICKS(50)) == pdTRUE) {
                cur_seq = s_frame_seq;
                if (cur_seq != last_sent_seq) {
                    memcpy(s_tx_frame_copy, s_frame_slots[s_latest_slot], RAW_BYTES);
                }
                xSemaphoreGive(s_frame_mtx);
            }

            if (cur_seq == last_sent_seq) {
                /* Periodic keepalive check */
                int64_t now = esp_timer_get_time();
                if (now - last_status_us > 2000000) {
                    last_status_us = now;
                    if (!send_status_pkt(cli, "Waiting for thermal frames from UTi690B...")) break;
                }
                continue;
            }
            last_sent_seq = cur_seq;

            /* Encode lossless delta-int8 into s_enc_buf[12..] (~0.6 ms on P4) */
            size_t payload_len = encode_delta_u16(s_tx_frame_copy, s_enc_buf + 12);
            memcpy(s_enc_buf, WIRE_MAGIC_DELTA, 8);
            s_enc_buf[8]  = (uint8_t)(payload_len & 0xFF);
            s_enc_buf[9]  = (uint8_t)((payload_len >> 8) & 0xFF);
            s_enc_buf[10] = (uint8_t)((payload_len >> 16) & 0xFF);
            s_enc_buf[11] = (uint8_t)((payload_len >> 24) & 0xFF);

            if (!send_all_tcp(cli, s_enc_buf, 12 + payload_len)) {
                ESP_LOGI(TAG, "Client %s disconnected", cli_ip);
                break;
            }
        }

        /* Cleanly stop camera stream on disconnect so camera stays idle */
        s_client_connected = false;
        if (s_streaming) {
            s_streaming = false;
            cdc_send_str("\x03\nstty sane 2>/dev/null\n");
            ESP_LOGI(TAG, "Sent Ctrl-C to UTi690B (stream stopped cleanly)");
        }
        shutdown(cli, SHUT_RDWR);
        close(cli);
    }
}

void app_main(void) {
    ESP_LOGI(TAG, "=== UTi690B ESP32-P4 Wi-Fi 6 Radiometric Bridge Starting ===");

    esp_err_t ret = nvs_flash_init();
    if (ret == ESP_ERR_NVS_NO_FREE_PAGES || ret == ESP_ERR_NVS_NEW_VERSION_FOUND) {
        ESP_ERROR_CHECK(nvs_flash_erase());
        ret = nvs_flash_init();
    }
    ESP_ERROR_CHECK(ret);

    /* Allocate large stream buffers in 32 MB PSRAM */
    s_rx_asm        = heap_caps_malloc(RX_ASM_CAP, MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT);
    s_frame_slots[0]= heap_caps_malloc(RAW_BYTES, MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT);
    s_frame_slots[1]= heap_caps_malloc(RAW_BYTES, MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT);
    s_tx_frame_copy = heap_caps_malloc(RAW_BYTES, MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT);
    s_enc_buf       = heap_caps_malloc(ENC_BUF_CAP, MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT);
    assert(s_rx_asm && s_frame_slots[0] && s_frame_slots[1] && s_tx_frame_copy && s_enc_buf);

    s_usb_disc_sem = xSemaphoreCreateBinary();
    s_cdc_tx_mtx   = xSemaphoreCreateMutex();
    s_frame_mtx    = xSemaphoreCreateMutex();
    assert(s_usb_disc_sem && s_cdc_tx_mtx && s_frame_mtx);

    /* 1. Start Wi-Fi 6 (via ESP32-C6 SDIO) + mDNS */
    start_wifi_and_mdns();

    /* 2. Install High-Speed USB 2.0 Host + CDC-ACM driver (P1 MX1.25 port) */
    ESP_LOGI(TAG, "Installing USB 2.0 High-Speed Host + CDC-ACM driver...");
    const usb_host_config_t host_cfg = {
        .skip_phy_setup = false,
        .intr_flags = ESP_INTR_FLAG_LEVEL1,
    };
    ESP_ERROR_CHECK(usb_host_install(&host_cfg));
    xTaskCreatePinnedToCore(usb_lib_task, "usb_lib", 4096, NULL, 20, NULL, 0);
    ESP_ERROR_CHECK(cdc_acm_host_install(NULL));

    /* 3. Launch USB camera handler (Core 0), TCP streamer & UDP beacon (Core 1) */
    xTaskCreatePinnedToCore(usb_cam_task,    "usb_cam",    6144, NULL, 12, NULL, 0);
    xTaskCreatePinnedToCore(tcp_server_task, "tcp_stream", 8192, NULL, 14, NULL, 1);
    xTaskCreatePinnedToCore(udp_beacon_task, "udp_beacon", 4096, NULL,  5, NULL, 1);
}
