#include "ble.h"
#include "config.h"

#include <string.h>
#include "esp_log.h"
#include "freertos/FreeRTOS.h"
#include "freertos/semphr.h"
#include "host/ble_hs.h"
#include "nimble/nimble_port.h"
#include "nimble/nimble_port_freertos.h"
#include "services/gap/ble_svc_gap.h"
#include "services/gatt/ble_svc_gatt.h"

static const char *TAG = "ble";

static SemaphoreHandle_t s_sync_sem, s_adv_done_sem;
static uint8_t s_own_addr_type;
static bool s_running;
static bool s_hs_mode;
static uint8_t s_mfg[2 + ADV_PAYLOAD_LEN];
static volatile uint16_t s_conn = BLE_HS_CONN_HANDLE_NONE;
static volatile bool s_subscribed;
static ble_cmd_cb_t s_cmd_cb;
static uint16_t s_data_handle;

// a5e0f000-6c1d-4a5e-9b0a-1d2c3e4f5a60 (service), ...f001 data, ...f002 cmd
#define UUID_BYTES(last) 0x60, 0x5a, 0x4f, 0x3e, 0x2c, 0x1d, 0x0a, 0x9b, 0x5e, 0x4a, 0x1d, 0x6c, last, 0xf0, 0xe0, 0xa5
static const ble_uuid128_t svc_uuid  = BLE_UUID128_INIT(UUID_BYTES(0x00));
static const ble_uuid128_t data_uuid = BLE_UUID128_INIT(UUID_BYTES(0x01));
static const ble_uuid128_t cmd_uuid  = BLE_UUID128_INIT(UUID_BYTES(0x02));

static int chr_access(uint16_t conn, uint16_t attr, struct ble_gatt_access_ctxt *ctxt, void *arg)
{
    if (ctxt->op == BLE_GATT_ACCESS_OP_WRITE_CHR) {
        uint8_t cmd = 0;
        if (OS_MBUF_PKTLEN(ctxt->om) >= 1) {
            os_mbuf_copydata(ctxt->om, 0, 1, &cmd);
            ESP_LOGI(TAG, "cmd 0x%02x", cmd);
            if (s_cmd_cb) s_cmd_cb(cmd);
        }
        return 0;
    }
    if (ctxt->op == BLE_GATT_ACCESS_OP_READ_CHR) {
        return 0;
    }
    return BLE_ATT_ERR_UNLIKELY;
}

static const struct ble_gatt_svc_def s_svcs[] = {
    {
        .type = BLE_GATT_SVC_TYPE_PRIMARY,
        .uuid = &svc_uuid.u,
        .characteristics = (struct ble_gatt_chr_def[]){
            {
                .uuid = &data_uuid.u,
                .access_cb = chr_access,
                .flags = BLE_GATT_CHR_F_READ | BLE_GATT_CHR_F_NOTIFY,
                .val_handle = &s_data_handle,
            },
            {
                .uuid = &cmd_uuid.u,
                .access_cb = chr_access,
                .flags = BLE_GATT_CHR_F_WRITE | BLE_GATT_CHR_F_WRITE_NO_RSP,
            },
            {0},
        },
    },
    {0},
};

static int gap_event(struct ble_gap_event *ev, void *arg);

static int start_adv(int duration_ms)
{
    struct ble_hs_adv_fields f = {0};
    f.flags = BLE_HS_ADV_F_DISC_GEN | BLE_HS_ADV_F_BREDR_UNSUP;
    f.mfg_data = s_mfg;
    f.mfg_data_len = sizeof(s_mfg);
    int rc = ble_gap_adv_set_fields(&f);   // 3 + 26 bytes: no room for the name
    if (rc) {
        ESP_LOGE(TAG, "adv_set_fields rc=%d", rc);
        return rc;
    }
    if (s_hs_mode) {  // connectable: put the name in the scan response
        struct ble_hs_adv_fields r = {0};
        r.name = (const uint8_t *)DEV_NAME;
        r.name_len = strlen(DEV_NAME);
        r.name_is_complete = 1;
        ble_gap_adv_rsp_set_fields(&r);
    }
    struct ble_gap_adv_params p = {0};
    if (s_hs_mode) {
        p.conn_mode = BLE_GAP_CONN_MODE_UND;
        p.disc_mode = BLE_GAP_DISC_MODE_GEN;
        p.itvl_min = BLE_GAP_ADV_ITVL_MS(100);
        p.itvl_max = BLE_GAP_ADV_ITVL_MS(150);
    } else {
        p.conn_mode = BLE_GAP_CONN_MODE_NON;
        p.disc_mode = BLE_GAP_DISC_MODE_GEN;
        p.itvl_min = BLE_GAP_ADV_ITVL_MS(20);
        p.itvl_max = BLE_GAP_ADV_ITVL_MS(30);
    }
    rc = ble_gap_adv_start(s_own_addr_type, NULL, duration_ms > 0 ? duration_ms : BLE_HS_FOREVER, &p, gap_event, NULL);
    if (rc) ESP_LOGE(TAG, "adv_start rc=%d", rc);
    return rc;
}

static int gap_event(struct ble_gap_event *ev, void *arg)
{
    switch (ev->type) {
    case BLE_GAP_EVENT_CONNECT:
        if (ev->connect.status == 0) {
            s_conn = ev->connect.conn_handle;
            ESP_LOGI(TAG, "connected");
            // ask for a short connection interval (15-30 ms) for smooth streaming
            struct ble_gap_upd_params up = {
                .itvl_min = 12, .itvl_max = 24, .latency = 0,
                .supervision_timeout = 400, .min_ce_len = 0, .max_ce_len = 0,
            };
            ble_gap_update_params(s_conn, &up);
        } else {
            start_adv(0);
        }
        break;
    case BLE_GAP_EVENT_DISCONNECT:
        ESP_LOGI(TAG, "disconnected reason=%d", ev->disconnect.reason);
        s_conn = BLE_HS_CONN_HANDLE_NONE;
        s_subscribed = false;
        if (s_hs_mode && s_running) start_adv(0);
        break;
    case BLE_GAP_EVENT_SUBSCRIBE:
        if (ev->subscribe.attr_handle == s_data_handle) {
            s_subscribed = ev->subscribe.cur_notify;
            ESP_LOGI(TAG, "subscribe=%d", s_subscribed);
        }
        break;
    case BLE_GAP_EVENT_ADV_COMPLETE:
        if (!s_hs_mode && s_adv_done_sem) xSemaphoreGive(s_adv_done_sem);
        break;
    default:
        break;
    }
    return 0;
}

static void on_sync(void)
{
    ble_hs_id_infer_auto(0, &s_own_addr_type);
    xSemaphoreGive(s_sync_sem);
}

static void on_reset(int reason)
{
    ESP_LOGW(TAG, "host reset %d", reason);
}

static void host_task(void *param)
{
    nimble_port_run();
    nimble_port_freertos_deinit();
}

static bool stack_start(bool with_gatt)
{
    if (!s_sync_sem) s_sync_sem = xSemaphoreCreateBinary();
    if (!s_adv_done_sem) s_adv_done_sem = xSemaphoreCreateBinary();
    if (nimble_port_init() != ESP_OK) {
        ESP_LOGE(TAG, "nimble_port_init failed");
        return false;
    }
    ble_hs_cfg.sync_cb = on_sync;
    ble_hs_cfg.reset_cb = on_reset;
    ble_svc_gap_init();
    if (with_gatt) {
        ble_svc_gatt_init();
        ble_gatts_count_cfg(s_svcs);
        ble_gatts_add_svcs(s_svcs);
    }
    ble_svc_gap_device_name_set(DEV_NAME);
    nimble_port_freertos_init(host_task);
    s_running = true;
    return true;
}

static void set_payload(const uint8_t payload[ADV_PAYLOAD_LEN])
{
    s_mfg[0] = MFG_COMPANY_ID & 0xFF;
    s_mfg[1] = MFG_COMPANY_ID >> 8;
    memcpy(&s_mfg[2], payload, ADV_PAYLOAD_LEN);
}

void node_report_begin(void)
{
    s_hs_mode = false;
    stack_start(false);
}

bool node_report_send(const uint8_t payload[ADV_PAYLOAD_LEN], int duration_ms)
{
    if (!s_running) return false;
    if (xSemaphoreTake(s_sync_sem, pdMS_TO_TICKS(2000)) != pdTRUE) {
        ESP_LOGE(TAG, "host sync timeout");
        return false;
    }
    set_payload(payload);
    if (start_adv(duration_ms) != 0) return false;
    xSemaphoreTake(s_adv_done_sem, pdMS_TO_TICKS(duration_ms + 500));
    return true;
}

void node_hs_start(const uint8_t payload[ADV_PAYLOAD_LEN], ble_cmd_cb_t cb)
{
    s_hs_mode = true;
    s_cmd_cb = cb;
    set_payload(payload);
    if (!stack_start(true)) return;
    if (xSemaphoreTake(s_sync_sem, pdMS_TO_TICKS(2000)) != pdTRUE) {
        ESP_LOGE(TAG, "host sync timeout");
        return;
    }
    start_adv(0);
}

bool node_hs_connected(void) { return s_conn != BLE_HS_CONN_HANDLE_NONE; }
bool node_hs_subscribed(void) { return s_subscribed; }

void node_hs_notify(const uint8_t pkt[HS_PKT_LEN])
{
    if (s_conn == BLE_HS_CONN_HANDLE_NONE || !s_subscribed) return;
    struct os_mbuf *om = ble_hs_mbuf_from_flat(pkt, HS_PKT_LEN);
    if (om) ble_gatts_notify_custom(s_conn, s_data_handle, om);
}

void node_ble_stop(void)
{
    if (!s_running) return;
    s_running = false;
    if (s_conn != BLE_HS_CONN_HANDLE_NONE) {
        ble_gap_terminate(s_conn, BLE_ERR_REM_USER_CONN_TERM);
        vTaskDelay(pdMS_TO_TICKS(100));
    }
    ble_gap_adv_stop();
    nimble_port_stop();
    nimble_port_deinit();
}
