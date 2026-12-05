// BLE HID peripheral on NimBLE, connected to several PCs at once.
#include <inttypes.h>
#include <string.h>
#include "esp_log.h"
#include "esp_timer.h"
#include "nimble/nimble_port.h"
#include "nimble/nimble_port_freertos.h"
#include "host/ble_hs.h"
#include "host/ble_l2cap.h"
#include "host/util/util.h"
#include "services/gap/ble_svc_gap.h"
#include "services/gatt/ble_svc_gatt.h"
#include "freertos/FreeRTOS.h"
#include "freertos/semphr.h"
#include "ble_hid.h"
#include "config.h"
#include "hid_gatt.h"
#include "router.h"
#include "slots.h"
#include "switcher.h"

static const char *TAG = "BLE";

void ble_store_config_init(void);

#define APPEARANCE_KEYBOARD 0x03C1
#define MAX_CONNS CONFIG_BT_NIMBLE_MAX_CONNECTIONS
#define UNSECURED_TIMEOUT_US (45 * 1000 * 1000) // PIN pairing times out after 30 s
#define PASSKEY_AFTERMATH_US (3 * 1000 * 1000)  // keys typed right after the PIN stay in the device

_Static_assert(MAX_HOSTS < MAX_CONNS, "one connection must stay reserved for pairing");

typedef struct {
    volatile uint16_t handle;
    volatile int slot;
    volatile bool secure, subscribed;
    volatile int64_t params_at; // when to tune the interval, 0 = done
    uint8_t params_tries;
    volatile uint32_t interval_us;
    uint16_t latency;
    int64_t since;
} conn_t;

static conn_t s_conns[MAX_CONNS];
static uint8_t s_own_addr_type;

static volatile int s_pair_slot = -1;
static int64_t s_pair_deadline;

static volatile uint16_t s_passkey_conn = BLE_HS_CONN_HANDLE_NONE;
static volatile int64_t s_passkey_ended;
static uint32_t s_passkey;
static int s_passkey_digits;

// advertise() is called from the NimBLE host task, the USB input task and the ui task.
static SemaphoreHandle_t s_adv_lock;

static int gap_event(struct ble_gap_event *event, void *arg);

static void end_passkey(uint16_t conn)
{
    if (conn != BLE_HS_CONN_HANDLE_NONE && s_passkey_conn == conn) {
        s_passkey_conn = BLE_HS_CONN_HANDLE_NONE;
        s_passkey_ended = esp_timer_get_time();
    }
}

static conn_t *find_conn(uint16_t handle)
{
    for (int i = 0; i < MAX_CONNS; i++) {
        if (s_conns[i].handle == handle) {
            return &s_conns[i];
        }
    }
    return NULL;
}

static bool is_ready(const conn_t *c)
{
    return c->handle != BLE_HS_CONN_HANDLE_NONE && c->slot >= 0 && c->secure && c->subscribed;
}

static conn_t *find_slot(int slot)
{
    for (int i = 0; i < MAX_CONNS; i++) {
        if (s_conns[i].slot == slot && is_ready(&s_conns[i])) {
            return &s_conns[i];
        }
    }
    return NULL;
}

static void clear_conn(conn_t *c)
{
    *c = (conn_t) {.handle = BLE_HS_CONN_HANDLE_NONE, .slot = -1, .interval_us = 15000};
}

static int count_conns(void)
{
    int n = 0;
    for (int i = 0; i < MAX_CONNS; i++) {
        n += s_conns[i].handle != BLE_HS_CONN_HANDLE_NONE;
    }
    return n;
}

static void advertise_locked(void)
{
    const bool pairing = s_pair_slot >= 0;
    if (count_conns() >= (pairing ? MAX_CONNS : MAX_HOSTS) || ble_gap_adv_active()) {
        return;
    }
    static const ble_uuid16_t uuid = BLE_UUID16_INIT(UUID_HID_SERVICE);
    // Outside pairing mode the device does not show up under "Add device".
    const struct ble_hs_adv_fields fields = {
        .flags = BLE_HS_ADV_F_BREDR_UNSUP | (pairing ? BLE_HS_ADV_F_DISC_GEN : 0),
        .appearance = APPEARANCE_KEYBOARD,
        .appearance_is_present = 1,
        .uuids16 = &uuid,
        .num_uuids16 = 1,
        .uuids16_is_complete = 1,
        .name = (const uint8_t *)DEVICE_NAME,
        .name_len = strlen(DEVICE_NAME),
        .name_is_complete = 1,
    };
    const struct ble_gap_adv_params params = {
        .conn_mode = BLE_GAP_CONN_MODE_UND,
        .disc_mode = pairing ? BLE_GAP_DISC_MODE_GEN : BLE_GAP_DISC_MODE_NON,
        .itvl_min = BLE_GAP_ADV_FAST_INTERVAL1_MIN,
        .itvl_max = BLE_GAP_ADV_FAST_INTERVAL1_MAX,
    };
    int rc = ble_gap_adv_set_fields(&fields);
    if (rc == 0) {
        rc = ble_gap_adv_start(s_own_addr_type, NULL, BLE_HS_FOREVER, &params, gap_event, NULL);
    }
    if (rc != 0 && rc != BLE_HS_EALREADY) {
        ESP_LOGE(TAG, "Advertising failed: %d", rc);
    }
}

static void advertise(void)
{
    xSemaphoreTake(s_adv_lock, portMAX_DELAY);
    advertise_locked();
    xSemaphoreGive(s_adv_lock);
}

// Pairing mode changes how the device advertises.
static void restart_advertising(void)
{
    xSemaphoreTake(s_adv_lock, portMAX_DELAY);
    ble_gap_adv_stop();
    advertise_locked();
    xSemaphoreGive(s_adv_lock);
}

#define ITVL_BEST 6  // x 1.25 ms = 7.5 ms
#define ITVL_OK 12   // 15 ms
#define TUNE_RETRY_US (5 * 1000 * 1000)
#define TUNE_MAX_TRIES 6

static void on_interval_remembered(uint16_t conn, int status, void *arg)
{
    ESP_LOGI(TAG, "Connection %u: 7.5 ms from the next reconnect, status %d", conn, status);
}

// The controller refuses to request less than 15 ms while several PCs are connected (measured on IDF 5.5.6).
// Windows does remember a request sent over L2CAP, though, and applies it on the next connection.
static void tune_interval(conn_t *c)
{
    const int itvl = c->interval_us / 1250;
    c->params_at = 0;
    if ((itvl <= ITVL_BEST && c->latency == 0) || c->params_tries >= TUNE_MAX_TRIES) {
        return;
    }
    const bool alone = count_conns() == 1;
    if (!alone && itvl <= ITVL_OK && c->latency == 0) {
        struct ble_l2cap_sig_update_params best = {
            .itvl_min = ITVL_BEST, .itvl_max = ITVL_BEST, .slave_latency = 0, .timeout_multiplier = 400,
        };
        ble_l2cap_sig_update(c->handle, &best, on_interval_remembered, NULL);
        return;
    }
    const uint16_t want = alone ? ITVL_BEST : ITVL_OK;
    const struct ble_gap_upd_params p = {
        .itvl_min = want, .itvl_max = want, .latency = 0, .supervision_timeout = 400,
    };
    const int rc = ble_gap_update_params(c->handle, &p);
    const bool busy = rc == BLE_HS_EALREADY || rc == BLE_HS_ENOMEM; // NimBLE allows a single update in flight
    c->params_tries += !busy;
    c->params_at = esp_timer_get_time() + (busy ? 500 * 1000 : TUNE_RETRY_US);
}

static void update_interval(conn_t *c)
{
    struct ble_gap_conn_desc desc;
    if (ble_gap_conn_find(c->handle, &desc) == 0) {
        c->interval_us = desc.conn_itvl * 1250;
        c->latency = desc.conn_latency;
        ESP_LOGI(TAG, "Slot %d: interval %" PRIu32 " us, latency %u", c->slot + 1, c->interval_us, desc.conn_latency);
    }
}

static void notify_changed(const conn_t *c)
{
    switcher_hosts_changed(is_ready(c) ? c->slot : -1);
}

static void reject(uint16_t handle, const char *why)
{
    ESP_LOGW(TAG, "Connection rejected: %s", why);
    ble_gap_terminate(handle, BLE_ERR_REM_USER_CONN_TERM);
}

static void on_encrypted(conn_t *c)
{
    struct ble_gap_conn_desc desc;
    if (ble_gap_conn_find(c->handle, &desc) != 0) {
        return;
    }
    // Without a PIN (Just Works) anyone nearby could receive the keystrokes.
    if (!desc.sec_state.authenticated || desc.sec_state.key_size < 16) {
        ble_store_util_delete_peer(&desc.peer_id_addr);
        reject(c->handle, "no PIN");
        return;
    }
    int slot = slots_find(&desc.peer_id_addr);
    if (slot < 0) {
        slot = s_pair_slot >= 0 ? s_pair_slot : slots_last_free();
        if (slot < 0) {
            ble_store_util_delete_peer(&desc.peer_id_addr);
            reject(c->handle, "all slots are taken");
            return;
        }
        slots_set(slot, &desc.peer_id_addr);
        if (s_pair_slot >= 0) {
            ble_hid_pairing_stop();
        }
    }
    c->slot = slot;
    c->secure = true;
    ESP_LOGI(TAG, "Slot %d: encrypted", slot + 1);
    notify_changed(c);
}

static int gap_event(struct ble_gap_event *event, void *arg)
{
    struct ble_gap_conn_desc desc;
    conn_t *c;
    switch (event->type) {
    case BLE_GAP_EVENT_CONNECT:
        if (event->connect.status == 0) {
            c = find_conn(BLE_HS_CONN_HANDLE_NONE);
            if (!c) {
                reject(event->connect.conn_handle, "too many connections");
                break;
            }
            c->since = esp_timer_get_time();
            c->handle = event->connect.conn_handle;
            update_interval(c);
        }
        advertise();
        break;

    case BLE_GAP_EVENT_DISCONNECT:
        c = find_conn(event->disconnect.conn.conn_handle);
        if (c) {
            ESP_LOGW(TAG, "Slot %d: disconnected, reason 0x%x", c->slot + 1, event->disconnect.reason);
            end_passkey(c->handle);
            clear_conn(c);
            notify_changed(c);
        }
        advertise();
        break;

    case BLE_GAP_EVENT_ADV_COMPLETE:
        advertise();
        break;

    case BLE_GAP_EVENT_CONN_UPDATE:
        c = find_conn(event->conn_update.conn_handle);
        if (c) {
            if (event->conn_update.status != 0) {
                ESP_LOGW(TAG, "Slot %d: interval rejected, status 0x%x", c->slot + 1, event->conn_update.status);
            }
            update_interval(c);
        }
        break;

    case BLE_GAP_EVENT_ENC_CHANGE:
        end_passkey(event->enc_change.conn_handle);
        c = find_conn(event->enc_change.conn_handle);
        if (event->enc_change.status != 0) {
            ESP_LOGW(TAG, "Encryption failed: %d", event->enc_change.status);
        } else if (c) {
            on_encrypted(c);
        }
        break;

    case BLE_GAP_EVENT_SUBSCRIBE:
        c = find_conn(event->subscribe.conn_handle);
        if (c && event->subscribe.attr_handle == gatt_h_keyboard) {
            c->subscribed = event->subscribe.cur_notify;
            notify_changed(c);
            if (is_ready(c)) {
                c->params_tries = 0;
                c->params_at = esp_timer_get_time() + 1000 * 1000; // once the PC has finished its setup
            }
        }
        break;

    case BLE_GAP_EVENT_PASSKEY_ACTION:
        if (s_pair_slot < 0) {
            reject(event->passkey.conn_handle, "not in pairing mode");
        } else if (event->passkey.params.action == BLE_SM_IOACT_INPUT) {
            s_passkey = 0;
            s_passkey_digits = 0;
            s_passkey_conn = event->passkey.conn_handle;
            router_passkey_started(); // the active PC must not keep a key held during the PIN
            ESP_LOGW(TAG, "PAIRING slot %d: type the PIN shown by the PC, then Enter", s_pair_slot + 1);
        }
        break;

    case BLE_GAP_EVENT_REPEAT_PAIRING:
        // The PC forgot the old bond. Pair again (still with a PIN) on the same slot.
        if (s_pair_slot < 0 || ble_gap_conn_find(event->repeat_pairing.conn_handle, &desc) != 0) {
            return BLE_GAP_REPEAT_PAIRING_IGNORE;
        }
        const int old_slot = slots_find(&desc.peer_id_addr);
        if (old_slot >= 0) {
            slots_clear(old_slot);
            s_pair_slot = old_slot;
        }
        ble_store_util_delete_peer(&desc.peer_id_addr);
        return BLE_GAP_REPEAT_PAIRING_RETRY;

    default:
        break;
    }
    return 0;
}

void ble_hid_tick(void)
{
    const int64_t now = esp_timer_get_time();
    // A PIN being typed finishes first, so the PC lands on the slot whose color was shown.
    if (s_pair_slot >= 0 && now > s_pair_deadline && !ble_hid_passkey_active()) {
        ESP_LOGW(TAG, "Pairing timed out");
        ble_hid_pairing_stop();
    }
    for (int i = 0; i < MAX_CONNS; i++) {
        conn_t *c = &s_conns[i];
        if (is_ready(c) && c->params_at && now > c->params_at) {
            tune_interval(c);
        }
    }
    for (int i = 0; i < MAX_CONNS; i++) {
        conn_t *c = &s_conns[i];
        if (c->handle != BLE_HS_CONN_HANDLE_NONE && !c->secure && now - c->since > UNSECURED_TIMEOUT_US) {
            c->since = now;
            reject(c->handle, "not encrypted");
        }
    }
}

void ble_hid_pairing_start(int slot)
{
    s_pair_deadline = esp_timer_get_time() + PAIRING_TIMEOUT_MS * 1000LL;
    s_pair_slot = slot;
    ESP_LOGI(TAG, "Pairing started for slot %d", slot + 1);
    restart_advertising();
}

void ble_hid_pairing_stop(void)
{
    s_pair_slot = -1;
    restart_advertising();
}

int ble_hid_pairing_slot(void)
{
    return s_pair_slot;
}

void ble_hid_forget(int slot)
{
    ble_addr_t addr;
    if (slots_get(slot, &addr)) {
        ble_gap_unpair(&addr); // also drops the connection
        slots_clear(slot);
        ESP_LOGW(TAG, "Slot %d erased", slot + 1);
    }
}

void ble_hid_forget_all(void)
{
    for (int i = 0; i < MAX_HOSTS; i++) {
        ble_hid_forget(i);
    }
    ble_store_clear();
}

bool ble_hid_passkey_active(void)
{
    return s_passkey_conn != BLE_HS_CONN_HANDLE_NONE;
}

bool ble_hid_passkey_recent(void)
{
    return ble_hid_passkey_active() || esp_timer_get_time() - s_passkey_ended < PASSKEY_AFTERMATH_US;
}

void ble_hid_passkey_key(uint8_t usage)
{
    int digit = -1;
    if (usage >= 0x1E && usage <= 0x27) { // digit row: 1..9, 0
        digit = (usage - 0x1E + 1) % 10;
    } else if (usage >= 0x59 && usage <= 0x62) { // numpad
        digit = (usage - 0x59 + 1) % 10;
    }
    if (digit >= 0 && s_passkey_digits < 6) {
        s_passkey = s_passkey * 10 + digit;
        s_passkey_digits++;
    } else if (usage == 0x2A && s_passkey_digits > 0) { // Backspace
        s_passkey /= 10;
        s_passkey_digits--;
    } else if (usage == 0x28 || usage == 0x58) { // Enter
        struct ble_sm_io io = {.action = BLE_SM_IOACT_INPUT, .passkey = s_passkey};
        const uint16_t conn = s_passkey_conn;
        end_passkey(conn);
        const int rc = ble_sm_inject_io(conn, &io);
        ESP_LOGI(TAG, "PIN sent (%d digits), result %d", s_passkey_digits, rc);
    }
}

bool ble_hid_slot_ready(int slot)
{
    return slot >= 0 && find_slot(slot) != NULL;
}

int ble_hid_outstanding(int slot)
{
    const conn_t *c = find_slot(slot);
    return c ? ble_flow_outstanding(c->handle) : -1;
}

uint32_t ble_hid_interval_us(int slot)
{
    const conn_t *c = find_slot(slot);
    return c ? c->interval_us : 15000;
}

// Our table can change under us (NimBLE host task), so the connection is checked again in
// NimBLE itself: it must be authenticated and belong to the PC stored in this slot.
static bool notify(int slot, uint16_t attr, const void *data, uint16_t len)
{
    const conn_t *c = find_slot(slot);
    const uint16_t handle = c ? c->handle : BLE_HS_CONN_HANDLE_NONE;
    struct ble_gap_conn_desc desc;
    if (handle == BLE_HS_CONN_HANDLE_NONE || ble_gap_conn_find(handle, &desc) != 0
            || !desc.sec_state.authenticated || slots_find(&desc.peer_id_addr) != slot) {
        return false;
    }
    struct os_mbuf *om = ble_hs_mbuf_from_flat(data, len);
    return om && ble_gatts_notify_custom(handle, attr, om) == 0;
}

bool ble_hid_send_keyboard(int slot, const uint8_t report[8])
{
    return notify(slot, gatt_h_keyboard, report, 8);
}

bool ble_hid_send_consumer(int slot, uint16_t usage)
{
    const uint8_t report[2] = {usage & 0xFF, usage >> 8};
    return notify(slot, gatt_h_consumer, report, sizeof(report));
}

bool ble_hid_send_mouse(int slot, const ble_mouse_report_t *report)
{
    return notify(slot, gatt_h_mouse, report, sizeof(*report));
}

// Keeps slots in line with the stored bonds. A bond without a slot takes the last free one.
static void sync_slots_with_bonds(void)
{
    ble_addr_t bonded[CONFIG_BT_NIMBLE_MAX_BONDS];
    int num = 0;
    if (ble_store_util_bonded_peers(bonded, &num, CONFIG_BT_NIMBLE_MAX_BONDS) != 0) {
        return;
    }
    for (int slot = 0; slot < MAX_HOSTS; slot++) {
        ble_addr_t addr;
        bool found = !slots_get(slot, &addr);
        for (int i = 0; i < num && !found; i++) {
            found = ble_addr_cmp(&addr, &bonded[i]) == 0;
        }
        if (!found) {
            slots_clear(slot);
        }
    }
    for (int i = 0; i < num; i++) {
        const int slot = slots_last_free();
        if (slots_find(&bonded[i]) < 0 && slot >= 0) {
            slots_set(slot, &bonded[i]);
        }
    }
    ESP_LOGI(TAG, "Stored PCs: %d", num);
}

static void on_sync(void)
{
    ESP_ERROR_CHECK(ble_hs_util_ensure_addr(0));
    ESP_ERROR_CHECK(ble_hs_id_infer_auto(0, &s_own_addr_type));
    sync_slots_with_bonds();
    advertise();
}

static void on_reset(int reason)
{
    ESP_LOGE(TAG, "BLE stack reset: %d", reason);
}

static void host_task(void *arg)
{
    nimble_port_run();
    nimble_port_freertos_deinit();
}

void ble_hid_start(void)
{
    for (int i = 0; i < MAX_CONNS; i++) {
        clear_conn(&s_conns[i]);
    }
    s_passkey_ended = -PASSKEY_AFTERMATH_US;
    s_adv_lock = xSemaphoreCreateMutex();
    assert(s_adv_lock);
    ESP_ERROR_CHECK(nimble_port_init());
    ble_hs_cfg.sync_cb = on_sync;
    ble_hs_cfg.reset_cb = on_reset;
    ble_hs_cfg.store_status_cb = ble_store_util_status_rr;
    ble_hs_cfg.sm_io_cap = BLE_HS_IO_KEYBOARD_ONLY;
    ble_hs_cfg.sm_bonding = 1;
    ble_hs_cfg.sm_mitm = 1;
    ble_hs_cfg.sm_sc = 1;
    ble_hs_cfg.sm_our_key_dist = BLE_SM_PAIR_KEY_DIST_ENC | BLE_SM_PAIR_KEY_DIST_ID;
    ble_hs_cfg.sm_their_key_dist = BLE_SM_PAIR_KEY_DIST_ENC | BLE_SM_PAIR_KEY_DIST_ID;

    ble_svc_gap_init();
    ble_svc_gatt_init();
    ESP_ERROR_CHECK(hid_gatt_register());
    ESP_ERROR_CHECK(ble_svc_gap_device_name_set(DEVICE_NAME));
    ESP_ERROR_CHECK(ble_svc_gap_device_appearance_set(APPEARANCE_KEYBOARD));
    ble_store_config_init();
    nimble_port_freertos_init(host_task);
}

void ble_hid_log_health(void)
{
    char line[120];
    int n = 0;
    for (int i = 0; i < MAX_CONNS; i++) {
        const conn_t *c = &s_conns[i];
        if (c->handle != BLE_HS_CONN_HANDLE_NONE) {
            n += snprintf(line + n, sizeof(line) - n, " slot%d%s%s/%uus", c->slot + 1, c->secure ? "" : "-unsecured",
                          c->subscribed ? "" : "-unsubscribed", (unsigned)c->interval_us);
        }
    }
    ESP_LOGI(TAG, "health: connections%s", n ? line : " none");
}
