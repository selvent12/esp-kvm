// BLE HID peripheral on NimBLE, connected to several PCs at once.
#include <inttypes.h>
#include <string.h>
#include "esp_log.h"
#include "esp_task_wdt.h"
#include "esp_timer.h"
#include "nimble/nimble_port.h"
#include "nimble/nimble_port_freertos.h"
#include "host/ble_hs.h"
#include "host/ble_l2cap.h"
#include "host/util/util.h"
#include "services/gap/ble_svc_gap.h"
#include "services/gatt/ble_svc_gatt.h"
#include "freertos/FreeRTOS.h"
#include "ble_hid.h"
#include "config.h"
#include "health.h"
#include "hid_gatt.h"
#include "router.h"
#include "slots.h"
#include "switcher.h"

static const char *TAG = "BLE";

void ble_store_config_init(void);

#define APPEARANCE_KEYBOARD 0x03C1
#define MAX_CONNS CONFIG_BT_NIMBLE_MAX_CONNECTIONS
#define PAIRING_UNSECURED_US (45 * 1000 * 1000) // PIN pairing times out after 30 s
// Outside pairing mode only stored PCs get in, and they encrypt within a second. Anything else
// is dropped quickly, so a stranger cannot keep the connections taken.
#define UNSECURED_TIMEOUT_US (5 * 1000 * 1000)
#define PASSKEY_AFTERMATH_US (3 * 1000 * 1000)  // keys typed right after the PIN stay in the device
#define PASSKEY_DIGITS 6
// Nothing leaves for a PC although it stays connected: longer than the 4 s after which a PC out
// of range is disconnected anyway.
#define STALL_US (5 * 1000 * 1000)
#define STALL_AGAIN_US (120 * 1000 * 1000)     // stalled again this soon: restart the board
#define DROP_TIMEOUT_US (10 * 1000 * 1000)     // a stalled connection must be closed by then

// Report notifications each PC asked for (CCCD).
#define SUB_KEYBOARD 1
#define SUB_CONSUMER 2
#define SUB_MOUSE 4

_Static_assert(MAX_HOSTS < MAX_CONNS, "one connection must stay reserved for pairing");

// Written only in the NimBLE host task (ble_hid_tick hands its work over to it). Other tasks
// only read the 32-bit fields, and notify() checks the connection again inside NimBLE.
typedef struct {
    volatile uint16_t handle;
    volatile uint32_t serial;   // never reused, unlike the handle
    volatile int slot;
    volatile bool secure;
    volatile uint8_t subs;      // SUB_*
    int pair_slot;              // slot chosen when this PC got its PIN, -1 = none
    int64_t params_at;          // when to tune the interval, 0 = done
    uint8_t params_tries;
    volatile uint32_t interval_us;
    uint16_t latency;
    int64_t since;
    int64_t drop_at;            // closed because it stalled, 0 = no
} conn_t;

static conn_t s_conns[MAX_CONNS];
static uint8_t s_own_addr_type;

static volatile int s_pair_slot = -1;

// Pairing and PIN state, shared by the NimBLE host task and the USB input task. 64-bit values
// are not written in one step on this 32-bit CPU, so everything here goes through s_state_lock.
static portMUX_TYPE s_state_lock = portMUX_INITIALIZER_UNLOCKED;
static int64_t s_pair_deadline;
static uint16_t s_passkey_conn = BLE_HS_CONN_HANDLE_NONE;
static int64_t s_passkey_ended;
static uint32_t s_passkey;
static int s_passkey_digits;

// Work handed over to the NimBLE host task: other tasks must not wait for the BLE controller.
static struct ble_npl_event s_tick_event, s_adv_event, s_stall_event;
static esp_task_wdt_user_handle_t s_watchdog;

// Whether reports really leave (router_tx only). NimBLE may accept or refuse them forever on a
// connection that looks fine, and only a new connection helps then.
static struct {
    uint32_t serial;        // the connection this is about
    int64_t failing_since;  // every report refused since then, 0 = the last one was accepted
    int64_t waiting_since;  // the controller has not finished any packet since then, 0 = none waits
    int64_t checked;
    int waiting;
} s_tx;
static volatile uint32_t s_stalled_serial;
static volatile int s_tx_error;                   // last error of a refused report
static volatile uint32_t s_tx_refused, s_stalls;  // for the health log

static int gap_event(struct ble_gap_event *event, void *arg);

static void end_passkey(uint16_t conn)
{
    portENTER_CRITICAL(&s_state_lock);
    if (conn != BLE_HS_CONN_HANDLE_NONE && s_passkey_conn == conn) {
        s_passkey_conn = BLE_HS_CONN_HANDLE_NONE;
        s_passkey_ended = esp_timer_get_time();
    }
    portEXIT_CRITICAL(&s_state_lock);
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
    return c->handle != BLE_HS_CONN_HANDLE_NONE && c->slot >= 0 && c->secure && (c->subs & SUB_KEYBOARD);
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
    *c = (conn_t) {.handle = BLE_HS_CONN_HANDLE_NONE, .slot = -1, .pair_slot = -1, .interval_us = 15000};
}

static int count_conns(bool secure_only)
{
    int n = 0;
    for (int i = 0; i < MAX_CONNS; i++) {
        n += s_conns[i].handle != BLE_HS_CONN_HANDLE_NONE && (!secure_only || s_conns[i].secure);
    }
    return n;
}

// NimBLE host task only, like restart_advertising.
static void advertise(void)
{
    const bool pairing = s_pair_slot >= 0;
    // Outside pairing mode, a connection that has not encrypted yet (a stranger) does not keep
    // a stored PC out: advertising goes on until every stored PC could be connected.
    if (count_conns(false) >= MAX_CONNS || (!pairing && count_conns(true) >= MAX_HOSTS) || ble_gap_adv_active()) {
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

// Pairing mode changes how the device advertises.
static void restart_advertising(struct ble_npl_event *ev)
{
    ble_gap_adv_stop();
    advertise();
}

#define ITVL_BEST 6  // x 1.25 ms = 7.5 ms
#define ITVL_OK 12   // 15 ms
#define TUNE_RETRY_US (5 * 1000 * 1000)
#define TUNE_MAX_TRIES 6

static void on_interval_remembered(uint16_t conn, int status, void *arg)
{
    ESP_LOGI(TAG, "Connection %u: 7.5 ms from the next reconnect, status %d", conn, status);
}

#define TUNE_BEST_TRIES 2 // a PC alone is asked for 7.5 ms this many times, then for 15 ms (macOS, iOS)

// The controller refuses to request less than 15 ms while several PCs are connected (measured on IDF 5.5.6).
// Windows does remember a request sent over L2CAP, though, and applies it on the next connection.
static void tune_interval(conn_t *c)
{
    const int itvl = c->interval_us / 1250;
    const bool alone = count_conns(false) == 1;
    const bool settle = alone && c->params_tries >= TUNE_BEST_TRIES; // 7.5 ms was refused
    c->params_at = 0;
    if (c->latency == 0 && (itvl <= ITVL_BEST || (settle && itvl <= ITVL_OK))) {
        return;
    }
    if (c->params_tries >= TUNE_MAX_TRIES) {
        return;
    }
    if (!alone && itvl <= ITVL_OK && c->latency == 0) {
        struct ble_l2cap_sig_update_params best = {
            .itvl_min = ITVL_BEST, .itvl_max = ITVL_BEST, .slave_latency = 0, .timeout_multiplier = 400,
        };
        ble_l2cap_sig_update(c->handle, &best, on_interval_remembered, NULL);
        return;
    }
    const uint16_t want = alone && !settle ? ITVL_BEST : ITVL_OK;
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

// ---------------------------------------------------------------- repeat pairing
// A PC that forgot its bond pairs again, and NimBLE needs the old bond deleted for that. It is
// kept here until the new pairing succeeds: if the PIN is not entered, or another device used
// the stored PC's address, the old bond is put back and the stored PC still reconnects.
#define STASH_CCCDS 8

static struct {
    bool valid;
    uint16_t conn;
    ble_addr_t addr;
    bool has_our, has_peer;
    struct ble_store_value_sec our, peer;
    struct ble_store_value_cccd cccds[STASH_CCCDS];
    int num_cccds;
} s_stash;

static int stash_cccd(int obj_type, union ble_store_value *val, void *arg)
{
    if (ble_addr_cmp(&val->cccd.peer_addr, &s_stash.addr) == 0 && s_stash.num_cccds < STASH_CCCDS) {
        s_stash.cccds[s_stash.num_cccds++] = val->cccd;
    }
    return 0;
}

static void stash_bond(uint16_t conn, const ble_addr_t *addr)
{
    memset(&s_stash, 0, sizeof(s_stash));
    s_stash.conn = conn;
    s_stash.addr = *addr;
    const struct ble_store_key_sec key = {.peer_addr = *addr};
    s_stash.has_our = ble_store_read_our_sec(&key, &s_stash.our) == 0;
    s_stash.has_peer = ble_store_read_peer_sec(&key, &s_stash.peer) == 0;
    ble_store_iterate(BLE_STORE_OBJ_TYPE_CCCD, stash_cccd, NULL);
    s_stash.valid = true;
}

// restore: the new pairing failed, or gave another address; otherwise the old bond is dropped.
static void stash_finish(uint16_t conn, bool restore)
{
    if (!s_stash.valid || s_stash.conn != conn) {
        return;
    }
    s_stash.valid = false;
    if (!restore) {
        return;
    }
    ble_store_util_delete_peer(&s_stash.addr); // whatever the failed attempt left
    if (s_stash.has_our) {
        ble_store_write_our_sec(&s_stash.our);
    }
    if (s_stash.has_peer) {
        ble_store_write_peer_sec(&s_stash.peer);
    }
    for (int i = 0; i < s_stash.num_cccds; i++) {
        ble_store_write_cccd(&s_stash.cccds[i]);
    }
    ESP_LOGW(TAG, "Pairing again did not finish: the stored PC keeps its old bond");
}

// ----------------------------------------------------------------

// The connection can carry reports from now on.
static void on_ready(conn_t *c)
{
    // The PC may be back before its old connection has timed out here (Windows gives up after
    // 2 s, this side after 4 s). Reports must not go to the dead one.
    for (int i = 0; i < MAX_CONNS; i++) {
        conn_t *old = &s_conns[i];
        if (old != c && old->handle != BLE_HS_CONN_HANDLE_NONE && old->slot == c->slot) {
            old->slot = -1;
            reject(old->handle, "replaced by a newer one");
        }
    }
    c->params_tries = 0;
    c->params_at = esp_timer_get_time() + 1000 * 1000; // once the PC has finished its setup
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
        stash_finish(c->handle, true);
        reject(c->handle, "no PIN");
        return;
    }
    stash_finish(c->handle, s_stash.valid && ble_addr_cmp(&s_stash.addr, &desc.peer_id_addr) != 0);
    const bool with_pin = c->pair_slot >= 0;
    int slot = slots_find(&desc.peer_id_addr);
    if (slot < 0) {
        // The slot shown when the PIN was typed, even if pairing mode timed out since.
        slot = slots_is_free(c->pair_slot) ? c->pair_slot : slots_is_free(s_pair_slot) ? s_pair_slot : slots_last_free();
        if (slot < 0) {
            ble_store_util_delete_peer(&desc.peer_id_addr);
            reject(c->handle, "all slots are taken");
            return;
        }
        slots_set(slot, &desc.peer_id_addr);
    }
    c->pair_slot = -1;
    if (with_pin && s_pair_slot >= 0) {
        ble_hid_pairing_stop();
    }
    c->slot = slot;
    c->secure = true;
    ESP_LOGI(TAG, "Slot %d: encrypted", slot + 1);
    if (is_ready(c)) {
        on_ready(c);
    }
    notify_changed(c);
}

static uint8_t sub_bit(uint16_t attr)
{
    return attr == gatt_h_keyboard ? SUB_KEYBOARD : attr == gatt_h_consumer ? SUB_CONSUMER
           : attr == gatt_h_mouse ? SUB_MOUSE : 0;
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
            static uint32_t serial;
            c->serial = ++serial;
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
            if (c->slot >= 0) {
                health_record(INCIDENT_BLE_LOST, (c->slot + 1) << 16 | (event->disconnect.reason & 0xFFFF));
            }
            end_passkey(c->handle);
            stash_finish(c->handle, true); // still there: the new pairing did not finish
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
            stash_finish(event->enc_change.conn_handle, true);
        } else if (c) {
            on_encrypted(c);
        }
        break;

    case BLE_GAP_EVENT_SUBSCRIBE: {
        c = find_conn(event->subscribe.conn_handle);
        const uint8_t bit = sub_bit(event->subscribe.attr_handle);
        if (c && bit) {
            c->subs = event->subscribe.cur_notify ? c->subs | bit : c->subs & ~bit;
        }
        if (c && bit == SUB_KEYBOARD) { // the keyboard report decides when the PC is ready
            if (is_ready(c)) {
                on_ready(c);
            }
            notify_changed(c);
        }
        break;
    }

    case BLE_GAP_EVENT_PASSKEY_ACTION: {
        c = find_conn(event->passkey.conn_handle);
        const int pair_slot = s_pair_slot;
        if (pair_slot < 0 || !c) {
            reject(event->passkey.conn_handle, "not in pairing mode");
        } else if (event->passkey.params.action == BLE_SM_IOACT_INPUT) {
            c->pair_slot = pair_slot;
            portENTER_CRITICAL(&s_state_lock);
            s_passkey = 0;
            s_passkey_digits = 0;
            s_passkey_conn = event->passkey.conn_handle;
            portEXIT_CRITICAL(&s_state_lock);
            router_passkey_started(); // the active PC must not keep a key held during the PIN
            ESP_LOGW(TAG, "PAIRING slot %d: type the PIN shown by the PC, then Enter", pair_slot + 1);
        }
        break;
    }

    case BLE_GAP_EVENT_REPEAT_PAIRING: {
        // The PC forgot the old bond: it pairs again, still with a PIN and only in pairing mode.
        // The old bond is kept aside until then (see stash_bond); the slot stays as it is.
        if (s_pair_slot < 0 || ble_gap_conn_find(event->repeat_pairing.conn_handle, &desc) != 0) {
            return BLE_GAP_REPEAT_PAIRING_IGNORE;
        }
        const int old_slot = slots_find(&desc.peer_id_addr);
        if (ble_hid_slot_ready(old_slot)) { // that PC is connected right now: someone else uses its address
            reject(event->repeat_pairing.conn_handle, "address of a connected PC");
            return BLE_GAP_REPEAT_PAIRING_IGNORE;
        }
        stash_bond(event->repeat_pairing.conn_handle, &desc.peer_id_addr);
        ble_store_util_delete_peer(&desc.peer_id_addr);
        return BLE_GAP_REPEAT_PAIRING_RETRY;
    }

    default:
        break;
    }
    return 0;
}

// Runs in the NimBLE host task, the only one that changes s_conns.
static void tick(struct ble_npl_event *ev)
{
    if (!s_watchdog) {
        ESP_ERROR_CHECK(esp_task_wdt_add_user("nimble", &s_watchdog));
    }
    esp_task_wdt_reset_user(s_watchdog);
    const int64_t now = esp_timer_get_time();
    portENTER_CRITICAL(&s_state_lock);
    const int64_t deadline = s_pair_deadline;
    portEXIT_CRITICAL(&s_state_lock);
    // A PIN being typed finishes first, so the PC lands on the slot whose color was shown.
    if (s_pair_slot >= 0 && now > deadline && !ble_hid_passkey_active()) {
        ESP_LOGW(TAG, "Pairing timed out");
        ble_hid_pairing_stop();
    }
    for (int i = 0; i < MAX_CONNS; i++) {
        conn_t *c = &s_conns[i];
        if (is_ready(c) && c->params_at && now > c->params_at) {
            tune_interval(c);
        }
    }
    const bool pairing = s_pair_slot >= 0;
    for (int i = 0; i < MAX_CONNS; i++) {
        conn_t *c = &s_conns[i];
        const int64_t limit = pairing || c->pair_slot >= 0 ? PAIRING_UNSECURED_US : UNSECURED_TIMEOUT_US;
        if (c->handle != BLE_HS_CONN_HANDLE_NONE && !c->secure && now - c->since > limit) {
            c->since = now;
            reject(c->handle, "not encrypted");
        }
        if (c->drop_at && now - c->drop_at > DROP_TIMEOUT_US) {
            health_restart(RESTART_BLE_STUCK);
        }
    }
}

// Closes the connection router_tx found stalled; the PC connects again by itself.
static void on_stalled(struct ble_npl_event *ev)
{
    static int64_t last;
    conn_t *c = NULL;
    for (int i = 0; i < MAX_CONNS && !c; i++) {
        c = s_conns[i].handle != BLE_HS_CONN_HANDLE_NONE && s_conns[i].serial == s_stalled_serial ? &s_conns[i] : NULL;
    }
    if (!c || c->drop_at) {
        return;
    }
    const int64_t now = esp_timer_get_time();
    s_stalls++;
    health_record(INCIDENT_BLE_STALL, (c->slot + 1) << 16 | (s_tx_error & 0xFFFF));
    if (last && now - last < STALL_AGAIN_US) {
        health_restart(RESTART_BLE_AGAIN); // a new connection did not help
    }
    last = c->drop_at = now;
    reject(c->handle, "stalled, the PC has to connect again");
}

void ble_hid_tick(void)
{
    ble_npl_eventq_put(nimble_port_get_dflt_eventq(), &s_tick_event); // ignored if still queued
}

void ble_hid_pairing_start(int slot)
{
    const int64_t deadline = esp_timer_get_time() + PAIRING_TIMEOUT_MS * 1000LL;
    portENTER_CRITICAL(&s_state_lock);
    s_pair_deadline = deadline;
    portEXIT_CRITICAL(&s_state_lock);
    s_pair_slot = slot;
    ESP_LOGI(TAG, "Pairing started for slot %d", slot + 1);
    ble_npl_eventq_put(nimble_port_get_dflt_eventq(), &s_adv_event); // called from usb_input
}

// NimBLE host task only.
void ble_hid_pairing_stop(void)
{
    s_pair_slot = -1;
    restart_advertising(NULL);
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
    portENTER_CRITICAL(&s_state_lock);
    const bool active = s_passkey_conn != BLE_HS_CONN_HANDLE_NONE;
    portEXIT_CRITICAL(&s_state_lock);
    return active;
}

bool ble_hid_passkey_recent(void)
{
    const int64_t now = esp_timer_get_time();
    portENTER_CRITICAL(&s_state_lock);
    const bool recent = s_passkey_conn != BLE_HS_CONN_HANDLE_NONE || now - s_passkey_ended < PASSKEY_AFTERMATH_US;
    portEXIT_CRITICAL(&s_state_lock);
    return recent;
}

void ble_hid_passkey_key(uint8_t usage)
{
    int digit = -1;
    if (usage >= 0x1E && usage <= 0x27) { // digit row: 1..9, 0
        digit = (usage - 0x1E + 1) % 10;
    } else if (usage >= 0x59 && usage <= 0x62) { // numpad
        digit = (usage - 0x59 + 1) % 10;
    }
    const bool enter = usage == 0x28 || usage == 0x58;
    struct ble_sm_io io = {.action = BLE_SM_IOACT_INPUT};
    uint16_t conn = BLE_HS_CONN_HANDLE_NONE;
    int digits = 0;
    portENTER_CRITICAL(&s_state_lock);
    if (s_passkey_conn != BLE_HS_CONN_HANDLE_NONE) {
        if (digit >= 0 && s_passkey_digits < PASSKEY_DIGITS) {
            s_passkey = s_passkey * 10 + digit;
            s_passkey_digits++;
        } else if (usage == 0x2A && s_passkey_digits > 0) { // Backspace
            s_passkey /= 10;
            s_passkey_digits--;
        } else if (enter && s_passkey_digits == PASSKEY_DIGITS) { // the PC always shows 6 digits
            io.passkey = s_passkey;
            conn = s_passkey_conn;
            s_passkey_conn = BLE_HS_CONN_HANDLE_NONE;
            s_passkey_ended = esp_timer_get_time();
        }
        digits = s_passkey_digits;
    }
    portEXIT_CRITICAL(&s_state_lock);
    if (conn != BLE_HS_CONN_HANDLE_NONE) {
        const int rc = ble_sm_inject_io(conn, &io);
        ESP_LOGI(TAG, "PIN sent, result %d", rc);
    } else if (enter) {
        ESP_LOGW(TAG, "The PIN has %d digits, %d typed: Enter ignored", PASSKEY_DIGITS, digits);
    }
}

bool ble_hid_slot_ready(int slot)
{
    return slot >= 0 && find_slot(slot) != NULL;
}

static void track_connection(uint32_t serial)
{
    if (s_tx.serial != serial) {
        memset(&s_tx, 0, sizeof(s_tx));
        s_tx.serial = serial;
    }
}

static void check_stall(int64_t *since, int64_t now)
{
    if (*since == 0) {
        *since = now;
    } else if (now - *since > STALL_US) {
        *since = now;
        s_stalled_serial = s_tx.serial;
        ble_npl_eventq_put(nimble_port_get_dflt_eventq(), &s_stall_event);
    }
}

// Called by router_tx about every millisecond while mouse movement waits.
int ble_hid_outstanding(int slot)
{
    const conn_t *c = find_slot(slot);
    const uint32_t serial = c ? c->serial : 0;
    const uint16_t handle = c ? c->handle : BLE_HS_CONN_HANDLE_NONE;
    if (handle == BLE_HS_CONN_HANDLE_NONE) {
        return -1;
    }
    const int n = ble_flow_outstanding(handle);
    const int64_t now = esp_timer_get_time();
    track_connection(serial);
    if (n <= 0 || n < s_tx.waiting || now - s_tx.checked > 100 * 1000) {
        s_tx.waiting_since = 0; // progress, or not watched for a while
    }
    s_tx.waiting = n;
    s_tx.checked = now;
    if (n > 0) {
        check_stall(&s_tx.waiting_since, now);
    }
    return n;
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
    const uint32_t serial = c ? c->serial : 0;
    const uint16_t handle = c ? c->handle : BLE_HS_CONN_HANDLE_NONE;
    if (c && !(c->subs & sub_bit(attr))) {
        return true; // the PC did not ask for this report: nothing to send
    }
    if (handle == BLE_HS_CONN_HANDLE_NONE) {
        return false;
    }
    struct ble_gap_conn_desc desc;
    int rc = ble_gap_conn_find(handle, &desc);
    if (rc == 0 && (!desc.sec_state.authenticated || slots_find(&desc.peer_id_addr) != slot)) {
        rc = BLE_HS_EAUTHEN;
    }
    if (rc == 0) {
        struct os_mbuf *om = ble_hs_mbuf_from_flat(data, len);
        rc = om ? ble_gatts_notify_custom(handle, attr, om) : BLE_HS_ENOMEM;
    }
    track_connection(serial);
    if (rc == 0) {
        s_tx.failing_since = 0;
        return true;
    }
    s_tx_error = rc;
    s_tx_refused++;
    check_stall(&s_tx.failing_since, esp_timer_get_time());
    return false;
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
    // NimBLE reports a disconnect for each link before this; clear anything left all the same.
    for (int i = 0; i < MAX_CONNS; i++) {
        end_passkey(s_conns[i].handle);
        clear_conn(&s_conns[i]);
    }
    s_stash.valid = false;
    switcher_hosts_changed(-1);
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
    ESP_ERROR_CHECK(nimble_port_init());
    ble_npl_event_init(&s_tick_event, tick, NULL);
    ble_npl_event_init(&s_adv_event, restart_advertising, NULL);
    ble_npl_event_init(&s_stall_event, on_stalled, NULL);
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
    char line[160];
    size_t n = 0;
    for (int i = 0; i < MAX_CONNS; i++) {
        const conn_t *c = &s_conns[i];
        if (c->handle != BLE_HS_CONN_HANDLE_NONE) {
            // snprintf returns the length it wanted: once the line is full, n stays at its end.
            const int w = snprintf(line + n, sizeof(line) - n, " slot%d%s/%x/%uus", c->slot + 1,
                                   c->secure ? "" : "-unsecured", c->subs, (unsigned)c->interval_us);
            if (w < 0) {
                break;
            }
            n = n + w < sizeof(line) ? n + w : sizeof(line) - 1;
        }
    }
    ESP_LOGI(TAG, "health: connections%s, reports refused %u (last error %d), stalls %u", n ? line : " none",
             (unsigned)s_tx_refused, s_tx_error, (unsigned)s_stalls);
}
