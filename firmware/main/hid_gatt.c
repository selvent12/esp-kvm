// GATT services: HID (keyboard + consumer + mouse), Device Information, Battery.
#include "host/ble_hs.h"
#include "nimble/nimble_port.h"
#include "hid_gatt.h"

#define REPORT_KEYBOARD 1
#define REPORT_CONSUMER 2
#define REPORT_MOUSE 3

static const uint8_t REPORT_MAP[] = {
    // Keyboard: modifiers, 6 keys, LEDs
    0x05, 0x01, 0x09, 0x06, 0xA1, 0x01, 0x85, REPORT_KEYBOARD,
    0x05, 0x07, 0x19, 0xE0, 0x29, 0xE7, 0x15, 0x00, 0x25, 0x01, 0x75, 0x01, 0x95, 0x08, 0x81, 0x02,
    0x95, 0x01, 0x75, 0x08, 0x81, 0x01,
    0x95, 0x05, 0x75, 0x01, 0x05, 0x08, 0x19, 0x01, 0x29, 0x05, 0x91, 0x02, 0x95, 0x01, 0x75, 0x03, 0x91, 0x01,
    0x95, 0x06, 0x75, 0x08, 0x15, 0x00, 0x26, 0xFF, 0x00, 0x05, 0x07, 0x19, 0x00, 0x2A, 0xFF, 0x00, 0x81, 0x00,
    0xC0,
    // Consumer: one 16-bit usage
    0x05, 0x0C, 0x09, 0x01, 0xA1, 0x01, 0x85, REPORT_CONSUMER,
    0x15, 0x00, 0x26, 0xFF, 0x03, 0x19, 0x00, 0x2A, 0xFF, 0x03, 0x75, 0x10, 0x95, 0x01, 0x81, 0x00,
    0xC0,
    // Mouse: 8 buttons, 16-bit X/Y, wheel, pan
    0x05, 0x01, 0x09, 0x02, 0xA1, 0x01, 0x85, REPORT_MOUSE, 0x09, 0x01, 0xA1, 0x00,
    0x05, 0x09, 0x19, 0x01, 0x29, 0x08, 0x15, 0x00, 0x25, 0x01, 0x75, 0x01, 0x95, 0x08, 0x81, 0x02,
    0x05, 0x01, 0x09, 0x30, 0x09, 0x31, 0x16, 0x01, 0x80, 0x26, 0xFF, 0x7F, 0x75, 0x10, 0x95, 0x02, 0x81, 0x06,
    0x09, 0x38, 0x15, 0x81, 0x25, 0x7F, 0x75, 0x08, 0x95, 0x01, 0x81, 0x06,
    0x05, 0x0C, 0x0A, 0x38, 0x02, 0x95, 0x01, 0x81, 0x06,
    0xC0, 0xC0,
};

static const uint8_t HID_INFO[] = {0x11, 0x01, 0x00, 0x03};                 // HID 1.11, remote wake
// Bluetooth SIG company ID 0xFFFF: reserved for devices without an assigned ID. Product 1, version 1.
static const uint8_t PNP_ID[] = {0x01, 0xFF, 0xFF, 0x01, 0x00, 0x01, 0x00};
static const uint8_t PROTOCOL_REPORT = 1;
static uint8_t s_battery = 100; // mouse battery, 100 until known

static uint8_t s_leds;
static uint16_t s_h_battery;
// A read of an input report returns zeros: reports go only to the active PC, as notifications.
static const uint8_t NO_INPUT[8];
_Static_assert(sizeof(ble_mouse_report_t) <= sizeof(NO_INPUT), "mouse report larger than NO_INPUT");
uint16_t gatt_h_keyboard, gatt_h_consumer, gatt_h_mouse;

typedef struct {
    const void *data;
    uint16_t len;
} blob_t;

static int read_blob(uint16_t conn, uint16_t attr, struct ble_gatt_access_ctxt *ctxt, void *arg)
{
    const blob_t *b = arg;
    if (ctxt->op == BLE_GATT_ACCESS_OP_READ_CHR || ctxt->op == BLE_GATT_ACCESS_OP_READ_DSC) {
        return os_mbuf_append(ctxt->om, b->data, b->len) ? BLE_ATT_ERR_INSUFFICIENT_RES : 0;
    }
    return 0; // writes (protocol mode, control point) are accepted and ignored
}

static int access_leds(uint16_t conn, uint16_t attr, struct ble_gatt_access_ctxt *ctxt, void *arg)
{
    if (ctxt->op == BLE_GATT_ACCESS_OP_WRITE_CHR) {
        return ble_hs_mbuf_to_flat(ctxt->om, &s_leds, 1, NULL) ? BLE_ATT_ERR_INVALID_ATTR_VALUE_LEN : 0;
    }
    return os_mbuf_append(ctxt->om, &s_leds, 1) ? BLE_ATT_ERR_INSUFFICIENT_RES : 0;
}

// Everything but Device Information needs the bonded, PIN-authenticated link (on_encrypted drops
// any other), also the battery level, which a stranger could otherwise read or subscribe to.
#define F_READ (BLE_GATT_CHR_F_READ | BLE_GATT_CHR_F_READ_ENC | BLE_GATT_CHR_F_READ_AUTHEN)
#define F_WRITE_NO_RSP (BLE_GATT_CHR_F_WRITE_NO_RSP | BLE_GATT_CHR_F_WRITE_ENC | BLE_GATT_CHR_F_WRITE_AUTHEN)
#define F_NOTIFY (BLE_GATT_CHR_F_NOTIFY | BLE_GATT_CHR_F_NOTIFY_INDICATE_ENC)

#define BLOB(ptr, size) (void *)&(const blob_t){(ptr), (size)}
#define REPORT_REF(id, type)                                                         \
    (struct ble_gatt_dsc_def[]) {                                                    \
        {.uuid = BLE_UUID16_DECLARE(0x2908), .att_flags = BLE_ATT_F_READ,            \
         .access_cb = read_blob, .arg = BLOB(((const uint8_t[]){(id), (type)}), 2)}, \
        {0},                                                                         \
    }
#define INPUT_REPORT(id, buf, size, handle)                                                 \
    {                                                                                       \
        .uuid = BLE_UUID16_DECLARE(0x2A4D), .access_cb = read_blob, .arg = BLOB(buf, size), \
        .descriptors = REPORT_REF(id, 1), .val_handle = (handle),                           \
        .flags = F_READ | F_NOTIFY,                                                         \
    }

static const struct ble_gatt_svc_def SERVICES[] = {
    {
        .type = BLE_GATT_SVC_TYPE_PRIMARY,
        .uuid = BLE_UUID16_DECLARE(0x180A), // Device Information
        .characteristics = (struct ble_gatt_chr_def[]) {
            {.uuid = BLE_UUID16_DECLARE(0x2A50), .access_cb = read_blob, .arg = BLOB(PNP_ID, sizeof(PNP_ID)),
             .flags = BLE_GATT_CHR_F_READ},
            {0},
        },
    },
    {
        .type = BLE_GATT_SVC_TYPE_PRIMARY,
        .uuid = BLE_UUID16_DECLARE(0x180F), // Battery
        .characteristics = (struct ble_gatt_chr_def[]) {
            {.uuid = BLE_UUID16_DECLARE(0x2A19), .access_cb = read_blob, .arg = BLOB(&s_battery, 1),
             .flags = F_READ | F_NOTIFY, .val_handle = &s_h_battery},
            {0},
        },
    },
    {
        .type = BLE_GATT_SVC_TYPE_PRIMARY,
        .uuid = BLE_UUID16_DECLARE(UUID_HID_SERVICE),
        .characteristics = (struct ble_gatt_chr_def[]) {
            {.uuid = BLE_UUID16_DECLARE(0x2A4E), .access_cb = read_blob, .arg = BLOB(&PROTOCOL_REPORT, 1),
             .flags = F_READ | F_WRITE_NO_RSP},
            {.uuid = BLE_UUID16_DECLARE(0x2A4B), .access_cb = read_blob, .arg = BLOB(REPORT_MAP, sizeof(REPORT_MAP)),
             .flags = F_READ},
            {.uuid = BLE_UUID16_DECLARE(0x2A4A), .access_cb = read_blob, .arg = BLOB(HID_INFO, sizeof(HID_INFO)),
             .flags = F_READ},
            {.uuid = BLE_UUID16_DECLARE(0x2A4C), .access_cb = read_blob, .arg = BLOB(NULL, 0),
             .flags = F_WRITE_NO_RSP},
            INPUT_REPORT(REPORT_KEYBOARD, NO_INPUT, 8, &gatt_h_keyboard),
            {.uuid = BLE_UUID16_DECLARE(0x2A4D), .access_cb = access_leds,
             .descriptors = REPORT_REF(REPORT_KEYBOARD, 2),
             .flags = F_READ | F_WRITE_NO_RSP | BLE_GATT_CHR_F_WRITE},
            INPUT_REPORT(REPORT_CONSUMER, NO_INPUT, 2, &gatt_h_consumer),
            INPUT_REPORT(REPORT_MOUSE, NO_INPUT, sizeof(ble_mouse_report_t), &gatt_h_mouse),
            {0},
        },
    },
    {0},
};

// The level is set from the battery task, but GATT updates belong to the NimBLE host task.
static struct ble_npl_event s_battery_event;

static void battery_changed(struct ble_npl_event *ev)
{
    ble_gatts_chr_updated(s_h_battery); // notifies every PC that subscribed
}

int hid_gatt_register(void)
{
    ble_npl_event_init(&s_battery_event, battery_changed, NULL);
    const int rc = ble_gatts_count_cfg(SERVICES);
    return rc ? rc : ble_gatts_add_svcs(SERVICES);
}

void hid_gatt_set_battery(uint8_t percent)
{
    if (s_battery != percent) {
        s_battery = percent;
        ble_npl_eventq_put(nimble_port_get_dflt_eventq(), &s_battery_event);
    }
}
