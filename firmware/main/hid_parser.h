#pragma once
#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#define HID_MAX_FIELDS 24
#define HID_MAX_KEYS 10
#define HID_MAX_LISTED 64 // usages listed one by one for array fields, per layout

typedef struct {
    uint8_t report_id;
    uint8_t size;       // bits per element
    uint16_t offset;    // bits, after the report ID byte
    uint16_t count;
    uint16_t page;
    uint16_t usage;     // first usage
    int32_t logical_min, logical_max; // max < min: no maximum given
    bool variable;
    uint8_t list_start, list_len; // array with listed usages: value - logical_min indexes layout.listed
} hid_field_t;

typedef struct {
    hid_field_t fields[HID_MAX_FIELDS];
    uint8_t num_fields;
    bool has_report_id;
    uint16_t listed[HID_MAX_LISTED];
    uint8_t num_listed;
} hid_layout_t;

// Normalized report; has_* tells which parts it contains.
typedef struct {
    bool has_keyboard, has_consumer, has_mouse;
    uint8_t mods;
    uint8_t keys[HID_MAX_KEYS];
    uint8_t num_keys;
    uint16_t consumer;
    uint16_t buttons;
    int32_t dx, dy, wheel, pan;
} hid_input_t;

void hid_parse_descriptor(const uint8_t *desc, size_t len, hid_layout_t *out);
bool hid_decode_report(const hid_layout_t *layout, const uint8_t *data, size_t len, hid_input_t *out);
