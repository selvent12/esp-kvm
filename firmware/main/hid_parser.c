// Minimal HID report descriptor parser: keyboard, consumer, mouse.
#include <string.h>
#include "hid_parser.h"

#define PAGE_DESKTOP 0x01
#define PAGE_KEYBOARD 0x07
#define PAGE_BUTTON 0x09
#define PAGE_CONSUMER 0x0C
#define USAGE_X 0x30
#define USAGE_Y 0x31
#define USAGE_WHEEL 0x38
#define USAGE_AC_PAN 0x238

#define MAX_USAGES 16

static bool is_wanted(uint16_t page)
{
    return page == PAGE_DESKTOP || page == PAGE_KEYBOARD || page == PAGE_BUTTON || page == PAGE_CONSUMER;
}

void hid_parse_descriptor(const uint8_t *desc, size_t len, hid_layout_t *out)
{
    memset(out, 0, sizeof(*out));
    uint16_t offsets[256] = {0}; // current input offset, per report ID
    uint16_t page = 0, count = 0;
    uint8_t size = 0, id = 0;
    int32_t logical_min = 0;
    uint32_t usages[MAX_USAGES];
    int num_usages = 0;
    uint32_t usage_min = 0;
    bool has_range = false;

    for (size_t i = 0; i < len;) {
        const uint8_t prefix = desc[i++];
        if (prefix == 0xFE) { // long item
            if (i + 1 >= len) {
                break;
            }
            i += 2 + desc[i];
            continue;
        }
        const int n = (prefix & 3) == 3 ? 4 : (prefix & 3);
        if (i + n > len) {
            break;
        }
        uint32_t u = 0;
        for (int b = 0; b < n; b++) {
            u |= (uint32_t)desc[i + b] << (8 * b);
        }
        const int32_t s = n == 1 ? (int8_t)u : n == 2 ? (int16_t)u : (int32_t)u;
        i += n;

        const uint8_t item = prefix & 0xFC;
        switch (item) {
        case 0x04: page = u; break;
        case 0x14: logical_min = s; break;
        case 0x74: size = u; break;
        case 0x94: count = u; break;
        case 0x84: id = u; out->has_report_id = true; break;
        case 0x08:
            if (num_usages < MAX_USAGES) {
                usages[num_usages++] = n == 4 ? u : ((uint32_t)page << 16 | u);
            }
            break;
        case 0x18:
            usage_min = n == 4 ? u : ((uint32_t)page << 16 | u);
            has_range = true;
            break;
        default:
            break;
        }

        if (item == 0x80) { // Input
            const bool constant = u & 1, variable = u & 2;
            // Items with individual usages (X, Y, wheel) become separate fields.
            const bool split = variable && !has_range && num_usages > 0;
            const int parts = split ? count : 1;
            for (int p = 0; p < parts && !constant; p++) {
                const uint32_t usage = has_range ? usage_min
                                       : num_usages ? usages[p < num_usages ? p : num_usages - 1]
                                       : (uint32_t)page << 16;
                if (!is_wanted(usage >> 16) || out->num_fields >= HID_MAX_FIELDS || size == 0 || size > 32) {
                    continue;
                }
                out->fields[out->num_fields++] = (hid_field_t) {
                    .report_id = id,
                    .size = size,
                    .offset = offsets[id] + (split ? p * size : 0),
                    .count = split ? 1 : count,
                    .page = usage >> 16,
                    .usage = usage & 0xFFFF,
                    .logical_min = logical_min,
                    .variable = variable,
                };
            }
            offsets[id] += (uint16_t)size * count;
        }
        if ((prefix & 0x0C) == 0x00) { // every Main item clears the local state
            num_usages = 0;
            usage_min = 0;
            has_range = false;
        }
    }
}

static int32_t get_bits(const uint8_t *data, size_t len, uint32_t bit, uint8_t size, bool is_signed)
{
    uint32_t v = 0;
    for (uint8_t i = 0; i < size; i++, bit++) {
        if (bit / 8 < len && (data[bit / 8] >> (bit % 8) & 1)) {
            v |= 1u << i;
        }
    }
    if (is_signed && size < 32 && (v >> (size - 1) & 1)) {
        v |= ~0u << size;
    }
    return (int32_t)v;
}

static void add_key(hid_input_t *out, uint16_t usage)
{
    if (usage >= 0xE0 && usage <= 0xE7) {
        out->mods |= 1 << (usage - 0xE0);
    } else if (usage > 3 && usage < 0xE0 && out->num_keys < HID_MAX_KEYS) {
        out->keys[out->num_keys++] = usage;
    }
}

bool hid_decode_report(const hid_layout_t *layout, const uint8_t *data, size_t len, hid_input_t *out)
{
    memset(out, 0, sizeof(*out));
    uint8_t id = 0;
    if (layout->has_report_id) {
        if (len == 0) {
            return false;
        }
        id = *data++;
        len--;
    }
    for (int f = 0; f < layout->num_fields; f++) {
        const hid_field_t *fd = &layout->fields[f];
        if (fd->report_id != id) {
            continue;
        }
        for (uint16_t i = 0; i < fd->count; i++) {
            const int32_t v = get_bits(data, len, fd->offset + (uint32_t)i * fd->size, fd->size, fd->logical_min < 0);
            // Array: the value is an index into the usage list. Variable: the position gives the usage.
            const uint16_t usage = fd->variable ? fd->usage + i : fd->usage + (v - fd->logical_min);
            switch (fd->page) {
            case PAGE_KEYBOARD:
                out->has_keyboard = true;
                if (!fd->variable && v == 1) {
                    return false; // ErrorRollOver: too many keys, ignore the report
                }
                if (v) {
                    add_key(out, usage);
                }
                break;
            case PAGE_BUTTON:
                out->has_mouse = true;
                if (v && usage >= 1 && usage <= 16) {
                    out->buttons |= 1 << (usage - 1);
                }
                break;
            case PAGE_CONSUMER:
                if (fd->variable && usage == USAGE_AC_PAN) {
                    out->has_mouse = true;
                    out->pan += v;
                } else {
                    out->has_consumer = true;
                    if (v && !out->consumer) {
                        out->consumer = usage;
                    }
                }
                break;
            case PAGE_DESKTOP:
                if (fd->variable && (usage == USAGE_X || usage == USAGE_Y || usage == USAGE_WHEEL)) {
                    out->has_mouse = true;
                    *(usage == USAGE_X ? &out->dx : usage == USAGE_Y ? &out->dy : &out->wheel) += v;
                }
                break;
            }
        }
    }
    return out->has_keyboard || out->has_consumer || out->has_mouse;
}
