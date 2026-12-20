// Host test for hid_parser.c, no ESP-IDF needed:
//   gcc -std=c11 -Wall -Wextra -Werror -I../main test_hid_parser.c ../main/hid_parser.c -o test_hid_parser && ./test_hid_parser
#include <stdio.h>
#include <stdlib.h>
#include "hid_parser.h"

static int s_failed;

#define CHECK(cond)                                                    \
    do {                                                               \
        if (!(cond)) {                                                 \
            printf("FAIL %s:%d: %s\n", __FILE__, __LINE__, #cond);     \
            s_failed++;                                                \
        }                                                              \
    } while (0)

static hid_input_t decode(const hid_layout_t *l, const uint8_t *r, size_t len, bool *ok)
{
    hid_input_t in;
    *ok = hid_decode_report(l, r, len, &in);
    return in;
}

// docs/logitech-receiver-descriptors.txt: Bolt receiver (c548), keyboard interface
static const uint8_t BOLT_KEYBOARD[] = {
    0x05, 0x01, 0x09, 0x06, 0xa1, 0x01, 0x95, 0x08, 0x75, 0x01, 0x15, 0x00, 0x25, 0x01, 0x05, 0x07,
    0x19, 0xe0, 0x29, 0xe7, 0x81, 0x02, 0x81, 0x03, 0x95, 0x05, 0x05, 0x08, 0x19, 0x01, 0x29, 0x05,
    0x91, 0x02, 0x95, 0x01, 0x75, 0x03, 0x91, 0x03, 0x95, 0x06, 0x75, 0x08, 0x15, 0x00, 0x26, 0xff,
    0x00, 0x05, 0x07, 0x19, 0x00, 0x2a, 0xff, 0x00, 0x81, 0x00, 0xc0,
};

// Lightspeed receiver (c53f), mouse interface: mouse (ID 2), consumer (ID 3), system (ID 4), vendor (ID 8)
static const uint8_t LIGHTSPEED_MOUSE[] = {
    0x05, 0x01, 0x09, 0x02, 0xa1, 0x01, 0x85, 0x02, 0x09, 0x01, 0xa1, 0x00, 0x05, 0x09, 0x19, 0x01,
    0x29, 0x10, 0x15, 0x00, 0x25, 0x01, 0x95, 0x10, 0x75, 0x01, 0x81, 0x02, 0x05, 0x01, 0x16, 0x01,
    0x80, 0x26, 0xff, 0x7f, 0x75, 0x10, 0x95, 0x02, 0x09, 0x30, 0x09, 0x31, 0x81, 0x06, 0x15, 0x81,
    0x25, 0x7f, 0x75, 0x08, 0x95, 0x01, 0x09, 0x38, 0x81, 0x06, 0x05, 0x0c, 0x0a, 0x38, 0x02, 0x95,
    0x01, 0x81, 0x06, 0xc0, 0xc0, 0x05, 0x0c, 0x09, 0x01, 0xa1, 0x01, 0x85, 0x03, 0x75, 0x10, 0x95,
    0x02, 0x15, 0x01, 0x26, 0xff, 0x02, 0x19, 0x01, 0x2a, 0xff, 0x02, 0x81, 0x00, 0xc0, 0x05, 0x01,
    0x09, 0x80, 0xa1, 0x01, 0x85, 0x04, 0x75, 0x02, 0x95, 0x01, 0x15, 0x01, 0x25, 0x03, 0x09, 0x82,
    0x09, 0x81, 0x09, 0x83, 0x81, 0x60, 0x75, 0x06, 0x81, 0x03, 0xc0, 0x06, 0xbc, 0xff, 0x09, 0x88,
    0xa1, 0x01, 0x85, 0x08, 0x19, 0x01, 0x29, 0xff, 0x15, 0x01, 0x26, 0xff, 0x00, 0x75, 0x08, 0x95,
    0x01, 0x81, 0x00, 0xc0,
};

static void test_keyboard(void)
{
    hid_layout_t l;
    bool ok;
    hid_parse_descriptor(BOLT_KEYBOARD, sizeof(BOLT_KEYBOARD), &l);
    const uint8_t press[8] = {0x02, 0, 0x04, 0x05, 0, 0, 0, 0}; // Left Shift + A + B
    hid_input_t in = decode(&l, press, sizeof(press), &ok);
    CHECK(ok && in.has_keyboard && in.mods == 0x02 && in.num_keys == 2 && in.keys[0] == 0x04 && in.keys[1] == 0x05);
    const uint8_t release[8] = {0};
    in = decode(&l, release, sizeof(release), &ok);
    CHECK(ok && in.has_keyboard && in.mods == 0 && in.num_keys == 0);
    const uint8_t rollover[8] = {0, 0, 1, 1, 1, 1, 1, 1};
    in = decode(&l, rollover, sizeof(rollover), &ok);
    CHECK(!ok);
}

static void test_mouse_and_consumer(void)
{
    hid_layout_t l;
    bool ok;
    hid_parse_descriptor(LIGHTSPEED_MOUSE, sizeof(LIGHTSPEED_MOUSE), &l);
    const uint8_t move[] = {0x02, 0x01, 0x00, 0x05, 0x00, 0xfb, 0xff, 0x01, 0xff};
    hid_input_t in = decode(&l, move, sizeof(move), &ok);
    CHECK(ok && in.has_mouse && in.buttons == 1 && in.dx == 5 && in.dy == -5 && in.wheel == 1 && in.pan == -1);
    const uint8_t volume_up[] = {0x03, 0xe9, 0x00, 0x00, 0x00};
    in = decode(&l, volume_up, sizeof(volume_up), &ok);
    CHECK(ok && in.has_consumer && in.consumer == 0xe9);
    const uint8_t none[] = {0x03, 0x00, 0x00, 0x00, 0x00}; // 0 is below Logical Minimum 1: empty
    in = decode(&l, none, sizeof(none), &ok);
    CHECK(ok && in.has_consumer && in.consumer == 0);
}

// Array whose Usage Minimum differs from its Logical Minimum: 0 is outside 1..3, so "nothing".
static void test_array_null_value(void)
{
    static const uint8_t desc[] = {
        0x05, 0x0c, 0x09, 0x01, 0xa1, 0x01,
        0x15, 0x01, 0x25, 0x03, 0x19, 0xe9, 0x29, 0xeb, 0x75, 0x08, 0x95, 0x01, 0x81, 0x00,
        0xc0,
    };
    hid_layout_t l;
    bool ok;
    hid_parse_descriptor(desc, sizeof(desc), &l);
    const uint8_t empty[] = {0x00};
    hid_input_t in = decode(&l, empty, sizeof(empty), &ok);
    CHECK(ok && in.has_consumer && in.consumer == 0);
    const uint8_t second[] = {0x02};
    in = decode(&l, second, sizeof(second), &ok);
    CHECK(ok && in.consumer == 0xea);
    const uint8_t too_big[] = {0x04};
    in = decode(&l, too_big, sizeof(too_big), &ok);
    CHECK(ok && in.consumer == 0);
}

// A 256-bit padding item must move the next field by 256 bits, not by 0.
static void test_wide_report_size(void)
{
    static const uint8_t desc[] = {
        0x05, 0x01, 0x09, 0x02, 0xa1, 0x01,
        0x05, 0x09, 0x19, 0x01, 0x29, 0x08, 0x15, 0x00, 0x25, 0x01, 0x75, 0x01, 0x95, 0x08, 0x81, 0x02,
        0x76, 0x00, 0x01, 0x95, 0x01, 0x81, 0x03,
        0x05, 0x01, 0x09, 0x30, 0x15, 0x81, 0x25, 0x7f, 0x75, 0x08, 0x95, 0x01, 0x81, 0x06,
        0xc0,
    };
    hid_layout_t l;
    bool ok;
    hid_parse_descriptor(desc, sizeof(desc), &l);
    uint8_t report[34] = {0x01};
    report[33] = 0x07;
    hid_input_t in = decode(&l, report, sizeof(report), &ok);
    CHECK(ok && in.buttons == 1 && in.dx == 7);
}

// Push/Pop restore the global items (here the Usage Page and Logical Minimum).
static void test_push_pop(void)
{
    static const uint8_t desc[] = {
        0x05, 0x01, 0x09, 0x02, 0xa1, 0x01, 0x15, 0x81, 0x25, 0x7f,
        0xa4, // Push: Generic Desktop, -127..127
        0x05, 0x09, 0x19, 0x01, 0x29, 0x08, 0x15, 0x00, 0x25, 0x01, 0x75, 0x01, 0x95, 0x08, 0x81, 0x02,
        0xb4, // Pop
        0x09, 0x30, 0x75, 0x08, 0x95, 0x01, 0x81, 0x06,
        0xc0,
    };
    hid_layout_t l;
    bool ok;
    hid_parse_descriptor(desc, sizeof(desc), &l);
    const uint8_t report[] = {0x02, 0xfe};
    hid_input_t in = decode(&l, report, sizeof(report), &ok);
    CHECK(ok && in.buttons == 2 && in.dx == -2);
}

// More than 16 listed usages: the 20th must still be found.
static void test_many_listed_usages(void)
{
    uint8_t desc[128];
    size_t n = 0;
    const uint8_t head[] = {0x05, 0x0c, 0x09, 0x01, 0xa1, 0x01, 0x15, 0x01, 0x25, 0x14};
    for (size_t i = 0; i < sizeof(head); i++) {
        desc[n++] = head[i];
    }
    for (int k = 0; k < 20; k++) {
        desc[n++] = 0x09;
        desc[n++] = 0xb0 + k;
    }
    const uint8_t tail[] = {0x75, 0x08, 0x95, 0x01, 0x81, 0x00, 0xc0};
    for (size_t i = 0; i < sizeof(tail); i++) {
        desc[n++] = tail[i];
    }
    hid_layout_t l;
    bool ok;
    hid_parse_descriptor(desc, n, &l);
    const uint8_t report[] = {20};
    hid_input_t in = decode(&l, report, sizeof(report), &ok);
    CHECK(ok && in.consumer == 0xb0 + 19);
}

int main(void)
{
    test_keyboard();
    test_mouse_and_consumer();
    test_array_null_value();
    test_wide_report_size();
    test_push_pop();
    test_many_listed_usages();
    printf(s_failed ? "%d failed\n" : "all passed\n", s_failed);
    return s_failed ? EXIT_FAILURE : EXIT_SUCCESS;
}
