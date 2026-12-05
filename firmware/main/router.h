#pragma once
#include "hid_parser.h"

#define ROUTER_MAX_SOURCES 8

void router_start(void);
void router_set_target(int slot); // -1 = no PC
// Called from the USB input task. src = index of the USB interface.
void router_input(int src, const hid_input_t *in);
void router_source_gone(int src);
// PIN entry started: release whatever the active PC holds; the PIN keys never reach it.
void router_passkey_started(void);
void router_log_health(void); // one log line, every 10 s
