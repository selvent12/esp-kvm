#pragma once

// Asks the hub and the receivers whether they still answer, and restarts the board if not.
void usb_watch_start(void); // after usb_host_install
void usb_watch_log_health(void); // one log line, every 10 s
