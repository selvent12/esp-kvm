#pragma once

// Decides which slot is active.
void switcher_start(void);
int switcher_active(void);                // -1 = no PC connected
void switcher_select(int slot);           // ignored if the slot is not connected
void switcher_hosts_changed(int ready_slot); // slot that just connected, or -1
