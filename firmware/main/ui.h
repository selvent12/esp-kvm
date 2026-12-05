#pragma once

void ui_start(void);
// Starts pairing or, if already pairing, moves to the next free slot.
void ui_pairing_key(void);
// First press asks for confirmation; a second one within ERASE_CONFIRM_MS erases the active slot.
void ui_erase_key(void);
