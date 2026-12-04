// Packets handed to the BLE controller but not yet acknowledged by the PC.
// NimBLE has no public API for this, so we use its internal header (ESP-IDF v5.5.6).
#include "ble_hs_priv.h"
#include "ble_hid.h"

int ble_flow_outstanding(uint16_t conn_handle)
{
    int n = -1;
    ble_hs_lock();
    const struct ble_hs_conn *conn = ble_hs_conn_find(conn_handle);
    if (conn) {
        n = conn->bhc_outstanding_pkts;
    }
    ble_hs_unlock();
    return n;
}
