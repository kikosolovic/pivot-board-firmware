// BLE provisioning through Espressif's provisioning manager (spec 9).
//
// The spec names wifi_prov_mgr. Arduino-ESP32 v3 (IDF 5.5) ships its successor,
// network_provisioning (network_prov_mgr_*), with the same API and protocol, and
// its own WiFiProv already links it, so that is what is used here.
//
// - Transport BLE, security 1 (proof of possession).
// - Custom endpoint "pivot-config" takes JSON
//     {"device_id":1,"device_token":"...","server_host":"...","udp_port":9000,"tcp_port":9001}
//   and saves it to NVS. The app must hit it BEFORE sending Wi-Fi credentials
//   (the service stops once Wi-Fi provisioning succeeds).
// - Stopped with stop_provisioning + deinit and the FREE_BTDM handler, so all BT
//   memory goes back to the heap (the outage buffer is allocated after that).
//   BLE cannot reopen afterwards: net_task reboots into provisioning instead.
#pragma once

namespace ble_prov {

bool start();
void stop();
bool active();
// False once BT memory was freed (after any stop or failed start this boot).
bool canStart();
// Provisioning succeeded but BLE stays up a little so the app can read the
// result; net_task must not stop it meanwhile.
bool lingering();
// Hand never-used BT memory back to the heap (BLE then needs a reboot).
void releaseMemory();
// Wi-Fi credentials were accepted during this boot.
bool provisioned();
// Call periodically: notices that the manager finished on its own.
void tick();

}  // namespace ble_prov
