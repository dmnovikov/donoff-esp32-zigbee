// zbReport: an attribute report sent by the application, shared by the endpoints.
#pragma once
#include "ZigbeeEP.h"

// zbBlink: the board's RGB LED (GPIO8 on the C6 and H2 DevKits) is on all the time, dim green, and goes out
// for a moment on every report sent to zigbee2mqtt. zbLed(true) lights it at start.
static void zbLed(bool on) {
#ifdef RGB_BUILTIN
  rgbLedWrite(RGB_BUILTIN, 0, on ? 40 : 0, 0);
#endif
}
static void zbBlink() {
#ifdef RGB_BUILTIN
  zbLed(false);
  delay(60);
  zbLed(true);
#endif
}

// zbReport: an attribute report straight to the coordinator (zigbee2mqtt), endpoint 1. Reports to
// bindings ("no address") go nowhere when z2m has not bound the cluster, as with the thermostat.
static bool zbReport(uint8_t ep, uint16_t cluster, uint16_t attr) {
  ezb_zcl_report_attr_cmd_t r;
  memset(&r, 0, sizeof(r));
  ezb_address_set_short(&r.cmd_ctrl.dst_addr, 0x0000);
  r.cmd_ctrl.dst_ep = 1;
  r.cmd_ctrl.src_ep = ep;
  r.cmd_ctrl.cluster_id = cluster;
  r.cmd_ctrl.manuf_code = EZB_ZCL_STD_MANUF_CODE;
  r.cmd_ctrl.fc.direction = EZB_ZCL_CMD_DIRECTION_TO_CLI;
  r.payload.attr_id = attr;
  if (!esp_zigbee_lock_acquire(portMAX_DELAY)) return false;
  ezb_err_t err = ezb_zcl_report_attr_cmd_req(&r);
  esp_zigbee_lock_release();
  if (err != EZB_ERR_NONE) Serial.printf("report %u/0x%04x/0x%04x failed: 0x%x\n", ep, cluster, attr, (unsigned)err);
  if (err != EZB_ERR_NONE) return false;
  zbBlink();
  return true;
}
