// Zigbee Thermostat server endpoint (ZCL 0x0201) for the lab240 thermostat on ESP32-H2.
// zigbee2mqtt makes the thermostat from it by itself: local_temperature, occupied_heating_setpoint,
// system_mode off/heat, running_state idle/heat. The regulation runs here, not in the bridge.
#pragma once
#include "ZigbeeEP.h"
#include "ezbee/zha.h"
#include "ezbee/zcl/cluster/thermostat_desc.h"
#include "ezbee/zcl/cluster/analog_output_desc.h"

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
  return err == EZB_ERR_NONE;
}

class ZigbeeThermostatServer : public ZigbeeEP {
public:
  explicit ZigbeeThermostatServer(uint8_t endpoint, float setpoint, bool heat, float hyst) : ZigbeeEP(endpoint) {
    _device_id = EZB_ZHA_THERMOSTAT_DEVICE_ID;
    _cfg.local_temperature = (int16_t)0x8000;  // unknown
    _cfg.control_sequence_of_operation = EZB_ZCL_THERMOSTAT_CONTROL_SEQUENCE_OF_OPERATION_HEATING_ONLY;
    _cfg.system_mode = heat ? EZB_ZCL_THERMOSTAT_SYSTEM_MODE_HEAT : EZB_ZCL_THERMOSTAT_SYSTEM_MODE_OFF;
    _setpoint = (int16_t)lroundf(setpoint * 100);
    _mode = _cfg.system_mode;
    _ep_config = {.ep_id = _endpoint, .app_profile_id = EZB_AF_HA_PROFILE_ID, .app_device_id = EZB_ZHA_THERMOSTAT_DEVICE_ID, .app_device_version = 0, .reserved = 0};
    _ep_desc = ezb_af_create_endpoint_desc(&_ep_config);
    ezb_af_endpoint_add_cluster_desc(_ep_desc, ezb_zcl_basic_create_cluster_desc(nullptr, EZB_ZCL_CLUSTER_SERVER));
    ezb_af_endpoint_add_cluster_desc(_ep_desc, ezb_zcl_identify_create_cluster_desc(nullptr, EZB_ZCL_CLUSTER_SERVER));
    ezb_zcl_cluster_desc_t c = ezb_zcl_thermostat_create_cluster_desc(&_cfg, EZB_ZCL_CLUSTER_SERVER);
    int16_t sp = _setpoint;
    ezb_zcl_thermostat_cluster_desc_add_attr(c, EZB_ZCL_ATTR_THERMOSTAT_OCCUPIED_HEATING_SETPOINT_ID, &sp);
    ezb_zcl_thermostat_cluster_desc_add_attr(c, EZB_ZCL_ATTR_THERMOSTAT_MIN_HEAT_SETPOINT_LIMIT_ID, &_min);
    ezb_zcl_thermostat_cluster_desc_add_attr(c, EZB_ZCL_ATTR_THERMOSTAT_MAX_HEAT_SETPOINT_LIMIT_ID, &_max);
    ezb_zcl_thermostat_cluster_desc_add_attr(c, EZB_ZCL_ATTR_THERMOSTAT_ABS_MIN_HEAT_SETPOINT_LIMIT_ID, &_min);
    ezb_zcl_thermostat_cluster_desc_add_attr(c, EZB_ZCL_ATTR_THERMOSTAT_ABS_MAX_HEAT_SETPOINT_LIMIT_ID, &_max);
    ezb_zcl_thermostat_cluster_desc_add_attr(c, EZB_ZCL_ATTR_THERMOSTAT_THERMOSTAT_RUNNING_STATE_ID, &_running);
    ezb_af_endpoint_add_cluster_desc(_ep_desc, c);
    // the hysteresis on the same endpoint: an Analog Output, so z2m names nothing with an endpoint suffix
    _hyst = hyst;
    ezb_zcl_analog_output_cluster_server_config_t ac = {.out_of_service = false, .present_value = hyst, .status_flags = 0};
    ezb_zcl_cluster_desc_t a = ezb_zcl_analog_output_create_cluster_desc(&ac, EZB_ZCL_CLUSTER_SERVER);
    char desc[] = "\x0Ahysteresis";
    float mn = 0.1f, mx = 5, res = 0.1f;
    uint16_t units = 62;  // BACnet degrees Celsius
    ezb_zcl_analog_output_cluster_desc_add_attr(a, EZB_ZCL_ATTR_ANALOG_OUTPUT_DESCRIPTION_ID, desc);
    ezb_zcl_analog_output_cluster_desc_add_attr(a, EZB_ZCL_ATTR_ANALOG_OUTPUT_MIN_PRESENT_VALUE_ID, &mn);
    ezb_zcl_analog_output_cluster_desc_add_attr(a, EZB_ZCL_ATTR_ANALOG_OUTPUT_MAX_PRESENT_VALUE_ID, &mx);
    ezb_zcl_analog_output_cluster_desc_add_attr(a, EZB_ZCL_ATTR_ANALOG_OUTPUT_RESOLUTION_ID, &res);
    ezb_zcl_analog_output_cluster_desc_add_attr(a, EZB_ZCL_ATTR_ANALOG_OUTPUT_ENGINEERING_UNITS_ID, &units);
    ezb_af_endpoint_add_cluster_desc(_ep_desc, a);
    // ZCL has the running state not reportable; z2m learns the relay from these reports, so allow them
    static const uint16_t rep[] = {EZB_ZCL_ATTR_THERMOSTAT_THERMOSTAT_RUNNING_STATE_ID, EZB_ZCL_ATTR_THERMOSTAT_OCCUPIED_HEATING_SETPOINT_ID,
                                   EZB_ZCL_ATTR_THERMOSTAT_SYSTEM_MODE_ID, EZB_ZCL_ATTR_THERMOSTAT_LOCAL_TEMPERATURE_ID};
    for (uint16_t id : rep) {
      ezb_zcl_attr_desc_t d = getEpClusterAttrDesc(EZB_ZCL_CLUSTER_ID_THERMOSTAT, EZB_ZCL_CLUSTER_SERVER, id);
      if (d) ezb_zcl_attr_desc_set_access(d, (ezb_zcl_attr_access_t)(ezb_zcl_attr_desc_get_access(d) | EZB_ZCL_ATTR_ACCESS_REPORTING));
    }
    ezb_zcl_attr_desc_t d = getEpClusterAttrDesc(EZB_ZCL_CLUSTER_ID_ANALOG_OUTPUT, EZB_ZCL_CLUSTER_SERVER, EZB_ZCL_ATTR_ANALOG_OUTPUT_PRESENT_VALUE_ID);
    if (d) ezb_zcl_attr_desc_set_access(d, (ezb_zcl_attr_access_t)(ezb_zcl_attr_desc_get_access(d) | EZB_ZCL_ATTR_ACCESS_REPORTING));
  }
  float hyst() const { return _hyst; }

  // Set by writes from the network (the Zigbee task); read by the control code.
  float setpoint() const { return _setpoint / 100.0f; }
  bool heat() const { return _mode == EZB_ZCL_THERMOSTAT_SYSTEM_MODE_HEAT; }
  void onChange(void (*cb)()) { _cb = cb; }

  bool setLocal(float t) {
    int16_t v = isnan(t) ? (int16_t)0x8000 : (int16_t)lroundf(t * 100);
    return set(EZB_ZCL_ATTR_THERMOSTAT_LOCAL_TEMPERATURE_ID, &v);
  }
  bool setRunning(bool on) {
    _running = on ? EZB_ZCL_THERMOSTAT_THERMOSTAT_RUNNING_STATE_HEAT_ON : 0;
    return set(EZB_ZCL_ATTR_THERMOSTAT_THERMOSTAT_RUNNING_STATE_ID, &_running);
  }
  bool report(uint16_t attr) { return zbReport(_endpoint, EZB_ZCL_CLUSTER_ID_THERMOSTAT, attr); }

  void zbAttributeSet(const ezb_zcl_set_attr_value_message_t *m) override {
    const void *v = m->in.attribute.data.value;
    if (v == nullptr) return;
    if (m->info.cluster_id == EZB_ZCL_CLUSTER_ID_ANALOG_OUTPUT && m->in.attribute.id == EZB_ZCL_ATTR_ANALOG_OUTPUT_PRESENT_VALUE_ID) {
      float h = *(const float *)v;
      _hyst = h < 0.1f ? 0.1f : h > 5 ? 5 : h;
      if (_cb) _cb();
      return;
    }
    if (m->info.cluster_id != EZB_ZCL_CLUSTER_ID_THERMOSTAT) return;
    switch (m->in.attribute.id) {
      case EZB_ZCL_ATTR_THERMOSTAT_OCCUPIED_HEATING_SETPOINT_ID: {
        int16_t s = *(const int16_t *)v;
        _setpoint = s < _min ? _min : s > _max ? _max : s;
        break;
      }
      case EZB_ZCL_ATTR_THERMOSTAT_SYSTEM_MODE_ID: _mode = *(const uint8_t *)v; break;
      default: return;
    }
    if (_cb) _cb();
  }

private:
  bool set(uint16_t attr, void *v) {
    return setClusterAttribute(EZB_ZCL_CLUSTER_ID_THERMOSTAT, EZB_ZCL_CLUSTER_SERVER, attr, v, false) == EZB_ZCL_STATUS_SUCCESS;
  }
  ezb_zcl_thermostat_cluster_server_config_t _cfg;
  volatile int16_t _setpoint;
  int16_t _min = 500, _max = 3500;  // 5..35 C
  uint16_t _running = 0;  // bitmap16
  volatile uint8_t _mode = 0;
  volatile float _hyst;
  void (*_cb)() = nullptr;
};
