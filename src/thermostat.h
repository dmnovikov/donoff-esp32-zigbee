// Zigbee Thermostat server endpoint (ZCL 0x0201) of the lab240 sensor board (ESP32-H2 / C6), endpoint 1:
// local_temperature, occupied_heating_setpoint (the setpoint of both modes, 0..150 C), system_mode
// off/heat/cool, running_state idle/heat/cool (heat: on below the setpoint; cool, a fan: on above it), plus the
// hysteresis (Analog Output) and the sensor it follows (Analog Value: the endpoint of that sensor, 10..13
// DS18B20, 20..23 NTC, 30 BMP/BME280; 0 = the first one found). The regulation runs here, not in the bridge.
#pragma once
#include "ZigbeeEP.h"
#include "ezbee/zha.h"
#include "ezbee/zcl/cluster/thermostat_desc.h"
#include "ezbee/zcl/cluster/analog_output_desc.h"
#include "ezbee/zcl/cluster/analog_value_desc.h"

#include "zbreport.h"

class ZigbeeThermostatServer : public ZigbeeEP {
public:
  explicit ZigbeeThermostatServer(uint8_t endpoint, float setpoint, uint8_t mode, float hyst, uint8_t src) : ZigbeeEP(endpoint) {
    _device_id = EZB_ZHA_THERMOSTAT_DEVICE_ID;
    _cfg.local_temperature = (int16_t)0x8000;  // unknown
    _cfg.control_sequence_of_operation = EZB_ZCL_THERMOSTAT_CONTROL_SEQUENCE_OF_OPERATION_COOLING_AND_HEATING4_PIPES;
    if (mode != EZB_ZCL_THERMOSTAT_SYSTEM_MODE_HEAT && mode != EZB_ZCL_THERMOSTAT_SYSTEM_MODE_COOL) mode = EZB_ZCL_THERMOSTAT_SYSTEM_MODE_OFF;
    _cfg.system_mode = mode;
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
    // the sensor followed: an Analog Value with the endpoint of the sensor
    _src = src;
    ezb_zcl_analog_value_cluster_server_config_t vc = {.out_of_service = false, .present_value = (float)src, .status_flags = 0};
    ezb_zcl_cluster_desc_t v = ezb_zcl_analog_value_create_cluster_desc(&vc, EZB_ZCL_CLUSTER_SERVER);
    char vdesc[] = "\x06sensor";
    ezb_zcl_analog_value_cluster_desc_add_attr(v, EZB_ZCL_ATTR_ANALOG_VALUE_DESCRIPTION_ID, vdesc);
    ezb_af_endpoint_add_cluster_desc(_ep_desc, v);
    // ZCL has the running state not reportable; z2m learns the relay from these reports, so allow them
    static const uint16_t rep[] = {EZB_ZCL_ATTR_THERMOSTAT_THERMOSTAT_RUNNING_STATE_ID, EZB_ZCL_ATTR_THERMOSTAT_OCCUPIED_HEATING_SETPOINT_ID,
                                   EZB_ZCL_ATTR_THERMOSTAT_SYSTEM_MODE_ID, EZB_ZCL_ATTR_THERMOSTAT_LOCAL_TEMPERATURE_ID};
    for (uint16_t id : rep) {
      ezb_zcl_attr_desc_t d = getEpClusterAttrDesc(EZB_ZCL_CLUSTER_ID_THERMOSTAT, EZB_ZCL_CLUSTER_SERVER, id);
      if (d) ezb_zcl_attr_desc_set_access(d, (ezb_zcl_attr_access_t)(ezb_zcl_attr_desc_get_access(d) | EZB_ZCL_ATTR_ACCESS_REPORTING));
    }
    ezb_zcl_attr_desc_t d = getEpClusterAttrDesc(EZB_ZCL_CLUSTER_ID_ANALOG_OUTPUT, EZB_ZCL_CLUSTER_SERVER, EZB_ZCL_ATTR_ANALOG_OUTPUT_PRESENT_VALUE_ID);
    if (d) ezb_zcl_attr_desc_set_access(d, (ezb_zcl_attr_access_t)(ezb_zcl_attr_desc_get_access(d) | EZB_ZCL_ATTR_ACCESS_REPORTING));
    d = getEpClusterAttrDesc(EZB_ZCL_CLUSTER_ID_ANALOG_VALUE, EZB_ZCL_CLUSTER_SERVER, EZB_ZCL_ATTR_ANALOG_VALUE_PRESENT_VALUE_ID);
    if (d)
      ezb_zcl_attr_desc_set_access(
          d, (ezb_zcl_attr_access_t)(ezb_zcl_attr_desc_get_access(d) | EZB_ZCL_ATTR_ACCESS_REPORTING | EZB_ZCL_ATTR_ACCESS_WRITE));
  }
  uint8_t source() const { return _src; }
  float hyst() const { return _hyst; }

  // Set by writes from the network (the Zigbee task); read by the control code.
  float setpoint() const { return _setpoint / 100.0f; }
  uint8_t mode() const { return _mode; }
  bool heat() const { return _mode == EZB_ZCL_THERMOSTAT_SYSTEM_MODE_HEAT; }
  bool cool() const { return _mode == EZB_ZCL_THERMOSTAT_SYSTEM_MODE_COOL; }
  void onChange(void (*cb)()) { _cb = cb; }

  bool setLocal(float t) {
    int16_t v = isnan(t) ? (int16_t)0x8000 : (int16_t)lroundf(fminf(t, 327.0f) * 100);  // int16 in 0.01 C: up to 327.67
    return set(EZB_ZCL_ATTR_THERMOSTAT_LOCAL_TEMPERATURE_ID, &v);
  }
  bool setRunning(bool on) {
    _running = !on ? 0 : cool() ? EZB_ZCL_THERMOSTAT_THERMOSTAT_RUNNING_STATE_COOL_ON : EZB_ZCL_THERMOSTAT_THERMOSTAT_RUNNING_STATE_HEAT_ON;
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
    if (m->info.cluster_id == EZB_ZCL_CLUSTER_ID_ANALOG_VALUE && m->in.attribute.id == EZB_ZCL_ATTR_ANALOG_VALUE_PRESENT_VALUE_ID) {
      float f = *(const float *)v;
      _src = f < 0 || f > 240 ? 0 : (uint8_t)lroundf(f);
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
  int16_t _min = 0, _max = 15000;  // 0..150 C
  uint16_t _running = 0;  // bitmap16
  volatile uint8_t _mode = 0;
  volatile float _hyst;
  volatile uint8_t _src = 0;
  void (*_cb)() = nullptr;
};
