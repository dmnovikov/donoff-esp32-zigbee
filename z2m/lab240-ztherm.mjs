// zigbee2mqtt external converter: lab240 thermostat on ESP32-H2 (firmware donoff-h2, build h2-therm).
// The generated definition does not do: the H2 has the Green Power endpoint 242 too, so z2m names the
// thermostat properties with the suffix _1 and then cannot parse the device's own reports.
import * as m from 'zigbee-herdsman-converters/lib/modernExtend';

export default {
  zigbeeModel: ['donoff-ztherm'],
  model: 'donoff-ztherm',
  vendor: 'lab240',
  description: 'Thermostat: relay + DS18B20, regulation in the device',
  // z2m sends to the first endpoint the device lists, and the H2 lists 242 (Green Power) first
  endpoint: () => ({default: 1}),
  extend: [
    m.thermostat({
      localTemperature: {},
      setpoints: {values: {occupiedHeatingSetpoint: {min: 5, max: 35, step: 0.5}}},
      systemMode: {values: ['off', 'heat']},
      runningState: {values: ['idle', 'heat']},
    }),
    m.numeric({
      name: 'hysteresis',
      cluster: 'genAnalogOutput',
      attribute: 'presentValue',
      description: 'Heat on at setpoint - hysteresis, off at setpoint + hysteresis',
      valueMin: 0.1,
      valueMax: 5,
      valueStep: 0.1,
      unit: '°C',
      precision: 1,
      access: 'ALL',
    }),
  ],
};
