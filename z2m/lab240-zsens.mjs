// zigbee2mqtt external converter: the lab240 sensor board on ESP32-H2 / ESP32-C6 (firmware donoff-esp32-zigbee),
// model donoff-zsens. The sensors are the ones the board found at start: only the endpoints it has are
// exposed (temperature_10.._13 DS18B20, temperature_20.._23 NTC, temperature_30 / humidity_30 /
// pressure_31 BMP/BME280, illuminance_40 BH1750, temperature_50 MAX6675 thermocouple). Endpoint 1 is the
// thermostat of the board: it follows the sensor chosen in `sensor` and drives the relay itself: heat (on
// below the setpoint) or cool (a fan: on above it), setpoint 0..150 C.
// The generated definition does not do: the board has the Green Power endpoint 242 too, so z2m names
// the thermostat properties with the suffix _1 and sends the writes to 242.
import * as m from 'zigbee-herdsman-converters/lib/modernExtend';
import * as exposes from 'zigbee-herdsman-converters/lib/exposes';

const e = exposes.presets;

const SENSORS = [
  {ep: 10, make: () => e.temperature()},
  {ep: 11, make: () => e.temperature()},
  {ep: 12, make: () => e.temperature()},
  {ep: 13, make: () => e.temperature()},
  {ep: 20, make: () => e.temperature()},
  {ep: 21, make: () => e.temperature()},
  {ep: 22, make: () => e.temperature()},
  {ep: 23, make: () => e.temperature()},
  {ep: 30, make: () => e.temperature()},
  {ep: 30, make: () => e.humidity(), cluster: 'msRelativeHumidity'},
  {ep: 31, make: () => e.pressure()},
  {ep: 40, make: () => e.illuminance()},
  {ep: 50, make: () => e.temperature()},
];

// the endpoint numbers of the sensors the thermostat can follow; auto = the first one found
const SOURCES = {auto: 0, ds1: 10, ds2: 11, ds3: 12, ds4: 13, ntc1: 20, ntc2: 21, ntc3: 22, ntc4: 23, bmp: 30, tc: 50};

const has = (device, ep, cluster) => {
  const x = device.getEndpoint(ep);
  return x !== undefined && (!cluster || x.supportsInputCluster(cluster));
};

const value = (name, cluster, conv) => ({
  cluster,
  type: ['attributeReport', 'readResponse'],
  convert: (model, msg) => {
    const v = msg.data.measuredValue;
    if (v === undefined) return;
    const c = conv(v);
    if (c === undefined) return;
    return {[`${name}_${msg.endpoint.ID}`]: c};
  },
});

export default {
  zigbeeModel: ['donoff-zsens'],
  model: 'donoff-zsens',
  vendor: 'lab240',
  description: 'Sensor board: DS18B20, NTC (ADS1115), BMP/BME280, BH1750, MAX6675 as found; thermostat with a relay',
  // z2m sends to the first endpoint the device lists, and the board lists 242 (Green Power) first
  endpoint: () => ({default: 1}),
  fromZigbee: [
    value('temperature', 'msTemperatureMeasurement', (v) => (v === -32768 ? undefined : v / 100)),
    value('humidity', 'msRelativeHumidity', (v) => (v === 0xffff ? undefined : v / 100)),
    value('pressure', 'msPressureMeasurement', (v) => (v === -32768 ? undefined : v)),
    value('illuminance', 'msIlluminanceMeasurement', (v) => (v === 0 ? 0 : Math.round(10 ** ((v - 1) / 10000)))),
  ],
  exposes: (device, options) => {
    const all = device === undefined || device.isDummyDevice;
    return SENSORS.filter((s) => all || has(device, s.ep, s.cluster)).map((s) => s.make().withEndpoint(String(s.ep)));
  },
  extend: [
    m.thermostat({
      localTemperature: {},
      setpoints: {values: {occupiedHeatingSetpoint: {min: 0, max: 150, step: 0.5}}},
      systemMode: {values: ['off', 'heat', 'cool']},
      runningState: {values: ['idle', 'heat', 'cool']},
    }),
    m.numeric({
      name: 'hysteresis',
      cluster: 'genAnalogOutput',
      attribute: 'presentValue',
      description: 'Heat: on at setpoint - hysteresis, off at setpoint + hysteresis; cool the other way',
      valueMin: 0.1,
      valueMax: 5,
      valueStep: 0.1,
      unit: '°C',
      precision: 1,
      access: 'ALL',
    }),
    m.enumLookup({
      name: 'sensor',
      lookup: SOURCES,
      cluster: 'genAnalogValue',
      attribute: 'presentValue',
      description: 'The sensor the thermostat follows (auto: the first one found)',
      access: 'ALL',
    }),
  ],
};
