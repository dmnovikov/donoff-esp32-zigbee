// zigbee2mqtt external converter: lab240 three-phase meter JSY-MK-333 on ESP32-H2 (firmware donoff-esp32-zigbee).
// The H2 has the Green Power endpoint 242 first, so the generated definition does not do (see lab240-ztherm).
// The device sends its own reports (no reporting is configured): per phase U, I, P, power factor;
// frequency, total power, total energy. Scales are fixed in the firmware.
import * as m from 'zigbee-herdsman-converters/lib/modernExtend';

const em = 'haElectricalMeasurement';
const num = (name, cluster, attribute, unit, scale, description) =>
  m.numeric({name, cluster, attribute, unit, scale, description, access: 'STATE_GET'});

const phase = (p, sfx) => [
  num(`voltage_${p}`, em, `rmsVoltage${sfx}`, 'V', 100, `Phase ${p.toUpperCase()} voltage`),
  num(`current_${p}`, em, `rmsCurrent${sfx}`, 'A', 100, `Phase ${p.toUpperCase()} current`),
  num(`power_${p}`, em, `activePower${sfx}`, 'W', 1, `Phase ${p.toUpperCase()} active power`),
  num(`power_factor_${p}`, em, `powerFactor${sfx}`, undefined, 100, `Phase ${p.toUpperCase()} power factor`),
];

export default {
  zigbeeModel: ['donoff-zjsy333'],
  model: 'donoff-zjsy333',
  vendor: 'lab240',
  description: 'Three-phase meter JSY-MK-333',
  endpoint: () => ({default: 1}),
  extend: [
    ...phase('a', ''),
    ...phase('b', 'PhB'),
    ...phase('c', 'PhC'),
    num('frequency', em, 'acFrequency', 'Hz', 100, 'Frequency'),
    num('power', em, 'totalActivePower', 'W', 1, 'Total active power'),
    num('energy', 'seMetering', 'currentSummDelivered', 'kWh', 100, 'Total active energy'),
  ],
};
