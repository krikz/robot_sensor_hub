// Шина I2C платы в эмуляторе: мультиплексор TCA9548A и за ним датчики AHT30, SGP40 и VL53L5CX.
//
// Обмен занимает столько времени, сколько на настоящей шине: девять бит на байт и по биту на START и
// STOP, частоту задаёт сама прошивка. Поэтому видно, сколько времени цикла съедает шина, и работают
// тайм-ауты: датчик, который держит SDA, останавливает обмен по-настоящему.
import { GPIOPinState, I2CMode } from 'rp2040js';
import { VL53L5CX_ADDRESS, Vl53l5cx } from './vl53l5cx.mjs';

const CHANNELS = 8;
const MUX_ADDRESS = 0x70;
const AHT30_ADDRESS = 0x38;
const SGP40_ADDRESS = 0x59;
const SGP40_MEASURE_RAW = 0x260f;
const SGP40_MEASURE_NANOS = 30e6;
const BITS_PER_BYTE = 9;
const I2C_RAW_TX_EMPTY = 1 << 4;
const RESETS = 0x4000c; // блок сброса узлов RP2040; биты 3 и 4 - I2C0 и I2C1
const RESETS_I2C0_BIT = 3;
const EVENTS_KEPT = 60;

function crc8(bytes) {
  let crc = 0xff;
  for (const byte of bytes) {
    crc ^= byte;
    for (let bit = 0; bit < 8; bit += 1) {
      crc = crc & 0x80 ? ((crc << 1) ^ 0x31) & 0xff : (crc << 1) & 0xff;
    }
  }
  return crc;
}

// Семь байт ответа AHT30: состояние, 20 бит влажности, 20 бит температуры, CRC.
function ahtFrame(tempC, humidityPct) {
  const rawHumidity = Math.round((humidityPct / 100) * 1048576) & 0xfffff;
  const rawTemp = Math.round(((tempC + 50) / 200) * 1048576) & 0xfffff;
  const bytes = [
    0x18,
    rawHumidity >> 12,
    (rawHumidity >> 4) & 0xff,
    ((rawHumidity & 0xf) << 4) | (rawTemp >> 16),
    (rawTemp >> 8) & 0xff,
    rawTemp & 0xff,
  ];
  bytes.push(crc8(bytes));
  return bytes;
}

// Устройства на шине устроены одинаково: begin(isRead) - обращение по адресу, false - не ответило;
// write(byte) и read() - байты; stop() - конец обмена.

class Aht30 {
  constructor() {
    this.present = false;
    this.temp = 25;
    this.humidity = 40;
    this.corrupt = false;
    this.hang = false; // держит SDA, пока открыт его канал
    this.answer = [];
  }

  begin(isRead) {
    if (isRead) {
      this.answer = ahtFrame(this.temp, this.humidity);
      if (this.corrupt) {
        this.answer[6] ^= 0x5a;
      }
    }
    return true;
  }

  write() {}

  read() {
    return this.answer.shift() ?? 0xff;
  }

  stop() {}
}

// Датчик газа: команда «измерить» с поправкой на влажность и температуру, через 30 мс - сырой отсчёт с CRC.
// Пока меряет, на свой адрес не отвечает.
class Sgp40 {
  constructor(now) {
    this.now = now;
    this.present = false;
    this.raw = 30000;
    this.corrupt = false;
    this.hang = false;
    this.received = [];
    this.answer = [];
    this.readyNanos = 0;
    this.measurements = 0;
    this.humidity = null; // последняя поправка: влажность, %, и температура, °C
    this.temp = null;
    this.violations = [];
  }

  begin(isRead) {
    if (this.now() < this.readyNanos) {
      this.violations.push(isRead ? 'читают, пока датчик меряет' : 'команда, пока датчик меряет');
      return false;
    }
    if (isRead) {
      const bytes = [this.raw >> 8, this.raw & 0xff];
      this.answer = [...bytes, crc8(bytes) ^ (this.corrupt ? 0x5a : 0)];
    }
    return true;
  }

  write(byte) {
    this.received.push(byte);
  }

  read() {
    return this.answer.shift() ?? 0xff;
  }

  stop() {
    const bytes = this.received;
    this.received = [];
    if (bytes.length === 0) {
      return;
    }
    const word = (at) => (bytes[at] << 8) | bytes[at + 1];
    const sound = (at) => crc8(bytes.slice(at, at + 2)) === bytes[at + 2];
    if (bytes.length !== 8 || word(0) !== SGP40_MEASURE_RAW || !sound(2) || !sound(5)) {
      this.violations.push(`непонятная команда: ${bytes.map((byte) => byte.toString(16)).join(' ')}`);
      return;
    }
    this.humidity = (word(2) / 65535) * 100;
    this.temp = (word(5) / 65535) * 175 - 45;
    this.measurements += 1;
    this.readyNanos = this.now() + SGP40_MEASURE_NANOS;
  }

  state() {
    const { measurements, humidity, temp, violations } = this;
    return { measurements, humidity, temp, violations };
  }
}

// Записанный байт управления переключает каналы в конце обмена; вывод RESET отключает их сразу.
class Tca9548a {
  constructor() {
    this.present = false;
    this.inReset = false;
    this.disconnect();
  }

  disconnect() {
    this.control = 0;
    this.next = 0;
  }

  begin() {
    this.next = this.control;
    return !this.inReset;
  }

  write(byte) {
    this.next = byte;
  }

  read() {
    return this.control;
  }

  stop() {
    this.control = this.next;
  }
}

export class MuxBus {
  // index - номер контроллера I2C; sda и reset - выводы линии данных и сброса мультиплексора.
  constructor({ mcu, clock, index, sda, reset }) {
    this.mcu = mcu;
    this.i2c = mcu.i2c[index];
    this.sda = mcu.gpio[sda];
    this.mux = new Tca9548a();
    this.sensors = Array.from({ length: CHANNELS }, () => new Aht30());
    this.gasSensors = Array.from({ length: CHANNELS }, () => new Sgp40(() => clock.nanos));
    this.rangefinders = Array.from({ length: CHANNELS }, () => new Vl53l5cx(() => clock.nanos));
    this.targets = []; // кто ответил на последний адрес
    this.engaged = new Set(); // к кому обращались с прошлого STOP
    this.held = false; // кто-то держит SDA
    this.pending = null; // что будет, когда контроллер передаст текущие биты
    this.alarm = clock.createAlarm(() => this.finish());
    this.transactions = 0;
    this.busyNanos = 0;
    this.events = [];

    const { i2c } = this;
    i2c.onStart = () => this.after(1, () => i2c.completeStart());
    i2c.onConnect = (address, mode) => this.after(BITS_PER_BYTE, () => this.connect(address, mode === I2CMode.Read));
    i2c.onWriteByte = (byte) => this.after(BITS_PER_BYTE, () => this.write(byte));
    i2c.onReadByte = () => this.after(BITS_PER_BYTE, () => i2c.completeRead(this.read()));
    i2c.onStop = () => this.after(1, () => this.stop());

    mcu.gpio[reset].addListener((state) => {
      this.mux.inReset = state === GPIOPinState.Low;
      if (this.mux.inReset) {
        this.mux.disconnect();
        this.updateLines();
      }
    });

    // rp2040js не сбрасывает узлы через RESETS, а драйвер после тайм-аута на это рассчитывает.
    const resets = mcu.peripherals[RESETS];
    const writeResets = resets.writeUint32.bind(resets);
    resets.writeUint32 = (offset, value) => {
      writeResets(offset, value);
      if (offset === 0 && (value >> (RESETS_I2C0_BIT + index)) & 1) {
        this.resetController();
      }
    };
  }

  get control() {
    return this.mux.control;
  }

  // --- время на шине ---

  bitNanos() {
    return ((this.i2c.sclHighPeriod + this.i2c.sclLowPeriod) * 1e9) / this.mcu.clkSys;
  }

  after(bits, done) {
    const nanos = bits * this.bitNanos();
    this.pending = done;
    this.busyNanos += nanos;
    if (!this.held) {
      this.alarm.schedule(nanos);
    }
  }

  finish() {
    const done = this.pending;
    this.pending = null;
    done();
  }

  // Датчик на включённом канале держит SDA: обмен стоит, пока канал не отключат.
  updateLines() {
    const connected = [this.sensors, this.gasSensors, this.rangefinders].flatMap((kind) => this.selected(kind));
    const held = this.mux.present && connected.some((device) => device.hang);
    if (held === this.held) {
      return;
    }
    this.held = held;
    this.sda.setInputValue(!held);
    if (held) {
      this.alarm.cancel();
    } else if (this.pending) {
      this.alarm.schedule(this.bitNanos());
    }
  }

  resetController() {
    const { i2c } = this;
    this.alarm.cancel();
    this.pending = null;
    this.release();
    Object.assign(i2c, {
      state: 0,
      busy: false,
      stop: false,
      pendingRestart: false,
      firstByte: false,
      abortSource: 0,
      intRaw: 0,
      intEnable: 0,
      enable: 0,
    });
    i2c.txFIFO.reset();
    i2c.rxFIFO.reset();
    i2c.checkInterrupts();
  }

  // --- обмен ---

  // Датчики, которые стоят на включённых каналах.
  selected(devices) {
    return devices.filter((device, channel) => device.present && (this.control >> channel) & 1);
  }

  listeners(address) {
    if (!this.mux.present) {
      return [];
    }
    switch (address) {
      case MUX_ADDRESS:
        return [this.mux];
      case AHT30_ADDRESS:
        return this.selected(this.sensors);
      case SGP40_ADDRESS:
        return this.selected(this.gasSensors);
      case VL53L5CX_ADDRESS:
        return this.selected(this.rangefinders);
      default:
        return [];
    }
  }

  connect(address, isRead) {
    this.transactions += 1;
    this.note(`${isRead ? 'R' : 'W'}${address.toString(16)}`);
    const listeners = this.listeners(address);
    if (address === VL53L5CX_ADDRESS && listeners.length > 1) {
      for (const rangefinder of listeners) {
        rangefinder.violate('на шине сразу два датчика с одним адресом');
      }
    }
    this.targets = listeners.filter((device) => device.begin(isRead));
    for (const device of this.targets) {
      this.engaged.add(device);
    }
    const acknowledged = this.targets.length > 0;
    this.i2c.completeConnect(acknowledged);
    this.showRefusal(acknowledged);
  }

  write(byte) {
    this.note(`w${byte.toString(16)}`);
    for (const device of this.targets) {
      device.write(byte);
    }
    const acknowledged = this.targets.length > 0;
    this.i2c.completeWrite(acknowledged);
    this.showRefusal(acknowledged);
  }

  read() {
    return this.targets.reduce((value, device) => value & device.read(), 0xff);
  }

  stop() {
    this.release();
    this.updateLines();
    this.i2c.completeStop();
  }

  release() {
    for (const device of this.engaged) {
      device.stop();
    }
    this.engaged.clear();
    this.targets = [];
  }

  // Настоящий контроллер после отказа сбрасывает очередь передачи и снова показывает «очередь пуста»;
  // rp2040js этот признак не возвращает, и драйвер ждал бы его до тайм-аута.
  showRefusal(acknowledged) {
    if (!acknowledged) {
      this.i2c.setInterrupts(I2C_RAW_TX_EMPTY);
    }
  }

  note(event) {
    this.events.push(event);
    if (this.events.length > EVENTS_KEPT) {
      this.events.shift();
    }
  }

  // --- управление из теста ---

  setMuxPresent(present) {
    if (present === this.mux.present) {
      return;
    }
    this.mux.present = present;
    this.mux.disconnect();
    this.forget(...this.targets);
    this.updateLines();
  }

  configureSensor(channel, { present, temp, humidity, corrupt, hang }) {
    const sensor = this.sensors[channel];
    sensor.present = present ?? true;
    sensor.temp = temp ?? sensor.temp;
    sensor.humidity = humidity ?? sensor.humidity;
    sensor.corrupt = corrupt ?? false;
    sensor.hang = hang ?? false;
    this.updateLines();
  }

  configureGasSensor(channel, { present, raw, corrupt }) {
    const sensor = this.gasSensors[channel];
    sensor.present = present ?? true;
    sensor.raw = raw ?? sensor.raw;
    sensor.corrupt = corrupt ?? false;
    if (!sensor.present) {
      this.forget(sensor);
    }
    return sensor;
  }

  configureRangefinder(channel, options) {
    const rangefinder = this.rangefinders[channel];
    rangefinder.configure(options);
    if (!rangefinder.present) {
      this.forget(rangefinder);
    }
    this.updateLines();
    return rangefinder;
  }

  // Устройство, которое выдернули посреди обмена, его остатка уже не слышит.
  forget(...devices) {
    this.targets = this.targets.filter((device) => !devices.includes(device));
    for (const device of devices) {
      this.engaged.delete(device);
    }
  }
}
