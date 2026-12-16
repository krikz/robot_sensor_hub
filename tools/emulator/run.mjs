#!/usr/bin/env node
// Прогон прошивки платы датчиков в эмуляторе RP2040 (rp2040js), без железа.
//
//   npm install && npm run bootrom
//   node run.mjs --uf2 ../../.pio/build/yd_rp2040/firmware.uf2
//
// USB CDC платы выведен на TCP-порт 4001, UART - на 4002 (pyserial: socket://127.0.0.1:4001).
// Порт 4003 - управление «железом» строками JSON: напряжения на входах АЦП, датчики AHT30
// за мультиплексором, тахометры, весы, кнопка; в ответ - состояние выходов платы.
import fs from 'node:fs';
import net from 'node:net';
import { GPIOPinState, I2CMode, Simulator, USBCDC } from 'rp2040js';
import { bootromB1 } from './bootrom.mjs';

const PIN = { fanPwm: [2, 0], fanTach: [3, 1], hxData: 6, hxClock: 7, key: 24, led: 25 };
const I2C_PINS = [12, 13, 14, 15];
const MUX_ADDRESS = 0x70;
const AHT30_ADDRESS = 0x38;
const I2C_RAW_TX_EMPTY = 1 << 4;
const FLASH_START = 0x10000000;

function option(name, fallback) {
  const index = process.argv.indexOf(`--${name}`);
  return index >= 0 && index + 1 < process.argv.length ? process.argv[index + 1] : fallback;
}

const uf2Path = option('uf2', '../../.pio/build/yd_rp2040/firmware.uf2');
const usbPort = Number(option('usb-port', 4001));
const uartPort = Number(option('uart-port', 4002));
const controlPort = Number(option('control-port', 4003));

function loadUf2(path, mcu) {
  const data = fs.readFileSync(path);
  let blocks = 0;
  for (let offset = 0; offset + 512 <= data.length; offset += 512) {
    if (data.readUInt32LE(offset) !== 0x0a324655 || data.readUInt32LE(offset + 4) !== 0x9e5d5157) {
      continue;
    }
    const address = data.readUInt32LE(offset + 12);
    const size = data.readUInt32LE(offset + 16);
    mcu.flash.set(data.subarray(offset + 32, offset + 32 + size), address - FLASH_START);
    blocks += 1;
  }
  return blocks;
}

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

// Шина I2C с мультиплексором TCA9548A и датчиками AHT30 на его каналах.
class MuxBus {
  constructor(i2c) {
    this.i2c = i2c;
    this.present = false;
    this.control = 0;
    this.sensors = Array.from({ length: 8 }, () => ({ present: false, temp: 25, humidity: 40, corrupt: false }));
    this.target = null;
    this.readQueue = [];
    this.transactions = 0;
    this.events = [];
    i2c.onStart = () => i2c.completeStart();
    i2c.onConnect = (address, mode) => this.connect(address, mode);
    i2c.onWriteByte = (value) => this.write(value);
    i2c.onReadByte = () => i2c.completeRead(this.readQueue.length > 0 ? this.readQueue.shift() : 0xff);
    i2c.onStop = () => i2c.completeStop();
  }

  selectedSensor() {
    for (let channel = 0; channel < 8; channel += 1) {
      if (this.control & (1 << channel) && this.sensors[channel].present) {
        return this.sensors[channel];
      }
    }
    return null;
  }

  note(event) {
    this.events.push(event);
    if (this.events.length > 60) {
      this.events.shift();
    }
  }

  connect(address, mode) {
    this.target = null;
    this.readQueue = [];
    this.transactions += 1;
    this.note(`${mode === I2CMode.Read ? 'R' : 'W'}${address.toString(16)}`);
    if (this.present && address === MUX_ADDRESS) {
      this.target = 'mux';
      if (mode === I2CMode.Read) {
        this.readQueue = [this.control];
      }
    } else if (this.present && address === AHT30_ADDRESS) {
      const sensor = this.selectedSensor();
      if (sensor) {
        this.target = sensor;
        if (mode === I2CMode.Read) {
          this.readQueue = ahtFrame(sensor.temp, sensor.humidity);
          if (sensor.corrupt) {
            this.readQueue[6] ^= 0x5a;
          }
        }
      }
    }
    const acknowledged = this.target !== null;
    this.i2c.completeConnect(acknowledged);
    if (!acknowledged) {
      // Настоящий контроллер после отказа адреса сбрасывает очередь передачи и снова показывает
      // «очередь пуста»; rp2040js этот признак не возвращает, и драйвер ждал бы его до тайм-аута.
      this.i2c.setInterrupts(I2C_RAW_TX_EMPTY);
    }
  }

  write(value) {
    this.note(`w${value.toString(16)}`);
    if (this.target === 'mux') {
      this.control = value;
    }
    this.i2c.completeWrite(this.target !== null);
  }
}

// Тахометр кулера: два импульса на оборот, открытый коллектор с подтяжкой.
class Tach {
  constructor(pin, clock) {
    this.pin = pin;
    this.rpm = 0;
    this.level = true;
    this.halfPeriodNanos = 0;
    this.alarm = clock.createAlarm(() => this.toggle());
    pin.setInputValue(true);
  }

  setRpm(rpm) {
    this.rpm = rpm;
    this.alarm.cancel();
    this.level = true;
    this.pin.setInputValue(true);
    if (rpm > 0) {
      this.halfPeriodNanos = 60e9 / (rpm * 2) / 2;
      this.alarm.schedule(this.halfPeriodNanos);
    }
  }

  toggle() {
    this.level = !this.level;
    this.pin.setInputValue(this.level);
    this.alarm.schedule(this.halfPeriodNanos);
  }
}

// АЦП весов HX711: 10 отсчётов в секунду, 24 бита по тактам хоста и 25-й такт.
class Hx711 {
  constructor(dataPin, clockPin, clock) {
    this.dataPin = dataPin;
    this.present = false;
    this.value = 0;
    this.ready = false;
    this.bit = 0;
    this.reads = 0;
    this.alarm = clock.createAlarm(() => this.conversionDone());
    dataPin.setInputValue(true);
    clockPin.addListener((state) => this.onClock(state));
  }

  setPresent(present, value) {
    this.present = present;
    this.value = value & 0xffffff;
    this.alarm.cancel();
    this.ready = false;
    this.dataPin.setInputValue(true);
    if (present) {
      this.alarm.schedule(100e6);
    }
  }

  conversionDone() {
    this.ready = true;
    this.bit = 0;
    this.dataPin.setInputValue(false);
  }

  onClock(state) {
    if (!this.present || !this.ready) {
      return;
    }
    if (state === GPIOPinState.High) {
      this.bit += 1;
      if (this.bit <= 24) {
        this.dataPin.setInputValue(((this.value >>> (24 - this.bit)) & 1) === 1);
      } else {
        this.dataPin.setInputValue(true);
      }
    } else if (state === GPIOPinState.Low && this.bit >= 25) {
      this.ready = false;
      this.reads += 1;
      this.alarm.schedule(100e6);
    }
  }
}

// Журнал эмулятора: сообщения о нереализованных регистрах только считаются, ошибки - копятся.
const emulatorLog = { warnings: 0, errors: [] };
const quietLogger = {
  debug() {},
  info() {},
  warn() {
    emulatorLog.warnings += 1;
  },
  error(component, message) {
    emulatorLog.errors.push(`${component}: ${message}`);
    if (emulatorLog.errors.length > 50) {
      emulatorLog.errors.shift();
    }
  },
};

const simulator = new Simulator();
const mcu = simulator.rp2040;
mcu.logger = quietLogger;
mcu.loadBootrom(bootromB1);
const blocks = loadUf2(uf2Path, mcu);
mcu.core.PC = FLASH_START;

// Линии, которые на плате и на голом модуле в покое подтянуты к единице.
for (const pin of I2C_PINS) {
  mcu.gpio[pin].setInputValue(true);
}
// --key-held: вывод кнопки прижат к земле с самого включения.
mcu.gpio[PIN.key].setInputValue(!process.argv.includes('--key-held'));
// Датчик температуры кристалла (канал 4 АЦП): T = 27 - (U - 0,706 В) / 1,721 мВ.
function setChipTemp(celsius) {
  const volts = 0.706 - (celsius - 27) * 0.001721;
  mcu.adc.channelValues[4] = Math.round((volts / 3.3) * 4095);
}
setChipTemp(31);
// --no-adc-reference: модуль YD-RP2040 с незапаянной перемычкой VREF. АЦП без опоры читает полную
// шкалу на всех каналах, включая датчик кристалла (снято с настоящего модуля).
if (process.argv.includes('--no-adc-reference')) {
  mcu.adc.channelValues.fill(4095);
}
const buses = [new MuxBus(mcu.i2c[0]), new MuxBus(mcu.i2c[1])];
const tachs = PIN.fanTach.map((pin) => new Tach(mcu.gpio[pin], simulator.clock));
const scale = new Hx711(mcu.gpio[PIN.hxData], mcu.gpio[PIN.hxClock], simulator.clock);
const watchdog = mcu.peripherals[0x40058];
let watchdogTriggers = 0;
let halted = false;
watchdog.onWatchdogTrigger = () => {
  // Сторожевой таймер сработал: на железе это перезапуск. Сам перезапуск эмулятор не изображает,
  // прошивка останавливается; таймер надо выключить, иначе он срабатывает без конца.
  watchdogTriggers += 1;
  watchdog.alarm.enable = false;
  watchdog.timer.enable = false;
  halted = true;
  simulator.stop();
};

// --- USB CDC <-> TCP ---
const cdc = new USBCDC(mcu.usbCtrl);
let usbClient = null;
let usbEnumerated = false;
let usbBytesOut = 0;
cdc.onDeviceConnected = () => {
  usbEnumerated = true;
  // Эмулятор сам поднимает DTR сразу после настройки; порт «открыт», только когда есть клиент.
  if (!usbClient) {
    cdc.cdcSetControlLineState(0);
  }
};
cdc.onSerialData = (buffer) => {
  usbBytesOut += buffer.length;
  if (usbClient) {
    usbClient.write(Buffer.from(buffer));
  }
};
net
  .createServer((socket) => {
    usbClient = socket;
    socket.setNoDelay(true);
    if (usbEnumerated) {
      cdc.cdcSetControlLineState(3);
    }
    socket.on('data', (data) => {
      for (const byte of data) {
        cdc.sendSerialByte(byte);
      }
    });
    const closed = () => {
      if (usbClient === socket) {
        usbClient = null;
        if (usbEnumerated) {
          cdc.cdcSetControlLineState(0);
        }
      }
    };
    socket.on('close', closed);
    socket.on('error', closed);
  })
  .listen(usbPort, '127.0.0.1');

// --- UART1 <-> TCP ---
let uartClient = null;
let uartBytesOut = 0;
mcu.uart[1].onByte = (value) => {
  uartBytesOut += 1;
  if (uartClient) {
    uartClient.write(Buffer.from([value]));
  }
};
net
  .createServer((socket) => {
    uartClient = socket;
    socket.setNoDelay(true);
    socket.on('data', (data) => {
      for (const byte of data) {
        mcu.uart[1].feedByte(byte);
      }
    });
    const closed = () => {
      if (uartClient === socket) {
        uartClient = null;
      }
    };
    socket.on('close', closed);
    socket.on('error', closed);
  })
  .listen(uartPort, '127.0.0.1');

// --- управление «железом» ---
const startedWallMs = Date.now();
// --direct-pwm: старая плата SENSOR_HUB v1.0 - вход PWM кулера соединён с выводом модуля напрямую,
// без транзистора, и кулер видит ту же долю высокого уровня, что и вывод.
const directPwm = process.argv.includes('--direct-pwm');

function fanOutput(index) {
  const pin = PIN.fanPwm[index];
  const channel = mcu.pwm.channels[pin >> 1];
  const level = channel.cc & 0xffff;
  const period = channel.top + 1;
  const gpioHigh = Math.min(level, period) / period;
  return {
    pwm: mcu.gpio[pin].functionSelect === 4,
    period,
    gpio_high: gpioHigh,
    fan_duty: directPwm ? gpioHigh : 1 - gpioHigh,
    pwm_hz: mcu.clkSys / period,
  };
}

function boardState() {
  return {
    time_ms: simulator.clock.nanos / 1e6,
    wall_ms: Date.now() - startedWallMs,
    clk_sys: mcu.clkSys,
    usb_enumerated: usbEnumerated,
    usb_bytes_out: usbBytesOut,
    uart_bytes_out: uartBytesOut,
    fans: [fanOutput(0), fanOutput(1)],
    led: mcu.gpio[PIN.led].value === GPIOPinState.High,
    mux_control: buses.map((bus) => bus.control),
    i2c_transactions: buses.map((bus) => bus.transactions),
    hx_reads: scale.reads,
    watchdog_triggers: watchdogTriggers,
    halted,
    emulator_warnings: emulatorLog.warnings,
    emulator_errors: emulatorLog.errors.slice(-5),
    pc: mcu.core.PC >>> 0,
  };
}

function handle(command) {
  switch (command.cmd) {
    case 'state':
      break;
    case 'adc':
      // Напряжение на входе АЦП (GP26..GP29 = каналы 0..3), вольты.
      mcu.adc.channelValues[command.channel] = Math.max(0, Math.min(4095, Math.round((command.volts / 3.3) * 4095)));
      break;
    case 'i2clog':
      return { events: buses.map((bus) => bus.events.join(' ')) };
    case 'chip':
      setChipTemp(command.temp);
      break;
    case 'hub':
      // Модуль вставлен в плату хаба: оба мультиплексора отвечают.
      for (const bus of buses) {
        bus.present = command.present;
      }
      break;
    case 'mux':
      buses[command.bus].present = command.present;
      break;
    case 'aht': {
      const sensor = buses[0].sensors[command.channel];
      sensor.present = command.present ?? true;
      sensor.temp = command.temp ?? sensor.temp;
      sensor.humidity = command.humidity ?? sensor.humidity;
      sensor.corrupt = command.corrupt ?? false;
      break;
    }
    case 'tach':
      tachs[command.fan].setRpm(command.rpm);
      break;
    case 'hx':
      scale.setPresent(command.present, command.raw ?? 0);
      break;
    case 'key':
      mcu.gpio[PIN.key].setInputValue(!command.pressed);
      break;
    case 'quit':
      setTimeout(() => process.exit(0), 50);
      break;
    default:
      return { error: `unknown command ${command.cmd}` };
  }
  return boardState();
}

net
  .createServer((socket) => {
    let pending = '';
    socket.on('data', (data) => {
      pending += data.toString('utf8');
      let newline = pending.indexOf('\n');
      while (newline >= 0) {
        const line = pending.slice(0, newline).trim();
        pending = pending.slice(newline + 1);
        if (line) {
          let reply;
          try {
            reply = handle(JSON.parse(line));
          } catch (error) {
            reply = { error: String(error) };
          }
          socket.write(`${JSON.stringify(reply)}\n`);
        }
        newline = pending.indexOf('\n');
      }
    });
    socket.on('error', () => {});
  })
  .listen(controlPort, '127.0.0.1');

console.log(`firmware: ${uf2Path} (${blocks} blocks)`);
console.log(`usb cdc: tcp ${usbPort}, uart: tcp ${uartPort}, control: tcp ${controlPort}`);
simulator.execute();
