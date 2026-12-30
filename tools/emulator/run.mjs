#!/usr/bin/env node
// Прогон прошивки платы датчиков в эмуляторе RP2040 (rp2040js), без железа.
//
//   npm install && npm run bootrom
//   node run.mjs --uf2 ../../.pio/build/yd_rp2040/firmware.uf2
//
// USB CDC платы выведен на TCP-порт 4001, UART - на 4002 (pyserial: socket://127.0.0.1:4001).
// Порт 4003 - управление «железом» строками JSON: напряжения на входах АЦП, датчики AHT30 и
// дальномеры VL53L5CX за мультиплексорами, датчики воды и газа, тахометры, весы, плата питания, кнопка; в ответ -
// состояние выходов платы, а на команды tof и gas - состояние датчика.
import fs from 'node:fs';
import net from 'node:net';
import { GPIOPinState, Simulator, USBCDC } from 'rp2040js';
import { bootromB1 } from './bootrom.mjs';
import { MuxBus } from './i2c_bus.mjs';

const PIN = {
  fanPwm: [2, 0],
  fanTach: [3, 1],
  hxData: 6,
  hxClock: 7,
  powerOff: 16,
  estop: 17,
  water: [18, 19],
  key: 24,
  led: 25,
};
const ADC_V12 = 3;
const I2C_PINS = [12, 13, 14, 15];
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

// Датчик воды: две дорожки между выводом и землёй. Сухо - вывод поднимает только его же подтяжка, и не сразу:
// сперва заряжается провод. Мокро - вода сажает его на землю.
class WaterProbe {
  constructor(pin, clock) {
    this.pin = pin;
    this.clock = clock;
    this.wet = false;
    this.pulledUp = false;
    this.pulledUpNanos = 0;
    this.sinceNanos = 0;
    this.charged = clock.createAlarm(() => pin.setInputValue(true));
    pin.addListener((state) => this.onPull(state === GPIOPinState.InputPullUp));
  }

  onPull(up) {
    if (up === this.pulledUp) {
      return;
    }
    this.pulledUp = up;
    if (up) {
      this.sinceNanos = this.clock.nanos;
    } else {
      this.pulledUpNanos += this.clock.nanos - this.sinceNanos;
    }
    this.settle();
  }

  setWet(wet) {
    this.wet = wet;
    this.settle();
  }

  settle() {
    this.charged.cancel();
    if (this.pulledUp && !this.wet) {
      this.charged.schedule(200e3);
    } else {
      this.pin.setInputValue(false);
    }
  }
}

// Плата питания РОББОКСа: сигнал «выключись» длиннее 5 мс снимает питание через 0,8 с, и 12 В хаба пропадают
// (сам модуль живёт от USB, как на столе). Цепь грибка: единица - не нажат, ноль - нажат или обрыв.
class PowerBoard {
  constructor(offPin, estopPin, clock, cutPower) {
    this.estopPin = estopPin;
    this.clock = clock;
    this.obeys = true;
    this.signal = false;
    this.signals = [];
    this.startedNanos = 0;
    this.cut = clock.createAlarm(cutPower);
    this.heard = clock.createAlarm(() => {
      if (this.obeys) {
        this.cut.schedule(800e6);
      }
    });
    this.glitchOver = clock.createAlarm(() => estopPin.setInputValue(true));
    estopPin.setInputValue(false);
    offPin.addListener((state) => this.onSignal(state === GPIOPinState.High));
  }

  onSignal(high) {
    if (high === this.signal) {
      return;
    }
    this.signal = high;
    if (high) {
      this.startedNanos = this.clock.nanos;
      this.heard.schedule(5e6);
    } else {
      this.signals.push((this.clock.nanos - this.startedNanos) / 1e6);
      this.heard.cancel();
    }
  }

  // estop - нажат ли грибок; glitch_ms - провал в цепи грибка на столько миллисекунд; obeys - слушается ли сигнала.
  configure({ estop, glitch_ms, obeys }) {
    if (estop !== undefined) {
      this.estopPin.setInputValue(!estop);
    }
    if (glitch_ms !== undefined) {
      this.estopPin.setInputValue(false);
      this.glitchOver.schedule(glitch_ms * 1e6);
    }
    if (obeys !== undefined) {
      this.obeys = obeys;
    }
  }

  state() {
    return { signal: this.signal, signal_started_ms: this.startedNanos / 1e6, finished_signals_ms: this.signals };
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
const buses = [
  new MuxBus({ mcu, clock: simulator.clock, index: 0, sda: 12, reset: 10 }),
  new MuxBus({ mcu, clock: simulator.clock, index: 1, sda: 14, reset: 11 }),
];
const tachs = PIN.fanTach.map((pin) => new Tach(mcu.gpio[pin], simulator.clock));
const scale = new Hx711(mcu.gpio[PIN.hxData], mcu.gpio[PIN.hxClock], simulator.clock);
const powerBoard = new PowerBoard(mcu.gpio[PIN.powerOff], mcu.gpio[PIN.estop], simulator.clock, () => {
  mcu.adc.channelValues[ADC_V12] = 0;
});
const waterProbes = PIN.water.map((pin) => new WaterProbe(mcu.gpio[pin], simulator.clock));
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
    i2c_busy_ms: buses.map((bus) => bus.busyNanos / 1e6),
    hx_reads: scale.reads,
    power_board: powerBoard.state(),
    water_pull_up_ms: waterProbes.map((probe) => probe.pulledUpNanos / 1e6),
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
        bus.setMuxPresent(command.present);
      }
      break;
    case 'mux':
      buses[command.bus].setMuxPresent(command.present);
      break;
    case 'aht':
      buses[0].configureSensor(command.channel, command);
      break;
    case 'gas':
      return buses[0].configureGasSensor(command.channel, command).state();
    case 'water':
      waterProbes[command.sensor].setWet(command.wet);
      break;
    case 'tof': {
      // Дальномер на канале I2C1; ключи - в Vl53l5cx.configure, log - ещё и журнал записей.
      const rangefinder = buses[1].configureRangefinder(command.channel, command);
      return command.log ? { ...rangefinder.state(), log: rangefinder.formattedLog() } : rangefinder.state();
    }
    case 'tach':
      tachs[command.fan].setRpm(command.rpm);
      break;
    case 'hx':
      scale.setPresent(command.present, command.raw ?? 0);
      break;
    case 'power_board':
      powerBoard.configure(command);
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
