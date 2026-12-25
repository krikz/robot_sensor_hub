// Модель дальномера VL53L5CX (сетка 8x8) на шине I2C: то, что видит хост, без самой оптики.
//
// Написана по открытому драйверу ST (ULD 1.3.9, ../../third_party/vl53l5cx_uld): страницы регистров,
// перезапуск, загрузка программы, почтовый ящик 0x2C00..0x2FFF, настройки и кадры. Программу датчика
// модель не исполняет, а сверяет с таблицей ST. Чего настоящий датчик не простил бы хосту, копится
// в violations. Точных времён ответа ST не публикует: здесь они просто не нулевые.
import { createHash } from 'node:crypto';
import fs from 'node:fs';

export const VL53L5CX_ADDRESS = 0x29;

const ZONES_MAX = 64;
const PAGE_REGISTER = 0x7fff;
const PAGES = [0x00, 0x01, 0x02, 0x09, 0x0a, 0x0b];
const PROGRAM_PAGES = new Map([
  [0x09, 0x00000],
  [0x0a, 0x08000],
  [0x0b, 0x10000],
]);
const PROGRAM_SIZE = 0x15000;
const MAIL_START = 0x2c00;
const MAIL_DATA = 0x2c04;
const MAIL_END = 0x3000; // первый адрес за ящиком; команду запускает запись последнего байта
const NVM_SIZE = 492;
const OFFSET_SIZE = 488;
const FRAME_HEADER = 16;
const FRAME_FOOTER = 8;

// Блоки кадра, которые модель заполняет по сцене; в остальных - узор.
const TARGETS_BLOCK = 0xdb84;
const DISTANCE_BLOCK = 0xdf44;
const STATUS_BLOCK = 0xe084;
const FILLER = 0xa5;

// Настройки датчика (DCI), от которых зависит пуск: байтовые адреса, порядок байт хоста.
const DCI_FRAME_SIZE = 0x5448;
const DCI_ZONES = 0x5450;
const DCI_RATE = 0x5459;
const DCI_OUTPUT_CONFIG = 0xd968;
const DCI_OUTPUT_ENABLES = 0xd970;
const DCI_OUTPUT_LIST = 0xd980;
const OUTPUT_BLOCKS = 12;

const MS = 1e6;
const RESET_PULSE = 1 * MS;
const RESET_TIME = 20 * MS;
const RESET_QUIET = 100 * MS; // столько после перезапуска ST датчик не трогает
const HANDSHAKE_TIME = 1 * MS;
const BOOT_TIME = 15 * MS;
const NVM_TIME = 10 * MS;
const SETTING_TIME = 2 * MS;
const TABLE_TIME = 5 * MS;
const CONFIGURATION_TIME = 20 * MS;

const hex = (value, digits) => value.toString(16).toUpperCase().padStart(digits, '0');
const sha256 = (bytes) => createHash('sha256').update(bytes).digest('hex');

// Таблица из заголовка ST. Одна её ячейка бывает макросом, но не в программе датчика.
function stTable(name) {
  const header = new URL('../../third_party/vl53l5cx_uld/vl53l5cx_buffers.h', import.meta.url);
  const source = fs.readFileSync(header, 'latin1');
  const start = source.indexOf('{', source.indexOf(`${name}[]`));
  const cells = source.slice(start, source.indexOf('}', start)).match(/0x[0-9a-fA-F]+/g);
  return Uint8Array.from(cells, Number);
}

const PROGRAM_HASH = sha256(stTable('VL53L5CX_FIRMWARE'));

// Датчик хранит слова старшим байтом вперёд, хост переставляет их после чтения и перед записью.
function swapWords(bytes) {
  const swapped = new Uint8Array(bytes.length);
  for (let at = 0; at + 3 < bytes.length; at += 4) {
    swapped[at] = bytes[at + 3];
    swapped[at + 1] = bytes[at + 2];
    swapped[at + 2] = bytes[at + 1];
    swapped[at + 3] = bytes[at];
  }
  return swapped;
}

// Калибровка с завода: содержимое неважно, важно, что оно всегда одно и то же и с переполнениями.
function noise(size) {
  const bytes = new Uint8Array(size);
  let value = 20251225;
  for (let at = 0; at < size; at += 1) {
    value = (Math.imul(value, 1103515245) + 12345) >>> 0;
    bytes[at] = (value >>> 16) & 0xff;
  }
  return bytes;
}

// Длина содержимого блока: вид 1..12 - байт на ячейку, иначе число ячеек и есть длина.
const blockLength = (type, count) => (type >= 1 && type <= 12 ? type * count : count);

export class Vl53l5cx {
  // nanos - функция, текущее время в наносекундах.
  constructor(nanos) {
    this.nanos = nanos;
    this.present = false;
    this.chipId = 0xf0;
    this.chipRevision = 0x02;
    this.hang = false; // держит SDA; изображает это шина, см. i2c_bus.mjs
    this.nackEvery = 0; // не отвечать на каждое N-е обращение
    this.corruptUploads = 0; // столько ближайших загрузок программы дойдёт с ошибкой
    this.bootStatus = 0x01; // что показывает 0x0006 после удачного запуска программы
    this.scene = {
      distance: new Array(ZONES_MAX).fill(1000),
      status: new Array(ZONES_MAX).fill(5),
      targets: new Array(ZONES_MAX).fill(1),
      step: 0, // на столько миллиметров каждый кадр дальше прошлого, по кругу из восьми
    };
    this.begins = 0;
    this.uploads = 0;
    this.starts = 0;
    this.violations = [];
    this.log = [];
    this.lastStop = nanos();
    this.gap = 0;
    this.powerOn();
  }

  violate(text) {
    if (this.violations.length < 20) {
      this.violations.push(`${(this.nanos() / MS).toFixed(1)} мс: ${text}`);
    }
  }

  // --- питание, перезапуск, программа датчика ---

  powerOn() {
    this.reset();
    this.resetReadyAt = this.nanos();
    this.quietUntil = this.nanos();
  }

  reset() {
    this.page = 0x02;
    this.registers = new Map();
    this.pulseFrom = null;
    this.pulseDone = false;
    this.handshakeAt = null;
    this.uploadAllowed = false;
    this.program = new Uint8Array(PROGRAM_SIZE);
    this.programTouched = false;
    this.boot = null;
    this.startAllowed = false;
    this.ranging = null;
    this.frame = new Uint8Array(0);
    this.frameNumber = -1;
    this.mail = new Uint8Array(MAIL_END - MAIL_START);
    this.mailFresh = new Uint8Array(MAIL_END - MAIL_START);
    this.answer = null;
    // До настройки в памяти не нули: хост, который пишет настройку, не прочитав её, на этом попадётся.
    this.dci = Uint8Array.from({ length: 0x10000 }, (_, at) => (at * 37 + 11) & 0xff);
    this.pointer = 0;
    this.start = 0;
    this.addressBytes = 0;
    this.written = [];
    this.touched = false;
  }

  restart() {
    this.reset();
    this.resetReadyAt = this.nanos() + RESET_TIME;
    this.quietUntil = this.nanos() + RESET_QUIET;
  }

  bootProgram() {
    this.uploads += 1;
    this.uploadAllowed = false;
    let healthy = true;
    if (sha256(this.program) !== PROGRAM_HASH) {
      this.violate('программа датчика не совпала с таблицей ST');
      healthy = false;
    }
    if (this.registers.get(0x0116) !== 0x42) {
      this.violate('запуск программы без 0x0116=42');
      healthy = false;
    }
    if (this.corruptUploads > 0) {
      this.corruptUploads -= 1;
      healthy = false;
    }
    this.boot = { at: this.nanos() + BOOT_TIME, healthy };
  }

  stage() {
    if (!this.present) {
      return 'off';
    }
    if (this.ranging) {
      return 'ranging';
    }
    if (this.boot && this.boot.healthy && this.nanos() >= this.boot.at) {
      return 'ready';
    }
    return this.programTouched ? 'loaded' : 'idle';
  }

  // --- обмен по шине ---

  // Обращение по адресу датчика; false - не ответил. Чтение идёт с адреса, оставленного записью.
  begin(isRead) {
    if (!this.present) {
      return false;
    }
    this.begins += 1;
    if (this.nackEvery > 0 && this.begins % this.nackEvery === 0) {
      return false;
    }
    const time = this.nanos();
    if (time < this.quietUntil) {
      this.violate('обмен раньше 100 мс после перезапуска');
      this.quietUntil = time;
    }
    if (!isRead) {
      this.gap = time - this.lastStop;
      this.addressBytes = 0;
      this.pointer = 0;
      this.written = [];
      this.touched = false;
    }
    return true;
  }

  write(byte) {
    if (this.addressBytes < 2) {
      this.addressBytes += 1;
      this.pointer = ((this.pointer << 8) | byte) & 0xffff;
      this.start = this.pointer;
      return;
    }
    this.written.push(byte);
    // Последний байт страницы программы лежит по тому же адресу, что и выбор страницы.
    if (this.start === PAGE_REGISTER) {
      this.selectPage(byte);
    } else {
      this.store(this.pointer, byte);
    }
    this.pointer = (this.pointer + 1) & 0xffff;
  }

  read() {
    const value = this.start === PAGE_REGISTER ? this.page : this.load(this.pointer);
    this.touched = this.start === PAGE_REGISTER;
    this.pointer = (this.pointer + 1) & 0xffff;
    return value;
  }

  stop() {
    this.lastStop = this.nanos();
    if (this.written.length > 0 || this.touched) {
      this.record();
    }
    this.written = [];
    this.touched = false;
  }

  selectPage(page) {
    if (!PAGES.includes(page)) {
      this.violate(`неизвестная страница ${hex(page, 2)}`);
    }
    this.page = page;
  }

  store(address, byte) {
    if (PROGRAM_PAGES.has(this.page)) {
      this.storeProgram(PROGRAM_PAGES.get(this.page) + address, byte);
    } else if (this.page !== 0x02) {
      this.storeRegister((this.page << 16) | address, byte);
    } else if (address >= MAIL_START && address < MAIL_END) {
      this.storeMail(address - MAIL_START, byte);
    } else if (address === 0x0003 && byte === 0x0d) {
      this.handshakeAt = this.nanos() + HANDSHAKE_TIME;
    } else {
      this.violate(`запись ${hex(byte, 2)} на странице 2 по адресу ${hex(address, 4)}`);
    }
  }

  load(address) {
    if (this.page === 0x02) {
      return address >= MAIL_START && address < MAIL_END ? this.loadMail(address) : this.loadFrame(address);
    }
    const register = (this.page << 16) | address;
    const time = this.nanos();
    switch (register) {
      case 0x00000:
        return this.chipId;
      case 0x00001:
        return this.chipRevision;
      case 0x00006:
        if (this.boot) {
          return time < this.boot.at ? 0x00 : this.boot.healthy ? this.bootStatus : 0x80;
        }
        return time < this.resetReadyAt ? 0x00 : 0x01;
      case 0x00007:
        return this.boot && !this.boot.healthy && time >= this.boot.at ? 0x5a : 0x00;
      case 0x10021:
        return this.handshakeAt !== null && time >= this.handshakeAt ? 0x10 : 0x00;
      default:
        return this.registers.get(register) ?? 0;
    }
  }

  storeProgram(at, byte) {
    if (!this.uploadAllowed) {
      this.violate('запись программы без разрешения');
      this.uploadAllowed = true;
    }
    if (at >= PROGRAM_SIZE) {
      this.violate(`программа вышла за ${hex(PROGRAM_SIZE, 5)}`);
      return;
    }
    this.programTouched = true;
    this.program[at] = byte;
  }

  storeRegister(register, byte) {
    const previous = this.registers.get(register);
    this.registers.set(register, byte);
    const time = this.nanos();
    if (register === 0x0000f && byte === 0x43) {
      this.pulseFrom = time;
    } else if (register === 0x0000f && this.pulseFrom !== null) {
      if (time - this.pulseFrom < RESET_PULSE) {
        this.violate('импульс перезапуска короче миллисекунды');
      }
      this.pulseFrom = null;
      this.pulseDone = true;
    } else if (register === 0x0000a && byte === 0x01 && this.pulseDone) {
      this.restart();
    } else if (register === 0x10020 && byte === 0x07) {
      if (this.handshakeAt === null || time < this.handshakeAt) {
        this.violate('загрузка программы без ответа на 0x0003=0D');
      }
      this.handshakeAt = null;
    } else if (register === 0x10020 && byte === 0x06) {
      this.uploadAllowed = true;
    } else if (register === 0x0000b && byte === 0x01 && previous === 0x00) {
      this.bootProgram();
    } else if (register === 0x00009) {
      this.startAllowed = byte === 0x05;
      if (byte === 0x04) {
        this.halt();
      }
    }
  }

  // --- почтовый ящик: команды и ответы ---

  storeMail(at, byte) {
    if (this.answer && this.nanos() < this.answer.at) {
      this.violate('новая команда раньше ответа на прошлую');
      this.answer = null;
    }
    this.mail[at] = byte;
    this.mailFresh[at] = 1;
    if (at === this.mail.length - 1) {
      this.runMail();
    }
  }

  loadMail(address) {
    const ready = this.answer !== null && this.nanos() >= this.answer.at;
    if (address < MAIL_DATA) {
      return ready ? this.answer.status[address - MAIL_START] : 0x00;
    }
    if (!ready) {
      this.violate('чтение ответа до его готовности');
      return 0x00;
    }
    return this.answer.data[address - MAIL_DATA] ?? 0x00;
  }

  reply(delay, data = new Uint8Array(0), status = [0x00, 0x03, 0x00, 0x00]) {
    this.answer = { at: this.nanos() + delay, data, status };
  }

  refuse(reason) {
    this.violate(reason);
    this.reply(SETTING_TIME, new Uint8Array(0), [0x00, 0x00, 0x80, 0x00]);
  }

  // Посылка кончается адресатом, операцией и длиной; длина считается без этих четырёх байт.
  runMail() {
    const [target, operation, high, low] = this.mail.subarray(-4);
    const size = ((high << 8) | low) + 4;
    const from = this.mail.length - size;
    const complete = from >= 0 && this.mailFresh.subarray(from).every((fresh) => fresh === 1);
    this.mailFresh.fill(0);
    if (this.stage() !== 'ready' && this.stage() !== 'ranging') {
      this.refuse('команда датчику, у которого не запущена программа');
      return;
    }
    if (!complete) {
      this.refuse(`посылка записана не целиком: объявлено ${size} байт`);
      return;
    }
    if (operation === 0x03) {
      this.startRanging();
      return;
    }
    const packet = this.mail.slice(from);
    const body = packet.subarray(0, size - 8);
    const guard = [...packet.subarray(size - 8, size - 4)];
    if (size < 12 || guard.join() !== '0,0,0,15') {
      this.refuse(`посылка без хвоста 00 00 00 0F: ${guard.join(' ')}`);
    } else if (operation === 0x02 && target === 0x02) {
      this.reply(NVM_TIME, noise(NVM_SIZE), [0x02, 0x00, 0x00, 0x00]);
    } else if (operation === 0x02 && target === 0x00) {
      this.readSetting(body);
    } else if (operation === 0x01 && this.ranging) {
      this.refuse('настройка во время измерений');
    } else if (operation === 0x01 && target === 0x03) {
      if (size === OFFSET_SIZE) {
        this.reply(TABLE_TIME);
      } else {
        this.refuse(`калибровка длиной ${size} байт`);
      }
    } else if (operation === 0x01 && (target === 0x05 || target === 0x00)) {
      this.writeSettings(body);
    } else {
      this.refuse(`неизвестная команда ${hex(target, 2)} ${hex(operation, 2)}`);
    }
  }

  readSetting(header) {
    const index = (header[0] << 8) | header[1];
    const size = (header[2] << 4) | (header[3] >> 4);
    const data = new Uint8Array(4 + size + 8).fill(FILLER);
    data.set(header, 0);
    data.set(swapWords(this.dci.subarray(index, index + size)), 4);
    this.reply(SETTING_TIME, data);
  }

  // Цепочка блоков: номер 16 бит, число ячеек 12 бит, вид 4 бита, затем содержимое.
  writeSettings(chain) {
    let at = 0;
    while (at + 4 <= chain.length) {
      const index = (chain[at] << 8) | chain[at + 1];
      const count = (chain[at + 2] << 4) | (chain[at + 3] >> 4);
      const length = blockLength(chain[at + 3] & 0x0f, count);
      at += 4;
      if (at + length > chain.length) {
        break;
      }
      this.dci.set(swapWords(chain.subarray(at, at + length)), index);
      at += length;
    }
    if (at !== chain.length) {
      this.refuse('настройки не разобрались на блоки без остатка');
      return;
    }
    this.reply(chain.length > 900 ? CONFIGURATION_TIME : chain.length > 400 ? TABLE_TIME : SETTING_TIME);
  }

  // --- измерения ---

  startRanging() {
    const view = new DataView(this.dci.buffer);
    const zones = this.dci[DCI_ZONES] * this.dci[DCI_ZONES + 1];
    const rate = this.dci[DCI_RATE];
    const enables = view.getUint32(DCI_OUTPUT_ENABLES, true);
    const blocks = [];
    let size = FRAME_HEADER + FRAME_FOOTER;
    for (let number = 0; number < OUTPUT_BLOCKS; number += 1) {
      if ((enables >>> number) & 1) {
        const word = view.getUint32(DCI_OUTPUT_LIST + 4 * number, true);
        const type = word & 0x0f;
        const count = (word >>> 4) & 0xfff;
        blocks.push({ word, index: word >>> 16, perZone: type >= 1 && type <= 12, count, length: blockLength(type, count) });
        size += 4 + blockLength(type, count);
      }
    }
    if (!this.startAllowed) {
      this.refuse('пуск без разрешения (страница 0, 0x0009=05)');
    } else if (zones !== 16 && zones !== 64) {
      this.refuse(`пуск с сеткой на ${zones} зон`);
    } else if (rate < 1 || rate > (zones === 64 ? 15 : 60)) {
      this.refuse(`пуск с частотой ${rate} Гц`);
    } else if (blocks.some((block) => block.perZone && block.count !== zones)) {
      this.refuse('в составе кадра не та сетка');
    } else if (view.getUint32(DCI_OUTPUT_CONFIG, true) !== size) {
      this.refuse(`размер кадра объявлен неверно, должен быть ${size}`);
    } else {
      this.halt();
      this.starts += 1;
      this.ranging = { from: this.nanos(), period: 1e9 / rate, side: Math.sqrt(zones), rate, zones, blocks, size };
      this.frameNumber = -1;
      view.setUint16(DCI_FRAME_SIZE, size, true);
      this.reply(SETTING_TIME);
    }
  }

  // Остановленный датчик оставляет в памяти последний кадр.
  halt() {
    this.refreshFrame();
    this.ranging = null;
  }

  // Кадр сменяется по часам, в том числе посреди чтения: байты до и после смены - от разных кадров.
  refreshFrame() {
    if (!this.ranging) {
      return;
    }
    const number = Math.floor((this.nanos() - this.ranging.from) / this.ranging.period) - 1;
    if (number > this.frameNumber) {
      this.frameNumber = number;
      this.frame = this.buildFrame(number);
    }
  }

  loadFrame(address) {
    this.refreshFrame();
    return this.frame[address] ?? 0x00;
  }

  buildFrame(number) {
    const { size, zones, blocks } = this.ranging;
    const frame = new Uint8Array(size).fill(FILLER);
    const view = new DataView(frame.buffer);
    frame.set([0x10, 0x05, 0x05, number % 255, 0x00, 0x00, 0x00, 0x00], 0);
    const identifier = (number * 257 + 1) & 0xffff;
    view.setUint16(8, identifier);
    view.setUint16(size - 4, identifier);
    let at = FRAME_HEADER;
    for (const { word, index, length } of blocks) {
      view.setUint32(at, word, true);
      at += 4;
      for (let zone = 0; zone < zones; zone += 1) {
        if (index === TARGETS_BLOCK) {
          frame[at + zone] = this.scene.targets[zone];
        } else if (index === STATUS_BLOCK) {
          frame[at + zone] = this.scene.status[zone];
        } else if (index === DISTANCE_BLOCK) {
          const distance = this.scene.distance[zone] + this.scene.step * (number % 8);
          view.setInt16(at + 2 * zone, Math.round(distance * 4), true);
        }
      }
      at += length;
    }
    return swapWords(frame);
  }

  // --- журнал записей: по нему прошивку сверяют с драйвером ST ---

  // Подряд идущие записи склеиваются: ST пишет посылку одним обменом, прошивка - кусками.
  record() {
    const last = this.log.at(-1);
    if (this.touched) {
      this.log.push({ kind: 'touch', gap: this.gap });
    } else if (this.start === PAGE_REGISTER) {
      this.log.push({ kind: 'page', gap: this.gap, bytes: this.written });
    } else if (last && last.kind === 'write' && last.page === this.page && last.address + last.bytes.length === this.start) {
      last.bytes = last.bytes.concat(this.written);
    } else {
      this.log.push({ kind: 'write', gap: this.gap, page: this.page, address: this.start, bytes: this.written });
    }
  }

  formattedLog() {
    return this.log.map(({ kind, gap, page, address, bytes }) => {
      let what = 'touch';
      if (kind === 'page') {
        what = `page ${bytes.map((byte) => hex(byte, 1)).join(' ')}`;
      } else if (kind === 'write') {
        const content =
          bytes.length > 64
            ? `${bytes.length} sha256=${sha256(Uint8Array.from(bytes)).slice(0, 16)}`
            : bytes.map((byte) => hex(byte, 2)).join(' ');
        what = `${hex(page, 1)}:${hex(address, 4)} ${content}`;
      }
      return { what, gap_ms: gap / MS };
    });
  }

  // --- управление из теста ---

  configure(options) {
    if (options.present !== undefined && options.present !== this.present) {
      this.present = options.present;
      this.powerOn();
    }
    // Кадр, который уже готов, остаётся со старой сценой; новая - со следующего.
    this.refreshFrame();
    for (const name of ['distance', 'status', 'targets', 'step']) {
      this.scene[name] = options[name] ?? this.scene[name];
    }
    this.chipId = options.id ?? this.chipId;
    this.chipRevision = options.revision ?? this.chipRevision;
    this.hang = options.hang ?? this.hang;
    this.nackEvery = options.nack_every ?? this.nackEvery;
    this.corruptUploads = options.corrupt_uploads ?? this.corruptUploads;
    this.bootStatus = options.boot_status ?? this.bootStatus;
    if (options.reset_log) {
      this.log = [];
    }
  }

  state() {
    this.refreshFrame();
    return {
      stage: this.stage(),
      side: this.ranging?.side ?? 0,
      rate_hz: this.ranging?.rate ?? 0,
      uploads: this.uploads,
      starts: this.starts,
      frames: this.ranging ? this.frameNumber + 1 : 0,
      violations: this.violations,
    };
  }
}
