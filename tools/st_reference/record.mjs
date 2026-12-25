#!/usr/bin/env node
// Эталон для прошивки: что драйвер ST пишет в датчик и как читает его кадры.
//
//   node record.mjs                  - записать host/tests/data/vl53l5cx_reference.json
//   node record.mjs --check          - сверить этот файл с тем, что получается сейчас
//   node record.mjs --docker <образ> - собирать и запускать в контейнере, если на машине нет gcc
//
// Драйвер ST собран целиком (main.c, platform.c) и вместо шины говорит с моделью датчика - той же, с которой
// в эмуляторе работает прошивка. Время здесь своё: обмен идёт на 400 кГц, паузы - те, что просит драйвер.
import { spawn, spawnSync } from 'node:child_process';
import fs from 'node:fs';
import os from 'node:os';
import path from 'node:path';
import { fileURLToPath } from 'node:url';
import { Vl53l5cx } from '../emulator/vl53l5cx.mjs';

const REPOSITORY = fileURLToPath(new URL('../../', import.meta.url));
const REFERENCE = path.join(REPOSITORY, 'host/tests/data/vl53l5cx_reference.json');
const VENDOR = 'third_party/vl53l5cx_uld';
const SOURCES = ['tools/st_reference/main.c', 'tools/st_reference/platform.c', `${VENDOR}/vl53l5cx_api.c`];
const COMPILE = ['-O1', '-I', VENDOR, ...SOURCES];

const BIT_NANOS = 2500;
const MS = 1e6;

// Сцена: все состояния зоны, какие отдаёт датчик, расстояния до предела поля и чуть ниже нуля.
const STATUSES = [5, 9, 6, 5, 4, 5, 10, 0, 5, 255, 13, 9, 2, 12, 5, 8, 1, 3, 7, 11];
const TARGETS = [1, 1, 2, 1, 1, 0, 1, 3, 1, 1, 4];
const DISTANCES = [20, 350.25, 1000, 0, 4000, 199.75, -0.5, 1503, 61.5, -12, 8191.75, 1];
const zones = Array.from({ length: 64 }, (_, zone) => zone);
const SCENE = {
  distance: zones.map((zone) => DISTANCES[zone % DISTANCES.length] + (zone % 5 === 0 ? 0 : -(zone % 3))),
  status: zones.map((zone) => STATUSES[zone % STATUSES.length]),
  targets: zones.map((zone) => TARGETS[zone % TARGETS.length]),
};

function option(name) {
  const index = process.argv.indexOf(name);
  return index >= 0 ? process.argv[index + 1] : undefined;
}

function startDriver(folder) {
  const image = option('--docker');
  if (image) {
    const script = `cd /repo && gcc ${COMPILE.join(' ')} -o /tmp/st_reference && /tmp/st_reference`;
    const mount = `${path.resolve(REPOSITORY).replaceAll('\\', '/')}:/repo:ro`;
    return spawn('docker', ['run', '--rm', '-i', '-v', mount, '--entrypoint', 'sh', image, '-c', script], {
      stdio: ['pipe', 'pipe', 'inherit'],
    });
  }
  const program = path.join(folder, 'st_reference');
  const built = spawnSync('gcc', [...COMPILE, '-o', program], { cwd: REPOSITORY, stdio: 'inherit' });
  if (built.status !== 0) {
    throw new Error('драйвер ST не собрался');
  }
  return spawn(program, { stdio: ['pipe', 'pipe', 'inherit'] });
}

// Шина между драйвером и моделью.
class Wire {
  constructor() {
    this.nanos = 0;
    this.sensor = new Vl53l5cx(() => this.nanos);
    this.sensor.configure({ present: true, ...SCENE });
  }

  address(isRead) {
    this.nanos += 10 * BIT_NANOS;
    return this.sensor.begin(isRead);
  }

  send(bytes) {
    for (const byte of bytes) {
      this.nanos += 9 * BIT_NANOS;
      this.sensor.write(byte);
    }
  }

  stop() {
    this.nanos += BIT_NANOS;
    this.sensor.stop();
  }

  write(address, bytes) {
    this.address(false);
    this.send(address);
    this.send(bytes);
    this.stop();
  }

  read(address, size) {
    this.address(false);
    this.send(address);
    this.address(true);
    const bytes = Buffer.alloc(size);
    for (let at = 0; at < size; at += 1) {
      this.nanos += 9 * BIT_NANOS;
      bytes[at] = this.sensor.read();
    }
    this.stop();
    return bytes;
  }

  // Записи с прошлого вызова: пауза перед записью в целых миллисекундах и сама запись.
  takeLog() {
    const log = this.sensor.formattedLog().map(({ what, gap_ms: gap }) => [Math.floor(gap), what]);
    this.sensor.configure({ reset_log: true });
    return log;
  }
}

// Один запрос драйвера из начала буфера: сколько байт он занял и что ответить; null - пришёл не целиком.
function serve(buffer, wire, events) {
  const code = buffer.length > 0 ? String.fromCharCode(buffer[0]) : '';
  const headerSize = code === 'W' || code === 'R' ? 7 : 5;
  if (buffer.length < headerSize) {
    return null;
  }
  const number = buffer.readUInt32BE(headerSize - 4);
  const size = headerSize + (code === 'W' || code === 'J' ? number : 0);
  if (buffer.length < size) {
    return null;
  }
  const content = buffer.subarray(headerSize, size);
  switch (code) {
    case 'W':
      wire.write(buffer.subarray(1, 3), content);
      return { size, reply: Buffer.of(0) };
    case 'R':
      return { size, reply: Buffer.concat([Buffer.of(0), wire.read(buffer.subarray(1, 3), number)]) };
    case 'D':
      wire.nanos += number * MS;
      return { size, reply: Buffer.of(0) };
    case 'J':
      events.push({ ...JSON.parse(content.toString('utf8')), log: wire.takeLog() });
      return { size, reply: Buffer.alloc(0) };
    default:
      throw new Error(`непонятный запрос драйвера: ${buffer.subarray(0, 16).toString('hex')}`);
  }
}

function talk(driver, wire) {
  return new Promise((resolve, reject) => {
    const events = [];
    let pending = Buffer.alloc(0);
    driver.stdout.on('data', (data) => {
      pending = Buffer.concat([pending, data]);
      try {
        let served = serve(pending, wire, events);
        while (served) {
          pending = pending.subarray(served.size);
          driver.stdin.write(served.reply);
          served = serve(pending, wire, events);
        }
      } catch (error) {
        driver.kill();
        reject(error);
      }
    });
    driver.stdin.on('error', () => {});
    driver.on('error', reject);
    driver.on('close', (code) => (code === 0 ? resolve(events) : reject(new Error(`драйвер ST завершился с кодом ${code}: ${JSON.stringify(events.at(-1))}`))));
  });
}

// Массивы чисел и записи журнала - по одной строке.
function format(reference) {
  const inline = (_, body) => `[${body.replace(/\s*\n\s*/g, ' ')}]`;
  return `${JSON.stringify(reference, null, 1)
    .replace(/\[\s+((?:-?[\d.]+,\s+)*-?[\d.]+)\s+\]/g, inline)
    .replace(/\[\s+(\d+,\s+"[^"]*")\s+\]/g, inline)}\n`;
}

async function record() {
  const folder = fs.mkdtempSync(path.join(os.tmpdir(), 'st_reference-'));
  try {
    const wire = new Wire();
    const events = await talk(startDriver(folder), wire);
    const { violations } = wire.sensor.state();
    if (violations.length > 0) {
      throw new Error(`модель датчика недовольна драйвером ST:\n${violations.join('\n')}`);
    }
    return format({
      driver: 'STM32 VL53L5CX ULD 1.3.9',
      scene: SCENE,
      calls: events.filter((event) => event.log.length > 0).map(({ call, log }) => ({ call, log })),
      frames: events.filter((event) => event.zones).map(({ size, zones: values }) => ({ size, zones: values })),
    });
  } finally {
    fs.rmSync(folder, { recursive: true, force: true });
  }
}

const recorded = await record();
if (process.argv.includes('--check')) {
  const stored = fs.readFileSync(REFERENCE, 'utf8').replaceAll('\r\n', '\n').split('\n');
  const fresh = recorded.split('\n');
  const line = fresh.findIndex((text, index) => text !== stored[index]);
  if (line >= 0 || stored.length !== fresh.length) {
    console.error(`эталон устарел, строка ${line + 1}:\n  в файле: ${stored[line]}\n  сейчас:  ${fresh[line]}`);
    process.exitCode = 1;
  } else {
    console.log('эталон совпадает с драйвером ST');
  }
} else {
  fs.mkdirSync(path.dirname(REFERENCE), { recursive: true });
  fs.writeFileSync(REFERENCE, recorded);
  console.log(`записан ${REFERENCE}: ${recorded.split('\n').length} строк`);
}
