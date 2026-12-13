// Скачивает загрузчик RP2040 (ревизия B1) для эмулятора. Запуск: npm run bootrom
//
// Загрузчик - код Raspberry Pi (BSD-3-Clause), в репозитории не хранится.
import fs from 'node:fs';

const SOURCE = 'https://raw.githubusercontent.com/wokwi/rp2040js/v1.4.3/demo/bootrom.ts';
const TARGET = new URL('./bootrom.mjs', import.meta.url);

const response = await fetch(SOURCE);
if (!response.ok) {
  throw new Error(`не удалось скачать ${SOURCE}: ${response.status}`);
}
const text = await response.text();
if (!text.includes('export const bootromB1')) {
  throw new Error('в скачанном файле нет bootromB1');
}
fs.writeFileSync(TARGET, text);
console.log(`bootrom.mjs: ${text.length} символов`);
