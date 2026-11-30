
const fs = require('fs');
const path = require('path');
const assert = require('assert/strict');
const cp = require('child_process');
const root = path.resolve(__dirname, '..');
const output = path.join(root, 'Debug', 'vibration-diagnostics-tests');
fs.mkdirSync(output, { recursive: true });
const source = fs.readFileSync(path.join(root, 'STM32_WPAN/App/custom_app.c'), 'utf8').replace(/\r\n/g, '\n');

function definition(name) {
  const re = new RegExp('(?:static\\s+)?[\\w*]+\\s+' + name + '\\([^;]*?\\)\\s*\\{', 'g');
  const match = re.exec(source);
  assert(match, 'Missing production function ' + name);
  let depth = 1;
  let end = re.lastIndex;
  for (; end < source.length && depth; end++) {
    if (source[end] === '{') depth++;
    if (source[end] === '}') depth--;
  }
  assert.equal(depth, 0);
  return source.slice(match.index, end);
}
const begin = source.indexOf('enum {\n  DT_VIB_STOP_COMMAND');
const declaration = 'static DT_VibStreamDiagnostics VibStreamDiag;';
const end = source.indexOf(declaration, begin) + declaration.length;
assert(begin >= 0 && end > begin);
const names = ['Custom_APP_BleConnectionEventEnd', 'Custom_APP_BleWaveNotificationComplete', 'DT_VibDiagStamp', 'DT_VibDiagBegin', 'DT_VibDiagStop', 'DT_VibDiagUs',
  'DT_VibDiagReport', 'DT_StopVibStream', 'DT_CommQueueStatus', 'DT_BleVibFail', 'DT_BleNorOffsetInRam', 'DT_BleNorWrite', 'DT_BleVibDrain', 'DT_CommSendTask'];
const queue = source.slice(source.indexOf('#define DT_BLE_VIB_QUEUE_POINTS'),
  source.indexOf('static volatile uint8_t CommBleVibActive;') + 'static volatile uint8_t CommBleVibActive;'.length);
fs.writeFileSync(path.join(output, 'vibration-under-test.inc'),
  queue + '\n' + source.slice(begin, end) + '\n' + names.map(name => definition(name)).join('\n'));
const lcc = process.env.LCC_ROOT || 'D:/Program Files/MATLAB/R2024b/sys/lcc64/lcc64';
const compiler = path.join(lcc, 'bin/lcc64.exe');
const linker = path.join(lcc, 'bin/lcclnk64.exe');

function run(command, args) {
  const result = cp.spawnSync(command, args, { cwd: root, stdio: 'inherit' });
  if (result.error) throw result.error;
  if (result.status !== 0) process.exit(result.status || 1);
}
const objects = [];
for (const file of ['tests/test_vibration_diagnostics.c', 'Core/Src/comm_protocol.c']) {
  const object = path.join(output, path.basename(file, '.c') + '.obj');
  objects.push(object);
  run(compiler, ['-I' + path.join(lcc, 'include64'), '-I' + output, '-ICore/Inc',
    '-Fo' + object, file]);
}
const executable = path.join(output, 'test_vibration_diagnostics.exe');
run(linker, ['-L' + path.join(lcc, 'lib64'), '-o', executable, ...objects]);
run(executable, []);
