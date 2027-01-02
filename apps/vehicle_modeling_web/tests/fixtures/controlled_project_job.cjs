// The test releases each stage over a control socket, independently of stdout.
const fs = require('node:fs');
const net = require('node:net');
const path = require('node:path');
const { createInterface } = require('node:readline');

const args = process.argv.slice(2);
if (args[0] === '--data-root') {
  let value = 1;
  let previous = 1;
  let revision = 0;
  let name = 'Specimen';
  let source = null;
  createInterface({ input: process.stdin }).on('line', (line) => {
    const request = JSON.parse(line);
    let result = {};
    switch (request.command) {
      case 'freeze_project':
        if (value < 0) {
          console.log(JSON.stringify({ id: request.id, ok: false, error: {
            subject: { settings: 'input' }, property: 'value', message: 'negative value',
          } }));
          return;
        }
        fs.mkdirSync(request.directory);
        fs.copyFileSync(path.join(args[1], 'control-port'), path.join(request.directory, 'worker-port'));
        const file = path.join(request.directory, name + '.orvd_project.json');
        fs.writeFileSync(file, JSON.stringify({ name, source: 'samples.json' }));
        fs.writeFileSync(path.join(request.directory, 'samples.json'), JSON.stringify(value));
        result = { name, file, source_file: source && path.join(source, name + '.orvd_project.json') };
        break;
      case 'get_session':
        result = { open: true, vehicle_project_file: source && { name, directory: source } };
        break;
      case 'list_vehicle_projects':
        result = { vehicle_projects: fs.readdirSync(request.directory)
          .filter(file => file.endsWith('.orvd_project.json')).map(file => path.basename(file, '.orvd_project.json')) };
        break;
      case 'set_property': previous = value; value = request.value; revision++; break;
      case 'open_vehicle_project':
        if (!request.name) {
          console.log(JSON.stringify({ id: request.id, ok: false, error: { message: 'missing name' } }));
          return;
        }
        name = request.name;
        source = request.directory;
        break;
      case 'undo': value = previous; revision++; break;
      case 'save_vehicle_project_as':
        name = request.name;
        source = request.directory;
        fs.mkdirSync(source, { recursive: true });
        fs.writeFileSync(path.join(source, name + '.orvd_project.json'), '{}');
        revision++;
        break;
    }
    console.log(JSON.stringify({ id: request.id, ok: true, revision, can_undo: true, can_redo: false, has_unsaved_changes: true, result }));
  });
} else {
  const [file, , dataRoot, , output] = args;
  const progress = (event) => fs.writeSync(1, JSON.stringify(event) + '\n');
  if (fs.existsSync(output)) {
    progress({ phase: 'failed', reason: 'output already exists', failure_record: null });
    process.exit(1);
  }
  const partial = output + '.in-progress';
  const failurePartial = output + '.record-in-progress';
  fs.mkdirSync(partial);
  progress({ phase: 'check', working_directories: [partial, failurePartial] });
  const port = Number(fs.readFileSync(path.join(dataRoot, 'worker-port'), 'utf8'));
  const socket = net.connect(port, '127.0.0.1', () => socket.write(JSON.stringify({ file, output, partial }) + '\n'));
  createInterface({ input: socket }).on('line', (instruction) => {
    switch (instruction) {
      case 'advance':
        process.stdout.write('{"phase":"advance","accepted_time_seconds":');
        process.stdout.write('0.375,"terminal_time_seconds":1}\n');
        break;
      case 'publication': progress({ phase: 'publication' }); break;
      case 'publish':
      case 'publish-stopped':
      case 'publish-before-report':
        const project = JSON.parse(fs.readFileSync(file, 'utf8'));
        const sample = JSON.parse(fs.readFileSync(path.join(path.dirname(file), project.source), 'utf8'));
        progress({ phase: 'advance', terminal_time_seconds: 1,
          accepted_time_seconds: instruction === 'publish-stopped' ? 0.565 : 1 });
        fs.writeFileSync(path.join(partial, 'observed.json'), JSON.stringify({ name: project.name, sample }));
        fs.writeFileSync(path.join(partial, 'COMPLETE'), '2 samples\n');
        fs.renameSync(partial, output);
        if (instruction === 'publish') progress({ phase: 'complete', output_directory: output });
        if (instruction === 'publish-stopped') {
          progress({ phase: 'complete', output_directory: output, stopped_by_constraints: 'stopped near a singular position' });
        }
        break;
      case 'fail':
        fs.mkdirSync(failurePartial);
        const failure = output + '.failure_result.json';
        fs.writeFileSync(failure, JSON.stringify({ status: 'FAILED', failure_stage: 'advance',
          original_message: 'step budget exhausted', requested_terminal_time_seconds: 1,
          last_public_accepted_time_seconds: 0.4375, extra: 'native diagnostic only' }) + '\n');
        progress({ phase: 'failed', reason: 'step budget exhausted', failure_record: failure });
        return process.exit(1);
      case 'crash':
        fs.writeSync(2, 'first diagnostic\nlast worker diagnostic\n');
        return process.kill(process.pid, 'SIGKILL');
      default: throw new Error('unexpected test instruction: ' + instruction);
    }
    socket.write(instruction + '\n');
  });
}
