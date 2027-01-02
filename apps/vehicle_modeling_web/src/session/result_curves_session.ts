import type { SendCommand } from '../service/modeling_server_command_channel.ts';
import type { Deletion, FileFolder, ListedRun, WebRun } from '../service/project_job.ts';
import type { RecordedScene, RecordedSceneFrame } from '../service/recorded_scene.ts';
import type { BilingualTitle, PlotRange } from '../service/vehicle_modeling_service_protocol.ts';

export interface ResultChannel {
  object: string;
  quantity: string;
  title?: BilingualTitle;
  unit: string;
  reference_frame: string;
  column_name: string;
  patch_ordinal: number | null;
  joint_name?: string;
  non_unique_at_some_sample?: boolean;
}

interface CursorSample {
  time_nanoseconds: number | null;
  values: (number | null)[];
}

// The index belongs to the original list_channels response, before grouping by object.
export interface IndexedChannel extends ResultChannel {
  table: string;
  index: number;
}

interface TableData {
  channels: IndexedChannel[];
  curves: Map<number, PlotRange[][]>;
  sample: { time: number | null; values: Map<number, number | null> };
}

export type ResultTable = {
  [K in keyof TableData]?: { data?: TableData[K]; error?: string };
};

export interface ResultCurvesState extends FileFolder {
  results: ListedRun[];
  listing: boolean;
  listError: string | null;
  directory: string;
  run: WebRun | null;
  tables: Map<string, ResultTable>;
  selected: IndexedChannel[];
  extent: PlotRange;
  window: PlotRange;
  cursor: number;
  hasScene: boolean;
  scene: RecordedScene | null;
  frame: RecordedSceneFrame | null;
  speed: number;
  loop: boolean;
  playing: boolean;
  opening: boolean;
  error: string | null;
}

const nanosecondsPerSecond = 1e9;
const intervalsPerFrameBlock = 32;

function nanoseconds(seconds: number) {
  return Math.round(seconds * nanosecondsPerSecond);
}

interface FrameBlock {
  start: number;
  end: number;
  frames: RecordedSceneFrame[] | null;
}

function frameAt(frames: RecordedSceneFrame[], tick: number) {
  // Each block includes the frame in effect at its left edge.
  let index = frames.length - 1;
  while (frames[index]!.time_nanoseconds > tick) --index;
  return frames[index]!;
}

export class ResultCurvesSession {
  private readonly send: SendCommand;
  private readonly listeners = new Set<() => void>();
  private pixelWidth = 0;
  private cursorReads = new Map<string, Promise<void>>();
  private frameBlock: FrameBlock | null = null;
  private readonly latest = { list: 0, view: 0, scene: 0, frames: 0 };
  private current: ResultCurvesState = {
    results: [], root: '', folder: '', folders: [], listing: false, listError: null, directory: '', run: null, tables: new Map(), selected: [],
    extent: [0, 0], window: [0, 0], cursor: 0, opening: false, error: null,
    hasScene: false, scene: null, frame: null, speed: 1, loop: false, playing: false,
  };

  constructor(send: SendCommand) {
    this.send = send;
  }

  get state(): ResultCurvesState {
    return this.current;
  }

  readonly subscribe = (listener: () => void): (() => void) => {
    this.listeners.add(listener);
    return () => this.listeners.delete(listener);
  };

  private publish(change: Partial<ResultCurvesState>) {
    this.current = { ...this.current, ...change };
    for (const listener of this.listeners) listener();
  }

  private async query<T>(
    target: keyof ResultCurvesSession['latest'], command: string, fields: Record<string, unknown>,
    receive: (result: T) => void | Promise<void>,
  ): Promise<void> {
    const requested = ++this.latest[target];
    try {
      const answer = await this.send(command, fields);
      if (requested !== this.latest[target]) return;
      if (!answer.ok) throw new Error(answer.refusal.message);
      await receive(answer.result as T);
    } catch (problem) {
      if (requested !== this.latest[target]) return;
      const message = problem instanceof Error ? problem.message : String(problem);
      if (target === 'list') this.publish({ listing: false, listError: message });
      else if (target === 'view') this.publish({ opening: false, error: message });
      else this.publish({ playing: false, error: message });
    }
  }

  list(folder?: string): Promise<void> {
    this.publish({ listing: true, listError: null });
    return this.query<FileFolder & { results: ListedRun[] }>('list', 'list_results', { folder },
      ({ results, root, folder, folders }) => this.publish({ results, root, folder, folders, listing: false }));
  }

  refresh(): Promise<void> {
    return this.list(this.current.folder ?? undefined);
  }

  async runSize(name: string): Promise<number> {
    const answer = await this.send('run_size', { folder: this.current.folder ?? undefined, name });
    if (!answer.ok) throw new Error(answer.refusal.message);
    return (answer.result as { bytes: number }).bytes;
  }

  async deleteResults(runs: ListedRun[]): Promise<Deletion[]> {
    const viewed = runs.find(run => run.result_directory === this.current.directory);
    if (viewed) this.pause();
    const items = runs.map(({ name, started_at, finished_at, status }) => ({ name, started_at, finished_at, status }));
    const answer = await this.send('delete_results', { folder: this.current.folder, items });
    if (!answer.ok) throw new Error(answer.refusal.message);
    const { outcomes } = answer.result as { outcomes: Deletion[] };
    await this.refresh();
    if (viewed && this.current.directory === viewed.result_directory &&
        (outcomes.some(item => item.path === viewed.result_directory && !item.error) ||
          !this.current.results.some(run => run.result_directory === viewed.result_directory))) {
      this.resetView('');
    }
    return outcomes;
  }

  private resetView(directory: string) {
    ++this.latest.view;
    ++this.latest.scene;
    ++this.latest.frames;
    this.frameBlock = null;
    this.cursorReads = new Map();
    this.publish({ directory, run: null, tables: new Map(), selected: [], extent: [0, 0], window: [0, 0], cursor: 0,
      hasScene: false, scene: null, frame: null, playing: false, opening: !!directory, error: null });
  }

  open(directory: string, onOpened?: () => void): Promise<void> {
    this.resetView(directory);
    return this.query<{ directory: string; run: WebRun | null; tables: string[]; start_time_nanoseconds: number; terminal_time_nanoseconds: number; has_scene: boolean }>(
      'view', 'open_result', { result_directory: directory }, async (opened) => {
        const extent: PlotRange = [opened.start_time_nanoseconds / nanosecondsPerSecond, opened.terminal_time_nanoseconds / nanosecondsPerSecond];
        const tables = new Map(opened.tables.map(table => [table, {}]));
        this.publish({ directory: opened.directory, run: opened.run, tables, extent, window: extent, cursor: extent[0],
          hasScene: opened.has_scene, opening: false });
        onOpened?.();
        if (opened.has_scene) await this.query<RecordedScene>('scene', 'read_scene', { result_directory: opened.directory }, (scene) => {
          this.publish({ scene });
          return this.setCursor(this.current.cursor);
        });
      },
    );
  }

  // A reply can fill only its own pending slot. A new read, a cancellation or
  // opening even the same directory again replaces that slot.
  private async readTable<K extends keyof TableData>(
    table: string, field: K, read: () => Promise<TableData[K]>,
  ) {
    const pending = {};
    this.updateTable(table, { [field]: pending });
    let result;
    try {
      result = { data: await read() };
    } catch (problem) {
      result = { error: problem instanceof Error ? problem.message : String(problem) };
    }
    if (this.current.tables.get(table)?.[field] === pending) this.updateTable(table, { [field]: result });
  }

  private updateTable(table: string, change: ResultTable, selected = this.current.selected) {
    const tables = new Map(this.current.tables);
    tables.set(table, { ...tables.get(table), ...change });
    this.publish({ tables, selected });
  }

  private async request<T>(command: string, table: string, fields: Record<string, unknown> = {}) {
    const answer = await this.send(command, { result_directory: this.current.directory, table, ...fields });
    if (!answer.ok) throw new Error(answer.refusal.message);
    return answer.result as T;
  }

  async loadChannels(table: string) {
    const entry = this.current.tables.get(table);
    if (!entry || (entry.channels && !entry.channels.error)) return;
    await this.readTable(table, 'channels', async () => {
      const { channels } = await this.request<{ channels: ResultChannel[] }>('list_channels', table);
      return channels.map((channel, index) => ({ ...channel, table, index }));
    });
  }

  async retry(table: string) {
    const entry = this.current.tables.get(table)!;
    await Promise.all([
      entry.channels?.error && this.loadChannels(table),
      entry.curves?.error && this.readCurves(table),
      entry.sample?.error && this.readSample(table),
    ]);
  }

  private selectedTables() {
    return new Set(this.current.selected.map(channel => channel.table));
  }

  private indices(table: string) {
    return this.current.selected.filter(channel => channel.table === table).map(channel => channel.index);
  }

  async toggleChannel(table: string, index: number) {
    const { selected, tables } = this.current;
    const channel = tables.get(table)!.channels!.data![index]!;
    const next = selected.includes(channel) ? selected.filter(item => item !== channel) : [...selected, channel];
    this.updateTable(table, { curves: undefined, sample: undefined }, next);
    if (next.some(item => item.table === table)) await Promise.all([this.readCurves(table), this.readSample(table)]);
  }

  clearSelection() {
    const tables = new Map(this.current.tables);
    for (const table of this.selectedTables()) tables.set(table, { channels: tables.get(table)!.channels });
    this.publish({ selected: [], tables });
  }

  async setWindow(seconds: PlotRange): Promise<void> {
    const window: PlotRange = [nanoseconds(seconds[0]) / nanosecondsPerSecond, nanoseconds(seconds[1]) / nanosecondsPerSecond];
    const { extent, cursor } = this.current;
    if (window[0] < extent[0] || window[1] > extent[1] || window[0] >= window[1]) {
      this.publish({ error: 'Choose a time window within the result range. 请选择结果范围内的有效时间窗。' });
      return;
    }
    this.publish({ error: null });
    await Promise.all([this.placeCursor(cursor, false, window), this.readSelectedCurves()]);
  }

  resetWindow(): Promise<void> {
    return this.setWindow(this.current.extent);
  }

  setCursor(seconds: number): Promise<void> {
    return this.placeCursor(seconds, false);
  }

  play(): Promise<void> {
    const { cursor, window } = this.current;
    return this.placeCursor(cursor === window[1] ? window[0] : cursor, true);
  }

  pause() {
    if (this.current.playing) this.publish({ playing: false });
  }

  setSpeed(speed: number) {
    this.publish({ speed });
  }

  setLoop(loop: boolean) {
    this.publish({ loop });
  }

  async advancePlayback(elapsedSeconds: number) {
    const { playing, speed, loop, cursor, window } = this.current;
    if (!playing || !this.frameBlock?.frames) return;
    const next = cursor + elapsedSeconds * speed;
    const tick = nanoseconds(next);
    const end = nanoseconds(window[1]);
    if (loop && tick >= end && window[0] < window[1]) {
      const start = nanoseconds(window[0]);
      const wrapped = start + (tick - end) % (end - start);
      return this.placeCursor(wrapped / nanosecondsPerSecond, true);
    }
    await this.placeCursor(next, tick < end);
  }

  private async placeCursor(seconds: number, playing: boolean, window = this.current.window) {
    const tick = nanoseconds(Math.max(window[0], Math.min(window[1], seconds)));
    const cursor = tick / nanosecondsPerSecond;
    const { directory, scene, extent, frame } = this.current;
    const moved = cursor !== this.current.cursor;
    const block = this.frameBlock;
    const inBlock = block && block.start <= tick && tick <= block.end;
    const tables = new Map(this.current.tables);
    if (moved) {
      for (const name of this.selectedTables()) tables.set(name, { ...tables.get(name), sample: undefined });
    }
    this.publish({ cursor, window, playing, tables, frame: inBlock && block.frames ? frameAt(block.frames, tick) : frame });
    const sample = moved ? Promise.all(Array.from(this.selectedTables(), name => this.readSample(name))) : undefined;
    if (!scene || inBlock) {
      await sample;
      return;
    }
    const origin = nanoseconds(extent[0]);
    const width = nanoseconds(scene.description.nominal_sample_period_seconds) * intervalsPerFrameBlock;
    const start = origin + Math.floor((tick - origin) / width) * width;
    const end = Math.min(start + width, nanoseconds(extent[1]));
    const requested: FrameBlock = { start, end, frames: null };
    this.frameBlock = requested;
    await Promise.all([sample, this.query<{ frames: RecordedSceneFrame[] }>('frames', 'read_scene_frames', {
      result_directory: directory, start_nanoseconds: start, end_nanoseconds: end,
    }, ({ frames }) => {
      requested.frames = frames;
      this.publish({ frame: frameAt(frames, nanoseconds(this.current.cursor)) });
    })]);
  }

  private readSample(table: string) {
    const reads = this.cursorReads;
    const pending = reads.get(table);
    if (pending) return pending;
    // One row in flight per table. Moving the cursor or changing the selection
    // clears its slot, so after a late reply only the newest row is requested.
    const latest = async () => {
      do {
        const indices = this.indices(table);
        if (!indices.length) break;
        await this.readTable(table, 'sample', async () => {
          const row = await this.request<CursorSample>('read_sample', table, {
            channel_indices: indices, time_nanoseconds: nanoseconds(this.current.cursor),
          });
          return { time: row.time_nanoseconds, values: new Map(indices.map((index, i) => [index, row.values[i]!])) };
        });
      } while (this.cursorReads === reads && !this.current.tables.get(table)?.sample);
      reads.delete(table);
    };
    const promise = latest();
    reads.set(table, promise);
    return promise;
  }

  async setPixelWidth(width: number) {
    if (width === this.pixelWidth) return;
    this.pixelWidth = width;
    await this.readSelectedCurves();
  }

  private readSelectedCurves() {
    return Promise.all(Array.from(this.selectedTables(), table => this.readCurves(table)));
  }

  private async readCurves(table: string) {
    if (!this.pixelWidth) return this.updateTable(table, { curves: undefined });
    const { window } = this.current;
    const indices = this.indices(table);
    await this.readTable(table, 'curves', async () => {
      const { curves } = await this.request<{ curves: { segments: PlotRange[][] }[] }>('read_curves', table, {
        channel_indices: indices, pixel_width: this.pixelWidth,
        start_nanoseconds: nanoseconds(window[0]), end_nanoseconds: nanoseconds(window[1]),
      });
      return new Map(curves.map(({ segments }, i) => [indices[i]!,
        segments.map(points => points.map(([time, value]): PlotRange => [time / nanosecondsPerSecond, value]))]));
    });
  }
}
