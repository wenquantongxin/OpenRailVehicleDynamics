import type { SendCommand } from '../service/modeling_server_command_channel.ts';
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

export interface ResultCurvesState {
  results: { project_name: string; result_directory: string }[];
  listing: boolean;
  listError: string | null;
  directory: string;
  tables: string[];
  table: string;
  channels: ResultChannel[];
  object: string;
  selected: number[];
  /** Curves keyed by channel index; each segment holds [seconds, value] points. */
  curves: Map<number, PlotRange[][]>;
  extent: PlotRange;
  window: PlotRange;
  cursor: number;
  cursorSample: CursorSample | null;
  sampleError: string | null;
  hasScene: boolean;
  scene: RecordedScene | null;
  frame: RecordedSceneFrame | null;
  speed: number;
  playing: boolean;
  loading: 'open' | 'channels' | 'curves' | null;
  error: string | null;
}

const emptySample = { cursorSample: null, sampleError: null };
const emptySelection = {
  ...emptySample,
  channels: [], object: '', selected: [], curves: new Map<number, PlotRange[][]>(),
};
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
  private cursorRead: Promise<void> | null = null;
  private frameBlock: FrameBlock | null = null;
  private readonly latest = { list: 0, view: 0, scene: 0, frames: 0 };
  private current: ResultCurvesState = {
    results: [], listing: false, listError: null, directory: '', tables: [], table: '',
    ...emptySelection, extent: [0, 0], window: [0, 0], cursor: 0, loading: null, error: null,
    hasScene: false, scene: null, frame: null, speed: 1, playing: false,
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
      else if (target === 'view') this.publish({ loading: null, error: message });
      else this.publish({ playing: false, error: message });
    }
  }

  list(projectDirectory?: string): Promise<void> {
    this.publish({ listing: true, listError: null });
    return this.query<{ results: ResultCurvesState['results'] }>('list', 'list_results', { project_directory: projectDirectory },
      ({ results }) => this.publish({ results, listing: false }));
  }

  open(directory: string): Promise<void> {
    ++this.latest.scene;
    ++this.latest.frames;
    this.frameBlock = null;
    this.publish({ directory, tables: [], table: '', ...emptySelection, extent: [0, 0], window: [0, 0], cursor: 0,
      hasScene: false, scene: null, frame: null, playing: false, loading: 'open', error: null });
    return this.query<{ tables: string[]; start_time_nanoseconds: number; terminal_time_nanoseconds: number; has_scene: boolean }>(
      'view', 'open_result', { result_directory: directory }, async (opened) => {
        const extent: PlotRange = [opened.start_time_nanoseconds / nanosecondsPerSecond, opened.terminal_time_nanoseconds / nanosecondsPerSecond];
        this.publish({ tables: opened.tables, extent, window: extent, cursor: extent[0], hasScene: opened.has_scene, loading: null });
        await Promise.all([
          opened.tables.length && this.selectTable(opened.tables[0]!),
          opened.has_scene && this.query<RecordedScene>('scene', 'read_scene', { result_directory: directory }, (scene) => {
            this.publish({ scene });
            return this.setCursor(this.current.cursor);
          }),
        ]);
      },
    );
  }

  selectTable(table: string): Promise<void> {
    this.publish({ table, ...emptySelection, loading: 'channels', error: null });
    return this.query<{ channels: ResultChannel[] }>('view', 'list_channels', { result_directory: this.current.directory, table },
      ({ channels }) => this.publish({ channels, object: channels[0]?.object ?? '', loading: null }));
  }

  selectObject(object: string) {
    if (object === this.current.object) return;
    ++this.latest.view;
    this.publish({ object, selected: [], curves: new Map(), ...emptySample, loading: null, error: null });
  }

  async toggleChannel(index: number): Promise<void> {
    const { selected } = this.current;
    const next = selected.includes(index) ? selected.filter((chosen) => chosen !== index) : [...selected, index];
    await Promise.all([this.sample({ selected: next, ...emptySample }), this.readCursorSample()]);
  }

  async setWindow(seconds: PlotRange): Promise<void> {
    const window: PlotRange = [nanoseconds(seconds[0]) / nanosecondsPerSecond, nanoseconds(seconds[1]) / nanosecondsPerSecond];
    const { extent, cursor } = this.current;
    if (window[0] < extent[0] || window[1] > extent[1] || window[0] >= window[1]) {
      this.publish({ error: 'Choose a time window within the result range. 请选择结果范围内的有效时间窗。' });
      return;
    }
    await Promise.all([this.placeCursor(cursor, false, window), this.sample({ window, curves: new Map() })]);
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

  async advancePlayback(elapsedSeconds: number) {
    const { playing, speed, cursor, window } = this.current;
    if (!playing || !this.frameBlock?.frames) return;
    const next = cursor + elapsedSeconds * speed;
    await this.placeCursor(next, nanoseconds(next) < nanoseconds(window[1]));
  }

  private async placeCursor(seconds: number, playing: boolean, window = this.current.window) {
    const tick = nanoseconds(Math.max(window[0], Math.min(window[1], seconds)));
    const cursor = tick / nanosecondsPerSecond;
    const { directory, scene, extent, frame } = this.current;
    const moved = cursor !== this.current.cursor;
    const block = this.frameBlock;
    const inBlock = block && block.start <= tick && tick <= block.end;
    this.publish({ cursor, window, playing, frame: inBlock && block.frames ? frameAt(block.frames, tick) : frame,
      ...(moved && emptySample) });
    const sample = moved ? this.readCursorSample() : undefined;
    if (!scene || inBlock) return sample;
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

  private readCursorSample() {
    if (this.current.selected.length) return this.cursorRead ??= this.readLatestSample();
  }

  private async readLatestSample() {
    // Keep at most one row read in flight. If the cursor or selection moves,
    // discard that reply and read only the latest position and channels.
    while (this.current.selected.length) {
      const { directory, table, selected, cursor } = this.current;
      const stillCurrent = () => this.current.selected === selected && this.current.cursor === cursor;
      try {
        const answer = await this.send('read_sample', {
          result_directory: directory, table, channel_indices: selected, time_nanoseconds: nanoseconds(cursor),
        });
        if (!stillCurrent()) continue;
        if (!answer.ok) throw new Error(answer.refusal.message);
        this.publish({ cursorSample: answer.result as CursorSample });
      } catch (problem) {
        if (!stillCurrent()) continue;
        this.publish({ sampleError: problem instanceof Error ? problem.message : String(problem) });
      }
      break;
    }
    this.cursorRead = null;
  }

  async setPixelWidth(width: number): Promise<void> {
    if (width === this.pixelWidth) return;
    this.pixelWidth = width;
    if (this.current.selected.length) await this.sample({});
  }

  private async sample(change: Partial<ResultCurvesState>): Promise<void> {
    const { directory, table, channels, selected, window } = { ...this.current, ...change };
    if (!channels.length) {
      // The first channel list for this table can still be in flight.
      this.publish(change);
      return;
    }
    if (!selected.length || !this.pixelWidth) {
      ++this.latest.view;
      this.publish({ ...change, curves: new Map(), loading: null, error: null });
      return;
    }
    this.publish({ ...change, loading: 'curves', error: null });
    await this.query<{ curves: { segments: PlotRange[][] }[] }>('view', 'read_curves', {
      result_directory: directory, table, channel_indices: selected, pixel_width: this.pixelWidth,
      start_nanoseconds: nanoseconds(window[0]), end_nanoseconds: nanoseconds(window[1]),
    }, ({ curves }) => {
      const sampled = new Map<number, PlotRange[][]>();
      curves.forEach(({ segments }, index) => {
        sampled.set(selected[index]!, segments.map(points => points.map(([time, value]) => [time / nanosecondsPerSecond, value])));
      });
      this.publish({ curves: sampled, loading: null });
    });
  }
}
