import type { SendCommand } from '../service/modeling_server_command_channel.ts';
import type { BilingualTitle, PlotRange } from '../service/vehicle_modeling_service_protocol.ts';

export interface ResultChannel {
  object: string;
  quantity: string;
  title?: BilingualTitle;
  unit: string;
  reference_frame: string;
  column_name: string;
  patch_ordinal: number | null;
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
  loading: 'open' | 'channels' | 'curves' | null;
  error: string | null;
}

const emptySelection = {
  channels: [], object: '', selected: [], curves: new Map<number, PlotRange[][]>(),
};
const nanosecondsPerSecond = 1e9;

export class ResultCurvesSession {
  private readonly send: SendCommand;
  private readonly listeners = new Set<() => void>();
  private pixelWidth = 0;
  // Listing runs independently of opening a directory or changing the displayed curves.
  private readonly latest = { list: 0, view: 0 };
  private current: ResultCurvesState = {
    results: [], listing: false, listError: null, directory: '', tables: [], table: '',
    ...emptySelection, extent: [0, 0], window: [0, 0], cursor: 0, loading: null, error: null,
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
    target: 'list' | 'view', command: string, fields: Record<string, unknown>,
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
      this.publish(target === 'list' ? { listing: false, listError: message } : { loading: null, error: message });
    }
  }

  list(projectDirectory?: string): Promise<void> {
    this.publish({ listing: true, listError: null });
    return this.query<{ results: ResultCurvesState['results'] }>('list', 'list_results', { project_directory: projectDirectory },
      ({ results }) => this.publish({ results, listing: false }));
  }

  open(directory: string): Promise<void> {
    this.publish({ directory, tables: [], table: '', ...emptySelection, extent: [0, 0], window: [0, 0], cursor: 0, loading: 'open', error: null });
    return this.query<{ tables: string[]; start_time_nanoseconds: number; terminal_time_nanoseconds: number }>(
      'view', 'open_result', { result_directory: directory }, (opened) => {
        const extent: PlotRange = [opened.start_time_nanoseconds / nanosecondsPerSecond, opened.terminal_time_nanoseconds / nanosecondsPerSecond];
        this.publish({ tables: opened.tables, extent, window: extent, cursor: extent[0], loading: null });
        if (opened.tables.length) return this.selectTable(opened.tables[0]!);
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
    this.publish({ object, selected: [], curves: new Map(), loading: null, error: null });
  }

  toggleChannel(index: number): Promise<void> {
    const { selected } = this.current;
    return this.sample({ selected: selected.includes(index) ? selected.filter((chosen) => chosen !== index) : [...selected, index] });
  }

  setWindow(seconds: PlotRange): Promise<void> {
    const roundTime = (time: number) => Math.round(time * nanosecondsPerSecond) / nanosecondsPerSecond;
    const window: PlotRange = [roundTime(seconds[0]), roundTime(seconds[1])];
    const { extent, cursor } = this.current;
    if (window[0] < extent[0] || window[1] > extent[1] || window[0] >= window[1]) {
      this.publish({ error: 'Choose a time window within the result range. 请选择结果范围内的有效时间窗。' });
      return Promise.resolve();
    }
    return this.sample({ window, cursor: Math.max(window[0], Math.min(window[1], cursor)), curves: new Map() });
  }

  resetWindow(): Promise<void> {
    return this.setWindow(this.current.extent);
  }

  setCursor(seconds: number) {
    this.publish({ cursor: seconds });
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
      start_nanoseconds: Math.round(window[0] * nanosecondsPerSecond), end_nanoseconds: Math.round(window[1] * nanosecondsPerSecond),
    }, ({ curves }) => {
      const sampled = new Map<number, PlotRange[][]>();
      curves.forEach(({ segments }, index) => {
        sampled.set(selected[index]!, segments.map(points => points.map(([time, value]) => [time / nanosecondsPerSecond, value])));
      });
      this.publish({ curves: sampled, loading: null });
    });
  }
}
