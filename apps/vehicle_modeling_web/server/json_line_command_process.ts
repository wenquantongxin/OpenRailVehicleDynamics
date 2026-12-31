import { spawn } from 'node:child_process';
import { createInterface } from 'node:readline';

// A resident command answers each input line with one output line, in order.
// Each child has its own request queue; its diagnostics go to standard error.

export class JsonLineCommandProcess {
  private readonly child;
  private readonly closed: Promise<void>;
  private pendingAnswer: { resolve: (line: string) => void; reject: (error: Error) => void } | null = null;
  private exchanges: Promise<unknown> = Promise.resolve();
  private state: 'running' | 'stopping' | 'ended' = 'running';

  /** onEnd is called once if the service ends or cannot be started, unless stop() asked for it. */
  constructor(executable: string, args: string[], onEnd: (ending: string) => void) {
    this.child = spawn(executable, args, { stdio: ['pipe', 'pipe', 'inherit'] });
    const end = (ending: string): void => {
      const unexpected = this.state === 'running';
      this.state = 'ended';
      this.pendingAnswer?.reject(new Error(`${executable} ${ending}`));
      this.pendingAnswer = null;
      if (unexpected) onEnd(ending);
    };
    this.child.on('error', (error) => end(`could not be run: ${error.message}`));
    this.closed = new Promise((done) => this.child.once('close', (code, signal) => {
      end(signal === null ? `exited with code ${code}` : `was ended by ${signal}`);
      done();
    }));
    createInterface({ input: this.child.stdout }).on('line', (line) => {
      const answer = this.pendingAnswer;
      if (answer === null) {
        throw new Error(`${executable} wrote a line no request asked for: ${line}`);
      }
      this.pendingAnswer = null;
      answer.resolve(line);
    });
  }

  /** Sends one request line once every earlier exchange is answered; resolves with its answer line. */
  exchange(requestLine: string): Promise<string> {
    return this.exclusive(send => send(requestLine));
  }

  /** Keep related commands together. Await each answer before sending the next line. */
  exclusive(work: (send: (line: string) => Promise<string>) => Promise<string>): Promise<string> {
    const answered = this.exchanges.then(() => work(line => new Promise<string>((resolve, reject) => {
      if (this.state !== 'running') throw new Error(`${this.child.spawnfile} is no longer accepting requests`);
      this.pendingAnswer = { resolve, reject };
      this.child.stdin.write(`${line}\n`);
    })));
    this.exchanges = answered.catch(() => {});
    return answered;
  }

  /** Ends the service the way the protocol provides: by ending its input. */
  stop(): Promise<void> {
    if (this.state === 'running') {
      this.state = 'stopping';
      this.child.stdin.end();
    }
    return this.closed;
  }
}
