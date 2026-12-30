// Plays timestamped frames against the wall clock: play, pause, resume, speed, rewind.
// Where frames go is up to the caller, so JSONL and MCAP replay share one timeline.
import type { SessionFrame } from './session.ts';

const TICK_MS = 25;

/** Wall-clock source; tests swap in a fake one. */
export interface PlaybackTimer {
  now(): number;
  setInterval(fn: () => void, ms: number): number;
  clearInterval(id: number): void;
}

const browserTimer: PlaybackTimer = {
  now: () => Date.now(),
  setInterval: (fn, ms) => window.setInterval(fn, ms),
  clearInterval: (id) => window.clearInterval(id),
};

/**
 * Receives each due frame. Return false when the frame is refused (counted as
 * blocked); throw to pause playback on that frame so resume retries it.
 */
export type DeliverFrame = (frame: SessionFrame) => boolean | void;

export interface PlaybackState {
  durationMs: number;
  /** Position on the recording's timeline, in ms. */
  cursorMs: number;
  playing: boolean;
  speed: number;
  delivered: number;
  blocked: number;
  /** Set when a delivery threw; cleared by the next play or rewind. */
  failure: { topic: string; error: string } | null;
}

export class FramePlayer {
  private readonly frames: SessionFrame[];
  private readonly deliver: DeliverFrame;
  private readonly timer: PlaybackTimer;
  private readonly onTick: () => void;
  private intervalId: number | null = null;
  private startWall = 0;
  private next = 0;
  private paused = false;
  private cursor = 0;
  private speedValue = 1;
  private delivered = 0;
  private blocked = 0;
  private failure: PlaybackState['failure'] = null;
  readonly durationMs: number;

  /** `frames` must be sorted by `t`. `onTick` runs after every state change. */
  constructor(
    frames: SessionFrame[],
    deliver: DeliverFrame,
    onTick: () => void = () => {},
    timer: PlaybackTimer = browserTimer,
  ) {
    this.frames = frames;
    this.deliver = deliver;
    this.onTick = onTick;
    this.timer = timer;
    this.durationMs = frames.length ? frames[frames.length - 1].t : 0;
  }

  get playing(): boolean {
    return this.intervalId != null;
  }

  /** Live position; frozen while paused or stopped. */
  get cursorMs(): number {
    if (!this.playing) return this.cursor;
    return Math.min((this.timer.now() - this.startWall) * this.speedValue, this.durationMs);
  }

  get state(): PlaybackState {
    return {
      durationMs: this.durationMs,
      cursorMs: this.cursorMs,
      playing: this.playing,
      speed: this.speedValue,
      delivered: this.delivered,
      blocked: this.blocked,
      failure: this.failure,
    };
  }

  play(): void {
    if (this.playing || this.frames.length === 0) return;
    // Resume keeps the next undelivered frame; reseeking could skip frames
    // that became due between the last tick and the pause.
    const resuming = this.paused;
    this.paused = false;
    this.failure = null;
    if (!resuming) {
      if (this.cursor >= this.durationMs) this.cursor = 0;
      // At cursor 0 nothing has been delivered yet, so the frame at exactly 0 belongs.
      const from = this.cursor;
      this.next = this.frames.findIndex((f) => (from > 0 ? f.t > from : f.t >= from));
      if (this.next === -1) this.next = this.frames.length;
      this.delivered = 0;
      this.blocked = 0;
    }
    this.startWall = this.timer.now() - this.cursor / this.speedValue;
    this.intervalId = this.timer.setInterval(() => this.tick(), TICK_MS);
    this.tick();
  }

  pause(): void {
    if (!this.playing) return;
    this.cursor = this.cursorMs;
    this.halt();
    this.paused = true;
    this.onTick();
  }

  /** Stop at the current position without remembering it as a pause. */
  stop(): void {
    if (!this.playing) return;
    this.cursor = this.cursorMs;
    this.halt();
    this.onTick();
  }

  rewind(): void {
    this.halt();
    this.paused = false;
    this.next = 0;
    this.cursor = 0;
    this.delivered = 0;
    this.blocked = 0;
    this.failure = null;
    this.onTick();
  }

  setSpeed(speed: number): void {
    if (!(speed > 0)) throw new Error(`invalid playback speed ${speed}`);
    const cursor = this.cursorMs;
    this.speedValue = speed;
    if (this.playing) this.startWall = this.timer.now() - cursor / speed;
    else this.cursor = cursor;
    this.onTick();
  }

  private halt(): void {
    if (this.intervalId != null) this.timer.clearInterval(this.intervalId);
    this.intervalId = null;
  }

  private tick(): void {
    const elapsed = (this.timer.now() - this.startWall) * this.speedValue;
    while (this.next < this.frames.length && this.frames[this.next].t <= elapsed) {
      const frame = this.frames[this.next++];
      try {
        if (this.deliver(frame) === false) this.blocked += 1;
        else this.delivered += 1;
      } catch (err) {
        // Retry the failed frame on resume without repeating delivered ones.
        this.next -= 1;
        this.cursor = Math.min(elapsed, this.durationMs);
        this.failure = { topic: frame.topic, error: String(err) };
        this.halt();
        this.paused = true;
        this.onTick();
        return;
      }
    }
    if (this.next >= this.frames.length && elapsed >= this.durationMs) {
      this.cursor = this.durationMs;
      this.halt();
    }
    this.onTick();
  }
}
