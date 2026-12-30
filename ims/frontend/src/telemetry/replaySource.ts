// A TelemetrySource that replays a recorded bag to local subscribers only.
// FramePlayer decides when each frame is due; deliver() hands it to whoever
// subscribed to that topic. Nothing here touches ROS, so a replay can never
// publish to a vehicle.
import { FramePlayer } from '../playback.ts';
import type { DeliverFrame, PlaybackState, PlaybackTimer } from '../playback.ts';
import type { McapBag } from '../mcapBag.ts';
import type { TelemetrySource } from './TelemetrySource';

/** Hooks name topics without the leading slash; bags record them with it. */
export const normalizeTopic = (name: string): string => (name.startsWith('/') ? name : `/${name}`);

/** While steadily playing, state listeners are told at most this often. */
const STATE_EMIT_MS = 60;

interface Subscription {
  cb: (msg: unknown) => void;
}

export interface ReplaySession {
  /** Differs for every session; with a restart counter it makes a React key. */
  readonly id: number;
  readonly bag: McapBag;
  /** What the telemetry hooks read from. Never live. */
  readonly source: TelemetrySource;
  /** Latest player state; the same object until something changes (for useSyncExternalStore). */
  getState(): PlaybackState;
  subscribe(listener: () => void): () => void;
  play(): void;
  pause(): void;
  /**
   * Stop and go back to the start. Hooks keep their own state (trails, logs),
   * so callers must also remount whatever consumes `source`.
   */
  restart(): void;
  setSpeed(speed: number): void;
  /** Stop playback and drop all subscribers. Safe to call twice. */
  dispose(): void;
}

let nextSessionId = 0;

export function createReplaySession(bag: McapBag, options: { timer?: PlaybackTimer } = {}): ReplaySession {
  const subscribers = new Map<string, Set<Subscription>>();
  const listeners = new Set<() => void>();
  const wallNow = () => (options.timer ?? Date).now();
  let disposed = false;

  const deliver: DeliverFrame = (frame) => {
    const subscriptions = subscribers.get(normalizeTopic(frame.topic));
    if (!subscriptions) return;
    // Copy: a callback may unsubscribe while we iterate. One failing consumer
    // must not stop the others, and a throw would pause the whole replay.
    for (const subscription of [...subscriptions]) {
      try {
        subscription.cb(frame.msg);
      } catch (err) {
        console.error(`replay subscriber for ${frame.topic} failed`, err);
      }
    }
  };

  let snapshot: PlaybackState;
  let lastEmit = 0;
  const onTick = () => {
    const next = player.state;
    const changed =
      next.playing !== snapshot.playing || next.speed !== snapshot.speed || next.failure !== snapshot.failure;
    const now = wallNow();
    // Throttle only the steady state: the cursor moves every tick, the rest does not.
    if (!changed && next.playing && now - lastEmit < STATE_EMIT_MS) return;
    snapshot = next;
    lastEmit = now;
    for (const listener of [...listeners]) listener();
  };

  const player = new FramePlayer(bag.frames, deliver, onTick, options.timer);
  snapshot = player.state;

  const source: TelemetrySource = {
    live: false,
    now: () => bag.startedAt + player.cursorMs,
    subscribe: <T>(topic: string, _type: string, cb: (msg: T) => void) => {
      if (disposed) return () => {};
      const key = normalizeTopic(topic);
      // An object per subscription, so one callback subscribed twice is two subscriptions.
      const subscription: Subscription = { cb: cb as (msg: unknown) => void };
      let set = subscribers.get(key);
      if (!set) {
        set = new Set();
        subscribers.set(key, set);
      }
      set.add(subscription);
      return () => {
        const current = subscribers.get(key);
        current?.delete(subscription);
        if (current?.size === 0) subscribers.delete(key);
      };
    },
  };

  return {
    id: nextSessionId++,
    bag,
    source,
    getState: () => snapshot,
    subscribe: (listener) => {
      listeners.add(listener);
      return () => {
        listeners.delete(listener);
      };
    },
    play: () => player.play(),
    pause: () => player.pause(),
    restart: () => player.rewind(),
    setSpeed: (speed) => player.setSpeed(speed),
    dispose: () => {
      disposed = true;
      player.stop();
      subscribers.clear();
      listeners.clear();
    },
  };
}

/**
 * What the Replay tab reads from before a bag is loaded. Providing it keeps
 * the hooks off the live default, so the tab can never show live data.
 */
export const emptySource: TelemetrySource = {
  live: false,
  now: () => Date.now(),
  subscribe: () => () => {},
};
