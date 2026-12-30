// Record ROS messages as JSONL and replay them on their original topics.
// Frame times track client receipt; ROS timestamps remain unchanged in the message.
import ROSLIB from 'roslib';
import { ros } from './ros.js';
import { ROS_URL, isReplayableTopic } from './constants.ts';
import { FramePlayer } from './playback.ts';

/** Bump when the frame/header shape changes; old files are then rejected. */
export const SESSION_VERSION = 1;

// Cap memory recordings to avoid exhausting the tab; keep the buffer downloadable.
// File streaming is not capped.
const MEMORY_BUFFER_LIMIT_MIB = 64;
const MEMORY_BUFFER_LIMIT_BYTES = MEMORY_BUFFER_LIMIT_MIB * 1024 * 1024;

// Count UTF-8 bytes without allocating an encoded copy for each frame.
function utf8Length(text: string): number {
  let bytes = 0;
  for (let i = 0; i < text.length; i++) {
    const code = text.codePointAt(i);
    if (code === undefined) break; // cannot happen while i < length
    if (code < 0x80) bytes += 1;
    else if (code < 0x800) bytes += 2;
    else if (code < 0x10000) bytes += 3;
    else {
      bytes += 4;
      i++; // surrogate pair
    }
  }
  return bytes;
}

export interface SessionTopic {
  name: string;
  type: string;
}

export interface SessionHeader {
  version: number;
  /** Epoch ms when recording started. */
  startedAt: number;
  /** rosbridge URL the session was captured from. */
  rosUrl: string;
  topics: SessionTopic[];
}

export interface SessionFrame {
  /** Milliseconds since `startedAt`, stamped when the message arrived. */
  t: number;
  topic: string;
  msg: unknown;
}

export interface Recording {
  /** Session bytes; null when it was streamed straight to disk. */
  blob: Blob | null;
  fileName: string;
  frames: number;
  bytes: number;
}

type SinkKind = 'file' | 'memory';

interface SessionSink {
  kind: SinkKind;
  write(line: string): Promise<void>;
  /** Finalize; returns the downloadable blob, or null when already on disk. */
  close(): Promise<Blob | null>;
  abort(): Promise<void>;
}

export interface RecorderSnapshot {
  starting: boolean;
  recording: boolean;
  stopping: boolean;
  startedAt: number | null;
  /** Milliseconds since `startedAt`; frozen at the last write once stopped. */
  elapsedMs: number;
  frames: number;
  bytes: number;
  sinkKind: SinkKind | null;
  topics: SessionTopic[];
  /** Last finished capture, kept so the UI can still offer a download. */
  lastRecording: Recording | null;
  error: string | null;
}

export interface PlayerSnapshot {
  fileName: string | null;
  header: SessionHeader | null;
  totalFrames: number;
  durationMs: number;
  cursorMs: number;
  playing: boolean;
  speed: number;
  published: number;
  /** Frames the safety filter refused to publish. */
  blocked: number;
  error: string | null;
}

export interface SessionSnapshot {
  recorder: RecorderSnapshot;
  player: PlayerSnapshot;
}

// Sinks

interface PickWritable {
  write(data: string): Promise<void>;
  close(): Promise<void>;
  abort?(reason?: unknown): Promise<void>;
}
interface PickFileHandle {
  createWritable(): Promise<PickWritable>;
}
type ShowSaveFilePicker = (options?: {
  suggestedName?: string;
  types?: { description?: string; accept: Record<string, string[]> }[];
}) => Promise<PickFileHandle>;

type PickerWindow = { showSaveFilePicker?: ShowSaveFilePicker };

/** True when the browser can stream a session straight to a user-picked file. */
export const canStreamToFile = (): boolean =>
  typeof (window as unknown as PickerWindow).showSaveFilePicker === 'function';

function memorySink(): SessionSink {
  const lines: string[] = [];
  return {
    kind: 'memory',
    write: async (line) => {
      lines.push(line);
    },
    close: async () =>
      new Blob([`${lines.join('\n')}\n`], { type: 'application/x-ndjson' }),
    abort: async () => {
      lines.length = 0;
    },
  };
}

// Stream to a file without buffering the session in memory.
// Call from a click handler because the picker requires user activation.
async function fileSink(fileName: string): Promise<SessionSink> {
  const pick = (window as unknown as PickerWindow).showSaveFilePicker;
  if (!pick) throw new Error('File System Access API unavailable');
  const handle = await pick({
    suggestedName: fileName,
    types: [
      { description: 'IMS session (JSON Lines)', accept: { 'application/x-ndjson': ['.jsonl'] } },
    ],
  });
  const writable = await handle.createWritable();
  // Serialize writes; a failure rejects subsequent writes without sending them to disk.
  let chain: Promise<void> = Promise.resolve();
  return {
    kind: 'file',
    write: (line) => {
      chain = chain.then(() => writable.write(`${line}\n`));
      return chain;
    },
    close: async () => {
      await chain;
      await writable.close();
      return null;
    },
    abort: async () => {
      await chain.catch(() => undefined);
      await writable.abort?.().catch(() => undefined);
    },
  };
}

// Store

const EMPTY_RECORDER: RecorderSnapshot = {
  starting: false,
  recording: false,
  stopping: false,
  startedAt: null,
  elapsedMs: 0,
  frames: 0,
  bytes: 0,
  sinkKind: null,
  topics: [],
  lastRecording: null,
  error: null,
};

const EMPTY_PLAYER: PlayerSnapshot = {
  fileName: null,
  header: null,
  totalFrames: 0,
  durationMs: 0,
  cursorMs: 0,
  playing: false,
  speed: 1,
  published: 0,
  blocked: 0,
  error: null,
};

// Shared state avoids duplicate recorder subscriptions during React StrictMode effects.
let snapshot: SessionSnapshot = { recorder: EMPTY_RECORDER, player: EMPTY_PLAYER };
const listeners = new Set<() => void>();

function emit(patch: Partial<SessionSnapshot>): void {
  snapshot = { ...snapshot, ...patch };
  for (const listener of listeners) listener();
}

export function subscribeSession(listener: () => void): () => void {
  listeners.add(listener);
  return () => {
    listeners.delete(listener);
  };
}

export function getSessionSnapshot(): SessionSnapshot {
  return snapshot;
}

// Topic discovery

// Fetch advertised ROS topics and their message types.
export function getTopicTypes(): Promise<SessionTopic[]> {
  return new Promise<SessionTopic[]>((resolve, reject) => {
    ros.getTopics(
      (result: { topics: string[]; types: string[] }) =>
        resolve(result.topics.map((name, i) => ({ name, type: result.types[i] }))),
      (error: unknown) => reject(error instanceof Error ? error : new Error(String(error))),
    );
  });
}

// Recorder

let recStartedAt: number | null = null;
let recFrames = 0;
let recBytes = 0;
let recError: string | null = null;
let recStarting = false;
let recStopping = false;
let recSink: SessionSink | null = null;
let recSubs: ROSLIB.Topic[] = [];
let recFileName = '';
let recLast: Recording | null = null;
let lastRecEmit = 0;

function pushRecorder(force = false): void {
  const now = Date.now();
  if (!force && now - lastRecEmit < 100) return;
  lastRecEmit = now;
  emit({
    recorder: {
      starting: recStarting,
      recording: recSink != null,
      stopping: recStopping,
      startedAt: recStartedAt,
      elapsedMs:
        recSink != null && recStartedAt != null ? now - recStartedAt : snapshot.recorder.elapsedMs,
      frames: recFrames,
      bytes: recBytes,
      sinkKind: recSink?.kind ?? null,
      topics: snapshot.recorder.topics,
      lastRecording: recLast,
      error: recError,
    },
  });
}

const sessionFileName = (startedAt: number): string =>
  `ims-session-${new Date(startedAt).toISOString().replace(/[:.]/g, '-')}.jsonl`;

// Start capturing selected topics; open the picker while click activation is available.
// Fall back to a downloadable memory buffer if the picker is unavailable or dismissed.
export async function startRecording(
  topics: SessionTopic[],
  opts: { toFile?: boolean } = {},
): Promise<void> {
  if (recStarting || recSink || recStopping) return;
  if (snapshot.player.playing) {
    recError = 'Stop replay before recording.';
    pushRecorder(true);
    return;
  }
  if (topics.length === 0) {
    recError = 'No topics selected.';
    pushRecorder(true);
    return;
  }

  let sink: SessionSink | null = null;
  const subs: ROSLIB.Topic[] = [];
  recStarting = true;
  try {
    pushRecorder(true);
    const startedAt = Date.now();
    recFileName = sessionFileName(startedAt);
    let notice: string | null = null;
    if (opts.toFile ?? true) {
      if (canStreamToFile()) {
        try {
          sink = await fileSink(recFileName);
        } catch {
          // Picker dismissed or blocked — keep the capture, buffer it in memory.
          sink = memorySink();
          notice = 'File picker dismissed — recording to memory; you can download it on stop.';
        }
      } else {
        sink = memorySink();
        notice = 'This browser cannot stream to a file — recording to memory.';
      }
    } else {
      sink = memorySink();
    }

    const header: SessionHeader = { version: SESSION_VERSION, startedAt, rosUrl: ROS_URL, topics };
    const headerLine = JSON.stringify(header);
    await sink.write(headerLine);

    for (const { name, type } of topics) {
      const topic = new ROSLIB.Topic({ ros, name, messageType: type });
      subs.push(topic);
      topic.subscribe((msg) => onFrame(name, msg, startedAt));
    }

    recStartedAt = startedAt;
    recFrames = 0;
    // The header line and its newline are already in the file the sink is writing.
    recBytes = utf8Length(headerLine) + 1;
    recSink = sink;
    recSubs = subs;
    recError = notice;
    recLast = null;
    emit({
      recorder: {
        starting: recStarting,
        recording: true,
        stopping: recStopping,
        startedAt,
        elapsedMs: 0,
        frames: 0,
        bytes: 0,
        sinkKind: sink.kind,
        topics,
        lastRecording: null,
        error: recError,
      },
    });
  } catch (err) {
    recError = `Could not start recording: ${String(err)}`;
    for (const topic of subs) {
      try {
        topic.unsubscribe();
      } catch {
        // A failed subscribe may leave ROSLIB only partially initialized.
      }
    }
    await sink?.abort();
  } finally {
    recStarting = false;
    pushRecorder(true);
  }
}

function onFrame(topicName: string, msg: unknown, startedAt: number): void {
  const sink = recSink;
  if (!sink) return;
  const frame: SessionFrame = { t: Date.now() - startedAt, topic: topicName, msg };
  let line: string;
  try {
    line = JSON.stringify(frame);
  } catch {
    return; // un-serializable payload (should not happen for rosbridge JSON)
  }
  // Include the newline in byte counts and the memory cap.
  const bytes = utf8Length(line) + 1;
  if (sink.kind === 'memory' && recBytes + bytes > MEMORY_BUFFER_LIMIT_BYTES) {
    void stopRecording(
      `Memory buffer limit (${MEMORY_BUFFER_LIMIT_MIB} MiB) reached — recording stopped. ` +
        'Download the session, then record again.',
    );
    return;
  }
  if (sink.kind === 'memory') {
    recFrames += 1;
    recBytes += bytes;
  }
  void sink.write(line)
    .then(() => {
      if (sink.kind === 'file') {
        recFrames += 1;
        recBytes += bytes;
        pushRecorder();
      }
    })
    .catch((err) => {
      if (recSink === sink) void stopRecording(`Session file write failed: ${String(err)}`);
    });
  pushRecorder();
}

// Stop capture and return the recording; show `reason` as the recorder error.
export async function stopRecording(reason?: string): Promise<Recording | null> {
  const sink = recSink;
  if (!sink) return null;
  recStopping = true;
  try {
    recSink = null;
    for (const topic of recSubs) {
      try {
        topic.unsubscribe();
      } catch (err) {
        recError ??= `Could not unsubscribe from ${topic.name}: ${String(err)}`;
      }
    }
    recSubs = [];
    if (reason) recError = reason;
    pushRecorder(true);

    let blob: Blob | null = null;
    try {
      blob = await sink.close();
    } catch (err) {
      recError ??= `Could not finalize session file: ${String(err)}`;
      await sink.abort();
      return null;
    }
    // File counters are final only after all pending writes have completed.
    const finished = { fileName: recFileName, frames: recFrames, bytes: recBytes };
    const recording: Recording = { blob, ...finished };
    // Do not overwrite a recording that started while this file was closing.
    if (recSink == null) {
      recLast = recording;
      pushRecorder(true);
    }
    return recording;
  } finally {
    recStopping = false;
    pushRecorder(true);
  }
}

// Player

let player: FramePlayer | null = null;
let playerPubs = new Map<string, ROSLIB.Topic<unknown>>();
let lastPlayerEmit = 0;

// Delivery target for JSONL replay: republish under /replay. False marks the frame blocked;
// a throw pauses playback on that frame.
function publishFrame(frame: SessionFrame): boolean {
  // Reject frames outside the replay allowlist, including control commands.
  if (!isReplayableTopic(frame.topic)) return false;
  const publisher = playerPubs.get(frame.topic);
  if (!publisher) return false;
  publisher.publish(frame.msg);
  return true;
}

function releasePublishers(): void {
  for (const publisher of playerPubs.values()) publisher.unadvertise();
  playerPubs = new Map();
}

// Mirror the player into the snapshot; throttled only while steadily playing.
function pushPlayer(): void {
  if (!player) return;
  const state = player.state;
  if (!state.playing) releasePublishers();
  const now = Date.now();
  if (state.playing && snapshot.player.playing && now - lastPlayerEmit < 60) return;
  lastPlayerEmit = now;
  emit({
    player: {
      ...snapshot.player,
      cursorMs: state.cursorMs,
      playing: state.playing,
      speed: state.speed,
      published: state.delivered,
      blocked: state.blocked,
      error: state.failure
        ? `Publish failed on ${state.failure.topic}: ${state.failure.error}`
        : snapshot.player.error,
    },
  });
}

export async function loadSessionFile(file: File): Promise<void> {
  if (recStarting || recSink || recStopping) {
    emit({ player: { ...snapshot.player, error: 'Stop recording before loading a session.' } });
    return;
  }
  try {
    const frames = parseSession(await file.text());
    stopPlayback();
    player = new FramePlayer(frames.frames, publishFrame, pushPlayer);
    emit({
      player: {
        fileName: file.name,
        header: frames.header,
        totalFrames: frames.frames.length,
        durationMs: frames.durationMs,
        cursorMs: 0,
        playing: false,
        speed: snapshot.player.speed,
        published: 0,
        blocked: 0,
        error: null,
      },
    });
    player.setSpeed(snapshot.player.speed);
  } catch (err) {
    emit({ player: { ...snapshot.player, error: `Could not read session: ${String(err)}` } });
  }
}

function parseSession(text: string): {
  header: SessionHeader;
  frames: SessionFrame[];
  durationMs: number;
} {
  const lines = text.split('\n').filter((line) => line.trim().length > 0);
  if (lines.length === 0) throw new Error('file is empty');
  const header = JSON.parse(lines[0]) as SessionHeader;
  if (header?.version !== SESSION_VERSION) {
    throw new Error(`unsupported session version ${String(header?.version)}`);
  }
  if (!Array.isArray(header.topics)) throw new Error('header has no topic table');
  const frames: SessionFrame[] = [];
  for (let i = 1; i < lines.length; i++) {
    let frame: SessionFrame;
    try {
      frame = JSON.parse(lines[i]) as SessionFrame;
    } catch {
      throw new Error(`malformed frame on line ${i + 1}`);
    }
    if (typeof frame?.t !== 'number' || typeof frame?.topic !== 'string') {
      throw new Error(`malformed frame on line ${i + 1}`);
    }
    frames.push(frame);
  }
  frames.sort((a, b) => a.t - b.t);
  return {
    header,
    frames,
    durationMs: frames.length ? frames[frames.length - 1].t : 0,
  };
}

export function playSession(): void {
  if (!player || player.playing || snapshot.player.totalFrames === 0) return;
  if (recStarting || recSink || recStopping) {
    emit({ player: { ...snapshot.player, error: 'Stop recording before replaying.' } });
    return;
  }

  const header = snapshot.player.header;
  if (header) {
    playerPubs = new Map(
      header.topics.map(({ name, type }) => [
        name,
        new ROSLIB.Topic<unknown>({ ros, name: `/replay${name}`, messageType: type }),
      ]),
    );
  }
  emit({ player: { ...snapshot.player, error: null } });
  player.play();
}

export function pausePlayback(): void {
  player?.pause();
}

export function stopPlayback(): void {
  player?.stop();
  releasePublishers();
  emit({ player: { ...snapshot.player, playing: false } });
}

/** Restart playback from the beginning; no-op while stopped at zero. */
export function rewindSession(): void {
  player?.rewind();
  releasePublishers();
  emit({ player: { ...snapshot.player, playing: false, cursorMs: 0, published: 0, blocked: 0 } });
}

export function setPlaybackSpeed(speed: number): void {
  player?.setSpeed(speed);
  emit({ player: { ...snapshot.player, speed } });
}
