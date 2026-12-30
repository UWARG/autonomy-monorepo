// Where the telemetry hooks get their messages and their sense of "now".
// The default is the live rosbridge link, so anything outside a provider
// behaves exactly as it always has. A replay source can be provided to part of
// the tree to drive the same hooks from a recording.
import { createContext, useContext } from 'react';
import { liveSource } from './liveSource';

export interface TelemetrySource {
  /** Calls `cb` with each message on `topic`; the returned function stops it. */
  subscribe<T>(topic: string, type: string, cb: (msg: T) => void): () => void;
  /** Epoch ms: the wall clock when live, the recording's clock when replaying. */
  now(): number;
  /** True for the live link. Hooks skip things about that link (like "connection lost" lines) when false. */
  readonly live: boolean;
}

export const TelemetrySourceContext = createContext<TelemetrySource>(liveSource);

export const useTelemetrySource = (): TelemetrySource => useContext(TelemetrySourceContext);
