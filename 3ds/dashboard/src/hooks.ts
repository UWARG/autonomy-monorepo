import { useEffect, useState } from "react";
import type { Connection, Transport } from "./ros";
import type { TopicInfo } from "./models";
export function useConnection(transport: Transport) {
  const [connection, setConnection] = useState<{
    transport: Transport;
    state: Connection;
    error?: string;
  }>({ transport, state: "connecting" });
  useEffect(() => {
    let active = true;
    setConnection({ transport, state: "connecting" });
    const stop = transport.start((state, error) => {
      if (active) setConnection({ transport, state, error });
    });
    return () => {
      active = false;
      stop();
    };
  }, [transport]);
  return connection.transport === transport
    ? connection
    : { state: "connecting" as const, error: undefined };
}
export function useTopics(transport: Transport, state: Connection) {
  const [result, setResult] = useState<{
    transport: Transport;
    topics: TopicInfo[];
    error?: string;
  }>({ transport, topics: [] });
  useEffect(() => {
    setResult((old) => ({
      transport,
      topics: old.transport === transport ? old.topics : [],
      error: "Topic list stale: waiting for rosbridge discovery",
    }));
    if (state !== "connected") return;
    let active = true;
    const refresh = async () => {
      try {
        const topics = await transport.discover();
        if (active) setResult({ transport, topics });
      } catch (error) {
        if (active)
          setResult((old) => ({
            ...old,
            error: `Topic list stale: ${String(error)}`,
          }));
      }
    };
    void refresh();
    const timer = setInterval(() => void refresh(), 10000);
    return () => {
      active = false;
      clearInterval(timer);
    };
  }, [transport, state]);
  const topics = result.transport === transport ? result.topics : [];
  return {
    topics,
    error:
      state !== "connected"
        ? "Topic list stale: waiting for rosbridge"
        : result.transport !== transport
          ? "Waiting for rosbridge discovery"
          : result.error,
  };
}
export interface Sample<T> {
  value?: T;
  received?: number;
  historical?: boolean;
  error?: string;
  times: number[];
}
export function useSubscription<T>(
  transport: Transport,
  state: Connection,
  name: string,
  type: string,
  parse: (value: unknown) => T,
  throttle = 500,
): Sample<T> {
  const [sample, setSample] = useState<
    Sample<T> & { transport: Transport; name: string; type: string }
  >({ transport, name, type, times: [] });
  useEffect(() => {
    let active = true;
    setSample((old) => {
      if (old.transport !== transport || old.name !== name || old.type !== type)
        return { transport, name, type, times: [] };
      if (state !== "connected")
        return { ...old, historical: old.received !== undefined, times: [] };
      return old;
    });
    if (state !== "connected" || !name) return;
    const stop = transport.subscribe(
      name,
      type,
      (value, now = Date.now(), replay = false) => {
        if (!active) return;
        try {
          const parsed = parse(value);
          setSample((old) => ({
            transport,
            name,
            type,
            historical: replay,
            value: parsed,
            received: now,
            times: replay
              ? []
              : [...old.times.filter((t) => now - t < 10000).slice(-29), now],
          }));
        } catch (error) {
          setSample((old) => ({ ...old, error: String(error) }));
        }
      },
      throttle,
      (error) => {
        if (active) setSample((old) => ({ ...old, error }));
      },
    );
    return () => {
      active = false;
      stop();
    };
  }, [transport, state, name, type, parse, throttle]);
  return sample.transport === transport &&
    sample.name === name &&
    sample.type === type
    ? sample
    : { times: [] };
}
export function useNow() {
  const [now, setNow] = useState(Date.now());
  useEffect(() => {
    const id = setInterval(() => setNow(Date.now()), 1000);
    return () => clearInterval(id);
  }, []);
  return now;
}
const staleAfter = 5000;

export function isCurrent(
  sample: Sample<unknown>,
  now: number,
  state: Connection,
) {
  return (
    state === "connected" &&
    !sample.error &&
    !sample.historical &&
    sample.received !== undefined &&
    now - sample.received <= staleAfter
  );
}

export function sampleStatus<T>(
  sample: Sample<T>,
  now: number,
  connected: boolean,
  missing = false,
): string {
  if (!connected) return "Disconnected";
  if (missing) return "Topic unavailable";
  if (sample.error) return `Invalid data: ${sample.error}`;
  if (sample.received === undefined) return "Waiting for data";
  const age = Math.max(0, now - sample.received);
  const prefix =
    age > staleAfter ? "STALE · " : sample.historical ? "Historical · " : "";
  return `${prefix}${(age / 1000).toFixed(0)}s since receipt · ${new Date(sample.received).toLocaleTimeString()}`;
}
