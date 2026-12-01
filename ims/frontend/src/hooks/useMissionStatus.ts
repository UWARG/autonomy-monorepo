import { useEffect, useState } from 'react';
import { useTelemetrySource } from '../telemetry/TelemetrySource';
import type { MissionStatus } from '../types';

/** Latched by the engine, at most every 0.5 s. */
const STATUS_TOPIC = 'engine/status';
const STATUS_STALE_MS = 3000;

export interface MissionStatusState {
  status?: MissionStatus;
  /** True until a status arrives, and again if the engine stops ticking. */
  stale: boolean;
}

/** The engine's mission progress, from airside over rosbridge (or a replay source). */
export default function useMissionStatus(): MissionStatusState {
  const source = useTelemetrySource();
  const [status, setStatus] = useState<{ value: MissionStatus; at: number }>();
  const [now, setNow] = useState(() => source.now());

  useEffect(() => {
    const onStatus = (msg: MissionStatus) => setStatus({ value: msg, at: source.now() });
    const unsubscribe = source.subscribe<MissionStatus>(
      STATUS_TOPIC,
      'airside_interfaces/MissionStatus',
      onStatus,
    );
    const tick = setInterval(() => setNow(source.now()), 1000);
    return () => {
      clearInterval(tick);
      unsubscribe();
    };
  }, [source]);

  return { status: status?.value, stale: !status || now - status.at > STATUS_STALE_MS };
}
