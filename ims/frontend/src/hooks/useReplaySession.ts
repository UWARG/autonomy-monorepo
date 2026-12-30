import { useEffect, useRef, useState } from 'react';
import { createReplaySession, emptySource, type ReplaySession } from '../telemetry/replaySource';
import type { TelemetrySource } from '../telemetry/TelemetrySource';

export interface ReplayController {
  /** The loaded bag's session, or null until one has been opened. */
  session: ReplaySession | null;
  /** What the replay widgets' hooks should read: the session's source, or one with no data. */
  source: TelemetrySource;
  /**
   * Put this on whatever consumes `source` as a React `key`. It changes on a
   * new bag and on every restart, so their trails and logs start empty.
   */
  contentKey: string;
  fileName: string | null;
  loading: boolean;
  error: string | null;
  open(file: File): void;
  play(): void;
  pause(): void;
  restart(): void;
  setSpeed(speed: number): void;
}

/**
 * Owns the replay session: opening a bag, replacing it, and restarting. It does
 * not follow playback progress (ReplayControls does), so the component that
 * calls it does not re-render on every tick.
 */
export default function useReplaySession(): ReplayController {
  const [session, setSession] = useState<ReplaySession | null>(null);
  const [fileName, setFileName] = useState<string | null>(null);
  const [loading, setLoading] = useState(false);
  const [error, setError] = useState<string | null>(null);
  const [restarts, setRestarts] = useState(0);
  const sessionRef = useRef<ReplaySession | null>(null);
  const requestRef = useRef(0);
  const playAfterRestart = useRef(false);

  useEffect(() => () => sessionRef.current?.dispose(), []);

  // After a restart the consumers are remounted. Their effects run before this
  // one (children first), so they are subscribed again by the time play()
  // delivers the frames at t = 0.
  useEffect(() => {
    if (!playAfterRestart.current) return;
    playAfterRestart.current = false;
    sessionRef.current?.play();
  }, [restarts]);

  const open = (file: File) => {
    // Only the newest request may apply its result.
    const request = ++requestRef.current;
    setLoading(true);
    setError(null);
    // The MCAP libraries are a sizeable chunk and only a replay needs them, so
    // they load when a bag is opened, not with the page.
    import('../mcapBag')
      .then(({ readMcapBag }) => readMcapBag(file))
      .then(
        (bag) => {
          if (request !== requestRef.current) return;
          setLoading(false);
          if (bag.frames.length === 0) {
            const skipped = bag.skipped.length ? ` (${bag.skipped.length} topic(s) could not be decoded)` : '';
            setError(`No decodable messages in ${file.name}${skipped}`);
            return;
          }
          const next = createReplaySession(bag);
          sessionRef.current?.dispose();
          sessionRef.current = next;
          playAfterRestart.current = false;
          setSession(next);
          setFileName(file.name);
          setRestarts(0);
        },
        (err: unknown) => {
          if (request !== requestRef.current) return;
          setLoading(false);
          setError(err instanceof Error ? err.message : String(err));
        },
      );
  };

  const restart = () => {
    const current = sessionRef.current;
    if (!current) return;
    playAfterRestart.current = false;
    current.restart();
    setRestarts((n) => n + 1);
  };

  const play = () => {
    const current = sessionRef.current;
    if (!current) return;
    const { playing, cursorMs, durationMs } = current.getState();
    if (!playing && durationMs > 0 && cursorMs >= durationMs) {
      // Finished. FramePlayer would start over by itself, but the widgets would
      // keep the old trail and log, so restart them too and play once they are back.
      playAfterRestart.current = true;
      current.restart();
      setRestarts((n) => n + 1);
      return;
    }
    current.play();
  };

  return {
    session,
    source: session?.source ?? emptySource,
    contentKey: session ? `${session.id}:${restarts}` : 'idle',
    fileName,
    loading,
    error,
    open,
    play,
    pause: () => sessionRef.current?.pause(),
    restart,
    setSpeed: (speed) => sessionRef.current?.setSpeed(speed),
  };
}
