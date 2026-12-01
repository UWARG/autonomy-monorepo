import { useRef, useSyncExternalStore } from 'react';
import type { PlaybackState } from '../playback';
import type { ReplayController } from '../hooks/useReplaySession';

const DASH = '—';
const SPEEDS = [0.5, 1, 2, 4];

const IDLE: PlaybackState = {
  durationMs: 0,
  cursorMs: 0,
  playing: false,
  speed: 1,
  delivered: 0,
  blocked: 0,
  failure: null,
};
const noSubscribe = () => () => {};
const getIdle = () => IDLE;

function formatDuration(ms: number): string {
  const total = Math.max(0, ms) / 1000;
  const mm = Math.floor(total / 60);
  const ss = total - mm * 60;
  return `${mm}:${ss.toFixed(1).padStart(4, '0')}`;
}

function Row({ label, value, tone = 'text-ink' }: { label: string; value: string; tone?: string }) {
  return (
    <div className="flex items-baseline justify-between gap-3">
      <dt className="text-[12px] text-ink-3">{label}</dt>
      <dd className={`font-mono text-[12px] tabular-nums ${tone}`}>{value}</dd>
    </div>
  );
}

/** Open a recorded bag and play it. Everything it drives stays inside this page. */
export default function ReplayControls({ replay }: { replay: ReplayController }) {
  const { session, fileName, loading, error } = replay;
  const state = useSyncExternalStore(session?.subscribe ?? noSubscribe, session?.getState ?? getIdle);
  const fileInput = useRef<HTMLInputElement>(null);

  const bag = session?.bag;
  const ready = session != null;
  const progress = state.durationMs > 0 ? Math.min(1, state.cursorMs / state.durationMs) : 0;

  return (
    <section className="widget flex flex-col p-4">
      <header className="flex items-center justify-between gap-4">
        <h2 className="widget-label">Replay</h2>
        <input
          ref={fileInput}
          type="file"
          accept=".mcap"
          className="hidden"
          onChange={(event) => {
            const file = event.target.files?.[0];
            event.target.value = '';
            if (file) replay.open(file);
          }}
        />
        <button
          type="button"
          onClick={() => fileInput.current?.click()}
          disabled={loading}
          className="text-[11px] text-ink-3 hover:text-ink-2 disabled:opacity-40"
        >
          open bag…
        </button>
      </header>

      <div className="mt-3 grid gap-4 md:grid-cols-2">
        <div className="rounded-md border border-edge bg-inset p-2">
          <p className="truncate font-mono text-[12px] text-ink">
            {loading ? 'Reading bag…' : (fileName ?? 'No bag loaded')}
          </p>
          {bag && (
            <>
              <dl className="mt-2 grid grid-cols-2 gap-x-4 gap-y-1">
                <Row label="Duration" value={formatDuration(bag.durationMs)} />
                <Row label="Messages" value={bag.frames.length.toLocaleString()} />
                <Row label="Topics" value={String(bag.topics.length)} />
                <Row label="Recorded" value={new Date(bag.startedAt).toLocaleString('en-GB', { hour12: false })} />
              </dl>
              {bag.skipped.length > 0 && (
                <p className="mt-1 text-[11px] text-warn">
                  Not decoded: {bag.skipped.map((s) => s.topic).join(', ')}
                </p>
              )}
            </>
          )}
        </div>

        <div className="flex flex-col">
          <div className="h-2 overflow-hidden rounded-full bg-edge">
            <div
              className="h-full rounded-full bg-accent transition-[width]"
              style={{ width: `${progress * 100}%` }}
            />
          </div>
          <div className="mt-1 flex justify-between text-[11px] text-ink-3">
            <span className="font-mono">{ready ? formatDuration(state.cursorMs) : DASH}</span>
            <span className="font-mono">{ready ? formatDuration(state.durationMs) : DASH}</span>
          </div>

          <div className="mt-3 flex items-center gap-3">
            <button
              type="button"
              disabled={!ready}
              onClick={() => (state.playing ? replay.pause() : replay.play())}
              className="flex-1 rounded-md border border-edge bg-accent-dim py-2 text-[13px] font-semibold text-accent disabled:cursor-not-allowed disabled:opacity-40"
            >
              {state.playing ? 'Pause' : 'Play'}
            </button>
            <button
              type="button"
              disabled={!ready}
              onClick={replay.restart}
              className="rounded-md border border-edge bg-card/60 px-3 py-2 text-[13px] font-semibold text-ink-2 disabled:cursor-not-allowed disabled:opacity-40"
            >
              Restart
            </button>
            <label className="flex items-center gap-1.5 text-[11px] text-ink-3">
              Speed
              <select
                value={state.speed}
                disabled={!ready}
                onChange={(event) => replay.setSpeed(Number(event.target.value))}
                className="rounded border border-edge bg-inset px-1.5 py-1 font-mono text-[12px] text-ink disabled:opacity-40"
              >
                {SPEEDS.map((speed) => (
                  <option key={speed} value={speed}>
                    {speed}
                    {'×'}
                  </option>
                ))}
              </select>
            </label>
          </div>
        </div>
      </div>

      {error && <p className="mt-2 text-[11px] text-bad">{error}</p>}
      <p className="mt-2 text-[11px] text-ink-3">
        Replay stays in this page: nothing is sent to ROS or the vehicle, and topics missing from the bag show no
        data. Open one .mcap at a time. Airside splits recordings into 300 s files, so a longer flight is several
        files, each opened on its own.
      </p>
    </section>
  );
}
