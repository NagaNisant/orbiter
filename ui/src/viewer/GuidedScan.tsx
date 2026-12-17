/**
 * Guided demo scan — a full-screen walk-through of a SIMULATED scan.
 *
 *   1. Setup: step-by-step prompts for the board, the model, the phone
 *      camera and the line laser. The camera step ticks itself off when the
 *      phone's stream is live.
 *   2. Run: the model is uploaded as a guided simulated scan
 *      (`POST /scans/simulate` with `guided=true`). The server first renders
 *      views of the model on a ChArUco board, finds the board in them and
 *      measures the model, then renders the scan path. Each frame has a slot
 *      of a few seconds (about 4.5 minutes in all), and the prompts say where
 *      to move the rig for it. The big window in the middle shows the live
 *      phone feed throughout.
 *   3. At 100 %: Execute shows the mesh the run produced.
 *
 * Motors and encoders are not used: the prompts are for moving the rig by
 * hand, and the server never reads the rig. Everything here, and everything
 * the run saves, is labelled SIMULATED.
 */

import { useCallback, useEffect, useMemo, useRef, useState } from 'react';
import { createPortal } from 'react-dom';
import { Button } from '../components/ui/button';
import { API_BASE, getJson, postJson } from './api';
import { StreamView, type StreamStatus } from './CameraThumbnail';
import { LibraryScene } from './LibraryScene';
import { useViewerStore } from './modelStore';
import { SimBadge, meshNode, type SimJob } from './SimulatedScan';
import { num } from './ui';
import { cn } from '../lib/utils';

export interface GuidedOptions {
  units: string;
  fitMm: string;
  upAxis: string;
  aim: boolean;
}

/** Seconds the whole run is paced to (the server's GUIDED_PACE_S). */
const PACE_S = 270;

interface SetupStep {
  title: string;
  detail: string;
  /** Ticked off by the live camera check instead of a click. */
  camera?: boolean;
}

function setupSteps(board: string): SetupStep[] {
  return [
    {
      title: 'Lay the ChArUco board flat on the platform',
      detail: `Centre the ${board} board on the platform, printed side up, with no folds or glare.`,
    },
    {
      title: 'Put the model in the middle of the board',
      detail: 'Stand it upright on the board, over the centre of the platform.',
    },
    {
      title: 'Connect the phone camera',
      detail:
        'Start the camera app on the phone. The big window shows its feed as soon as the stream is live.',
      camera: true,
    },
    {
      title: 'Place the camera to the right of the platform',
      detail:
        'Mount the phone on the arm on the right-hand side, lens level with the middle of the model.',
    },
    {
      title: 'Tilt the camera down until the whole board is in view',
      detail: 'Watch the big window: all four corners of the board should be in the picture.',
    },
    {
      title: 'Switch the line laser on',
      detail: 'A thin, sharp line on the board means it is in focus.',
    },
    {
      title: 'Tilt the laser so its line crosses the middle of the model',
      detail: 'Aim it from the left so the line runs straight down the front of the model.',
    },
  ];
}

/** What to do for the frame the server is on, given the one before. */
function runPrompt(
  cur: NonNullable<SimJob['current']>,
  prev: SimJob['current'] | null,
): { title: string; detail: string } {
  const az = Math.round(cur.az_deg);
  const el = Math.round(cur.el_deg);
  const what = cur.kind === 'board' ? 'board view' : 'scan shot';
  const of = `${what} ${cur.index + 1} of ${cur.count}`;
  if (!prev || prev.kind !== cur.kind) {
    return cur.kind === 'board'
      ? {
          title: `Rotate the platform to ${az}° and set the arm to ${el}°`,
          detail: `Capturing the model on the ChArUco board first, to measure it (${of}).`,
        }
      : {
          title: `Board views done. Rotate back to ${az}° and tilt the arm to ${el}°`,
          detail: `Now scanning ring ${cur.ring + 1} of ${cur.rings}. Keep the laser line on the model (${of}).`,
        };
  }
  if (Math.round(prev.el_deg) !== el) {
    const dir = el > prev.el_deg ? 'up' : 'down';
    return {
      title: `Tilt the camera arm ${dir} to ${el}° and rotate the platform to ${az}°`,
      detail:
        cur.kind === 'scan'
          ? `Ring ${cur.ring + 1} of ${cur.rings}: re-tilt the laser so its line still crosses the model (${of}).`
          : `Second height for the board views (${of}).`,
    };
  }
  let d = cur.az_deg - prev.az_deg;
  d = ((d % 360) + 540) % 360 - 180;
  return {
    title: `Rotate the platform ${d >= 0 ? '+' : '−'}${Math.abs(Math.round(d))}° to ${az}°`,
    detail: `Hold the camera and laser still (${of}).`,
  };
}

function useStreamStatus(): StreamStatus | null {
  const [status, setStatus] = useState<StreamStatus | null>(null);
  useEffect(() => {
    let alive = true;
    const tick = () =>
      getJson<StreamStatus>('/camera/stream/status')
        .then((s) => alive && setStatus(s))
        .catch(() => alive && setStatus(null));
    tick();
    const id = window.setInterval(tick, 1500);
    return () => {
      alive = false;
      window.clearInterval(id);
    };
  }, []);
  return status;
}

export function GuidedScan({
  file,
  options,
  onClose,
  onOpenScan,
}: {
  file: File;
  options: GuidedOptions;
  onClose: () => void;
  onOpenScan: (scanId: string) => void;
}) {
  const sq = useViewerStore((s) => `${num(s.model, 'charuco_squares_x', 8)}×${num(s.model, 'charuco_squares_y', 8)}`);
  const turns = useViewerStore((s) => num(s.model, 'camera_quarter_turns', 0));
  const steps = useMemo(() => setupSteps(sq), [sq]);
  const status = useStreamStatus();
  const live = !!status?.connected && !!status?.have_frame;

  const [step, setStep] = useState(0);
  const [job, setJob] = useState<SimJob | null>(null);
  const [error, setError] = useState<string | null>(null);
  const [executed, setExecuted] = useState(false);
  const prevCur = useRef<SimJob['current']>(null);
  const [prompt, setPrompt] = useState<{ title: string; detail: string } | null>(null);

  const setupDone = step >= steps.length;
  const running = job !== null && (job.status === 'queued' || job.status === 'running');
  const done = job?.status === 'done';
  const pct = done ? 100 : Math.min(99.9, job?.progress ?? 0);

  // The camera step ticks itself off once the stream is live.
  useEffect(() => {
    if (steps[step]?.camera && live) setStep((s) => s + 1);
  }, [live, step, steps]);

  // Poll the job; turn each new frame position into a prompt.
  useEffect(() => {
    if (!job || !running) return;
    const id = window.setInterval(() => {
      getJson<SimJob>(`/scans/simulate/jobs/${job.job_id}`)
        .then((j) => {
          setJob(j);
          const cur = j.current ?? null;
          const prev = prevCur.current;
          if (cur && (!prev || prev.kind !== cur.kind || prev.index !== cur.index)) {
            setPrompt(runPrompt(cur, prev));
            prevCur.current = cur;
          }
          if (j.status === 'done') setPrompt(null);
        })
        .catch((e) => setError(String(e)));
    }, 700);
    return () => window.clearInterval(id);
  }, [job, running]);

  const start = useCallback(() => {
    setError(null);
    const form = new FormData();
    form.append('file', file, file.name);
    form.append('units', options.units);
    if (options.fitMm.trim()) form.append('fit_mm', options.fitMm.trim());
    form.append('up_axis', options.upAxis);
    form.append('aim', options.aim ? 'true' : 'false');
    form.append('guided', 'true');
    form.append('pace_s', String(PACE_S));
    setPrompt({ title: 'Getting ready…', detail: '' });
    fetch(`${API_BASE}/scans/simulate`, { method: 'POST', body: form })
      .then(async (r) => {
        const body = await r.json().catch(() => ({}));
        if (!r.ok) throw new Error(body.detail ?? `HTTP ${r.status}`);
        setJob(body as SimJob);
        setPrompt({ title: 'Getting ready…', detail: 'The first board view is next.' });
      })
      .catch((e) => {
        setError(e instanceof Error ? e.message : String(e));
        setPrompt(null);
      });
  }, [file, options]);

  const stop = () => {
    if (job && running) void postJson(`/scans/simulate/jobs/${job.job_id}/cancel`).catch(() => undefined);
    else onClose();
  };

  // Enter advances the setup.
  useEffect(() => {
    const onKey = (e: KeyboardEvent) => {
      if (e.key === 'Enter' && !setupDone && !steps[step]?.camera) setStep((s) => s + 1);
    };
    window.addEventListener('keydown', onKey);
    return () => window.removeEventListener('keydown', onKey);
  }, [setupDone, step, steps]);

  // Where to look at the model from: the scan's own preview framing, known
  // once the server has created the scan.
  const [view, setView] = useState<{ target?: [number, number, number]; camera?: [number, number, number] } | null>(null);
  useEffect(() => {
    if (!job?.scan_id || view) return;
    getJson<{ simulation?: { preview?: typeof view } | null }>(`/scans/${job.scan_id}`)
      .then((m) => setView(m.simulation?.preview ?? null))
      .catch(() => undefined);
  }, [job?.scan_id, job?.preview_mesh, view]);

  // The model as fused so far (a new URL each time the server rewrites it),
  // then the final mesh.
  const modelUrl = job?.preview_mesh ? `${API_BASE}${job.preview_mesh}` : null;
  // Keep the previous mesh drawn under the new one while that loads, so the
  // model never blinks out between updates (each is a superset of the last).
  const [shown, setShown] = useState<string[]>([]);
  useEffect(() => {
    if (!modelUrl) return;
    setShown((prev) => (prev[prev.length - 1] === modelUrl ? prev : [...prev.slice(-1), modelUrl]));
  }, [modelUrl]);
  const modelNodes = useMemo(
    () => shown.map((u) => ({ ...meshNode(u), id: `sim-mesh-${u}` })),
    [shown],
  );

  const board = job?.board;
  const latest = job?.latest_frame ? `${API_BASE}${job.latest_frame}` : null;

  // A camera on this computer (a USB webcam, or the phone as a webcam), for
  // when the phone's stream is not reachable through the server.
  const videoRef = useRef<HTMLVideoElement>(null);
  const [local, setLocal] = useState<MediaStream | null>(null);
  const [localErr, setLocalErr] = useState<string | null>(null);
  const useLocalCamera = () => {
    setLocalErr(null);
    navigator.mediaDevices
      ?.getUserMedia({ video: { width: { ideal: 1920 }, height: { ideal: 1080 } }, audio: false })
      .then(setLocal)
      .catch((e) => setLocalErr(e instanceof Error ? e.message : String(e)));
  };
  useEffect(() => {
    if (videoRef.current && local) videoRef.current.srcObject = local;
  }, [local, live]);
  useEffect(() => () => local?.getTracks().forEach((t) => t.stop()), [local]);

  const feed: 'phone' | 'local' | 'render' | 'none' = live
    ? 'phone'
    : local
      ? 'local'
      : latest
        ? 'render'
        : 'none';

  // A portal, so no transformed or filtered ancestor can trap `fixed`.
  return createPortal(
    <div className="fixed inset-0 z-50 flex flex-col bg-zinc-950/95 backdrop-blur-sm">
      {/* ── header ── */}
      <div className="flex items-center gap-3 border-b border-fuchsia-500/40 bg-fuchsia-500/10 px-5 py-2.5">
        <SimBadge />
        <span className="flex-1 text-[14px] font-semibold text-ink">Guided demo scan</span>
        <Button variant={running ? 'destructive' : 'outline'} size="sm" onClick={stop}>
          {running ? 'Stop' : 'Close'}
        </Button>
      </div>

      <div className="flex min-h-0 flex-1 gap-5 p-5">
        {/* ── the big window: live camera beside the model as it builds up;
               after Execute, the finished mesh across the whole width ── */}
        <div className="flex min-w-0 flex-1 flex-col items-center justify-center gap-3">
          <div className="flex w-full max-w-[1500px] gap-3">
            {!executed && (
              <div className="relative flex aspect-[4/3] min-w-0 flex-1 items-center justify-center overflow-hidden rounded-xl border-2 border-zinc-700 bg-black shadow-2xl">
                {feed === 'phone' ? (
                  <StreamView turns={turns} variant="full" aspect={16 / 9} />
                ) : feed === 'local' ? (
                  <video ref={videoRef} autoPlay playsInline muted className="h-full w-full object-contain" />
                ) : feed === 'render' ? (
                  <img src={latest!} alt="virtual render" className="h-full w-full object-contain" />
                ) : null}

                {feed !== 'phone' && feed !== 'local' && (
                  <div className="absolute inset-x-0 bottom-0 flex flex-col items-center gap-2 bg-black/75 px-6 py-4 text-center">
                    <span className="text-[13px] text-zinc-200">
                      The phone camera is not connected
                      {status?.last_error ? ` (${status.last_error})` : ''}.
                    </span>
                    <span className="text-[12px] text-inkmute">
                      Set its address under Scanner, or use a camera plugged into this computer.
                    </span>
                    <Button size="sm" variant="secondary" onClick={useLocalCamera}>
                      Use this computer's camera
                    </Button>
                    {localErr && <span className="text-[12px] text-red-300">✕ {localErr}</span>}
                  </div>
                )}

                <div className="absolute left-3 top-3 flex items-center gap-2">
                  {feed === 'phone' || feed === 'local' ? (
                    <span className="flex items-center gap-1.5 rounded bg-black/70 px-2 py-0.5 text-[11px] font-semibold uppercase tracking-[0.14em] text-zinc-200">
                      <span className="h-2 w-2 rounded-full bg-red-500 shadow-[0_0_6px] shadow-red-500" />
                      Live camera
                    </span>
                  ) : feed === 'render' ? (
                    <>
                      <span className="rounded bg-black/70 px-2 py-0.5 text-[11px] font-semibold uppercase tracking-[0.14em] text-zinc-200">
                        Virtual render
                      </span>
                      <SimBadge className="bg-fuchsia-950/85" />
                    </>
                  ) : null}
                </div>
              </div>
            )}

            <div
              className={cn(
                'relative flex min-w-0 flex-1 items-center justify-center overflow-hidden rounded-xl border-2 border-zinc-700 bg-[#050b18] shadow-2xl',
                executed ? 'aspect-video max-h-[72vh]' : 'aspect-[4/3]',
              )}
            >
              {modelUrl && view ? (
                <div className="h-full w-full">
                  <LibraryScene
                    key={`${job?.scan_id}-${executed}`}
                    nodes={modelNodes}
                    target={view.target ?? [0, 0, 20]}
                    cameraPosition={view.camera ?? [160, -160, 130]}
                  />
                </div>
              ) : (
                <div className="px-8 text-center text-[14px] text-inkmute">
                  {job && (job.phase === 'board' || job.phase === 'queued')
                    ? 'Measuring the model on the board. It builds up here once scanning starts.'
                    : 'The model builds up here as you scan.'}
                </div>
              )}
              <div className="absolute left-3 top-3 flex items-center gap-2">
                <span className="rounded bg-black/70 px-2 py-0.5 text-[11px] font-semibold uppercase tracking-[0.14em] text-zinc-200">
                  {executed ? 'Generated mesh' : done ? 'Model · complete' : 'Model · building'}
                </span>
                <SimBadge className="bg-fuchsia-950/85" />
              </div>
            </div>
          </div>

          {/* progress */}
          {job && (
            <div className="w-full max-w-[1500px]">
              <div className="mb-1.5 flex items-baseline gap-3">
                <span className="font-mono text-[34px] font-bold leading-none text-ink">
                  {Math.floor(pct)}%
                </span>
                <span className="text-[14px] text-inkdim">
                  {done
                    ? 'scanned. Ready to execute.'
                    : `scanned · ${Math.ceil(100 - pct)}% left`}
                </span>
              </div>
              <div className="h-3 overflow-hidden rounded-full bg-zinc-800">
                <div
                  className={cn(
                    'h-full rounded-full transition-[width] duration-700',
                    done ? 'bg-emerald-400' : 'bg-fuchsia-400/80',
                  )}
                  style={{ width: `${pct}%` }}
                />
              </div>
              <div className="mt-1.5 text-[12px] text-inkmute">
                {job.phase === 'board' && `Board views ${job.done}/${job.total}`}
                {job.phase === 'scan' && `Scan shots ${job.done}/${job.total}`}
                {job.phase === 'finish' && 'Exporting SfM priors and fusing the mesh…'}
                {job.status === 'failed' && <span className="text-red-300">Stopped: {job.error}</span>}
              </div>
            </div>
          )}
        </div>

        {/* ── side panel: prompts ── */}
        <div className="flex w-[380px] shrink-0 flex-col gap-4 overflow-y-auto">
          {!setupDone ? (
            <>
              <div className="rounded-xl border border-indigo-400/50 bg-indigo-500/10 p-4">
                <div className="mb-1 text-[11px] font-semibold uppercase tracking-[0.16em] text-indigo-300">
                  Setup · step {step + 1} of {steps.length}
                </div>
                <div className="text-[20px] font-semibold leading-snug text-ink">{steps[step].title}</div>
                <p className="mt-2 text-[13px] leading-snug text-inkdim">{steps[step].detail}</p>
                <div className="mt-4 flex gap-2">
                  {steps[step].camera ? (
                    <>
                      <span className="flex items-center gap-2 text-[13px] text-amber-300">
                        <span className="h-2 w-2 animate-pulse rounded-full bg-amber-400" />
                        waiting for the stream
                      </span>
                      <span className="flex-1" />
                      <Button variant="outline" size="sm" onClick={() => setStep(step + 1)}>
                        Continue without camera
                      </Button>
                    </>
                  ) : (
                    <Button onClick={() => setStep(step + 1)}>Done</Button>
                  )}
                  {step > 0 && (
                    <Button variant="ghost" onClick={() => setStep(step - 1)}>
                      Back
                    </Button>
                  )}
                </div>
              </div>
              <ol className="flex flex-col gap-1.5 text-[13px]">
                {steps.map((s, i) => (
                  <li
                    key={s.title}
                    className={cn(
                      'flex gap-2',
                      i < step ? 'text-emerald-300/80' : i === step ? 'text-ink' : 'text-inkmute',
                    )}
                  >
                    <span className="w-4 shrink-0">{i < step ? '✓' : `${i + 1}`}</span>
                    {s.title}
                  </li>
                ))}
              </ol>
            </>
          ) : !job && !prompt ? (
            <div className="rounded-xl border border-emerald-400/50 bg-emerald-500/10 p-4">
              <div className="text-[20px] font-semibold text-ink">Ready to scan</div>
              <p className="mt-2 text-[13px] leading-snug text-inkdim">
                The run takes about {Math.round(PACE_S / 60 * 2) / 2} minutes. It first takes views of
                the model on the board to measure it, then walks the scan path. Follow the prompts to
                move the rig.
              </p>
              <div className="mt-4 flex gap-2">
                <Button onClick={start}>Start scan</Button>
                <Button variant="ghost" onClick={() => setStep(steps.length - 1)}>
                  Back
                </Button>
              </div>
              {error && <div className="mt-2 text-[12px] text-red-300">✕ {error}</div>}
            </div>
          ) : done ? (
            <div className="rounded-xl border border-emerald-400/60 bg-emerald-500/10 p-4">
              <div className="text-[20px] font-semibold text-ink">Scan complete</div>
              <p className="mt-2 text-[13px] leading-snug text-inkdim">
                All views are processed. Execute to see the generated mesh.
              </p>
              <div className="mt-4 flex gap-2">
                {!executed ? (
                  <Button size="lg" variant="success" className="px-8 text-[16px]" onClick={() => setExecuted(true)}>
                    Execute
                  </Button>
                ) : (
                  <Button
                    variant="outline"
                    onClick={() => {
                      if (job?.scan_id) onOpenScan(job.scan_id);
                      onClose();
                    }}
                  >
                    Open in Library
                  </Button>
                )}
              </div>
            </div>
          ) : (
            <div className="rounded-xl border border-fuchsia-400/50 bg-fuchsia-500/10 p-4">
              <div className="mb-1 text-[11px] font-semibold uppercase tracking-[0.16em] text-fuchsia-300">
                {job?.phase === 'board' ? 'Board views' : job?.phase === 'finish' ? 'Finishing' : 'Scanning'}
              </div>
              <div className="text-[20px] font-semibold leading-snug text-ink">
                {job?.phase === 'finish' ? 'Hold still: building the mesh' : prompt?.title ?? '…'}
              </div>
              {job?.phase !== 'finish' && prompt?.detail && (
                <p className="mt-2 text-[13px] leading-snug text-inkdim">{prompt.detail}</p>
              )}
              {job?.status === 'failed' && (
                <div className="mt-3 text-[13px] text-red-300">✕ {job.error}</div>
              )}
              {error && <div className="mt-2 text-[12px] text-red-300">✕ {error}</div>}
            </div>
          )}

          {/* dimensioning from the board views */}
          {board && (
            <div className="rounded-xl border border-cardline bg-zinc-900/60 p-4 text-[13px]">
              <div className="mb-2 flex items-center gap-2">
                <span className="flex-1 text-[11px] font-semibold uppercase tracking-[0.16em] text-inkdim">
                  Dimensions
                </span>
              </div>
              <div className="font-mono text-[18px] text-ink">
                {board.measured_size_mm
                  ? board.measured_size_mm.map((v) => v.toFixed(1)).join(' × ') + ' mm'
                  : 'measuring…'}
              </div>
              <div className="mt-2 text-[12px] text-inkmute">
                Board found in {board.located} of {board.views_done} views
                {board.views_done < board.views && ` (${board.views} to take)`}
              </div>
            </div>
          )}

          {job?.warnings?.map((w) => (
            <div key={w} className="text-[12px] text-amber-300">⚠ {w}</div>
          ))}
        </div>
      </div>
    </div>,
    document.body,
  );
}
