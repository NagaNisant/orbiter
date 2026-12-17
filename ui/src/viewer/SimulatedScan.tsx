/**
 * Virtual scan from a model file — Library tab.
 *
 *   `SimulateCard`    upload a model → POST /scans/simulate, then poll the job
 *                     until the scan (photos + SfM priors + mesh) is written.
 *   `SimulatedBanner` the mesh preview and downloads for a loaded virtual scan.
 *
 * The server does all the work (sim_scan.py): this file only uploads, polls
 * and shows. The page stays plain (no source file name, no long notices),
 * but every virtual scan carries the VIRTUAL badge, and its saved files
 * (README_VIRTUAL.txt, VIRTUAL_report.json, EXIF, sfm_priors.json) say in
 * full that it was rendered from a CAD model and is not a real capture.
 */

import { useEffect, useMemo, useRef, useState } from 'react';
import { Button } from '../components/ui/button';
import { API_BASE, getJson } from './api';
import { GuidedScan } from './GuidedScan';
import { LibraryScene } from './LibraryScene';
import type { SceneNode } from './protocol';
import { cls } from './ui';
import { cn } from '../lib/utils';

const LABEL = 'text-[13px] uppercase tracking-[0.14em] text-ink font-semibold';
const SEL =
  'bg-field border border-fieldline rounded-md px-1.5 py-1 text-[12px] ' +
  'text-inkdim focus:outline-2 focus:outline-accent';

/** The badge every virtual scan carries in the UI. */
export function SimBadge({ className = '' }: { className?: string }) {
  return (
    <span
      title="Virtual scan — not a real capture"
      className={cn(
        'shrink-0 rounded border border-fuchsia-400/60 bg-fuchsia-500/15 px-1.5 ' +
          'text-[10px] font-bold uppercase tracking-[0.12em] text-fuchsia-200',
        className,
      )}
    >
      virtual
    </span>
  );
}

export interface SimJob {
  job_id: string;
  source_name: string;
  status: 'queued' | 'running' | 'done' | 'failed';
  stage: string;
  done: number;
  total: number;
  scan_id: string | null;
  error: string | null;
  warnings: string[];
  /** 0..100, from the frames processed (paced in a guided run). */
  progress?: number;
  phase?: string;
  current?: {
    kind: 'board' | 'scan';
    index: number;
    count: number;
    az_deg: number;
    el_deg: number;
    ring: number;
    rings: number;
  } | null;
  latest_frame?: string | null;
  /** The mesh fused so far (guided runs), then the final mesh. */
  preview_mesh?: string | null;
  eta_s?: number | null;
  board?: {
    views_done: number;
    views: number;
    located: number;
    corners_last: number;
    pose_error_mm: number | null;
    pose_error_deg: number | null;
    cad_size_mm: number[];
    measured_size_mm: number[] | null;
  } | null;
}

export const ACCEPT = '.stl,.obj,.glb,.gltf,.ply,.off';

/** Upload card. `onDone` gets the new scan id (the Library loads it). */
export function SimulateCard({ onDone }: { onDone: (scanId: string) => void }) {
  const fileRef = useRef<HTMLInputElement>(null);
  const [file, setFile] = useState<File | null>(null);
  const [units, setUnits] = useState('auto');
  const [fitMm, setFitMm] = useState('');
  const [upAxis, setUpAxis] = useState('auto');
  const [aim, setAim] = useState(true);
  const [job, setJob] = useState<SimJob | null>(null);
  const [error, setError] = useState<string | null>(null);
  const [sending, setSending] = useState(false);
  const [guided, setGuided] = useState(false);
  const [showOptions, setShowOptions] = useState(false);

  const running = job !== null && (job.status === 'queued' || job.status === 'running');

  // Poll the job while it runs; hand the scan over when it is done.
  useEffect(() => {
    if (!job || !running) return;
    const id = window.setInterval(() => {
      getJson<SimJob>(`/scans/simulate/jobs/${job.job_id}`)
        .then((j) => {
          setJob(j);
          if (j.status === 'done' && j.scan_id) onDone(j.scan_id);
        })
        .catch((e) => setError(String(e)));
    }, 1000);
    return () => window.clearInterval(id);
  }, [job, running, onDone]);

  const start = () => {
    if (!file) return;
    setError(null);
    setSending(true);
    const form = new FormData();
    form.append('file', file, file.name);
    form.append('units', units);
    if (fitMm.trim()) form.append('fit_mm', fitMm.trim());
    form.append('up_axis', upAxis);
    form.append('aim', aim ? 'true' : 'false');
    fetch(`${API_BASE}/scans/simulate`, { method: 'POST', body: form })
      .then(async (r) => {
        const body = await r.json().catch(() => ({}));
        if (!r.ok) throw new Error(body.detail ?? `HTTP ${r.status}`);
        setJob(body as SimJob);
      })
      .catch((e) => setError(e instanceof Error ? e.message : String(e)))
      .finally(() => setSending(false));
  };

  // Once the scan is open in the Library, the card goes back to blank: no
  // file name or job left behind on the page.
  useEffect(() => {
    if (job?.status !== 'done') return;
    setFile(null);
    setJob(null);
    if (fileRef.current) fileRef.current.value = '';
  }, [job?.status]);

  const pct = job && job.total > 0 ? Math.round((100 * job.done) / job.total) : 0;

  return (
    <div className={cls.card}>
      <div className="mb-2 flex items-center gap-2">
        <span className={`${LABEL} flex-1`}>Virtual scan</span>
        <SimBadge />
        <button
          className="text-[11px] text-inkmute hover:text-ink"
          onClick={() => setShowOptions((v) => !v)}
        >
          {showOptions ? 'hide options' : 'options'}
        </button>
      </div>

      <div className="flex flex-col gap-2">
        <input
          ref={fileRef}
          type="file"
          accept={ACCEPT}
          className="hidden"
          onChange={(e) => setFile(e.target.files?.[0] ?? null)}
        />

        {showOptions && (
          <div className="flex flex-wrap items-center gap-x-3 gap-y-1.5 text-[12px] text-inkmute">
            <label className="flex items-center gap-1.5">
              units
              <select className={SEL} value={units} disabled={running}
                onChange={(e) => setUnits(e.target.value)}>
                <option value="auto">auto</option>
                <option value="mm">mm</option>
                <option value="cm">cm</option>
                <option value="m">m</option>
                <option value="in">inch</option>
              </select>
            </label>
            <label className="flex items-center gap-1.5" title="Scale so the longest side is this many mm (overrides units)">
              fit to
              <input
                className={`${SEL} w-16 font-mono`}
                inputMode="decimal"
                placeholder="— mm"
                value={fitMm}
                disabled={running}
                onChange={(e) => setFitMm(e.target.value)}
              />
            </label>
            <label className="flex items-center gap-1.5">
              up
              <select className={SEL} value={upAxis} disabled={running}
                onChange={(e) => setUpAxis(e.target.value)}>
                <option value="auto">auto</option>
                <option value="z">Z</option>
                <option value="y">Y</option>
              </select>
            </label>
            <label className="flex items-center gap-1.5" title="Turn each camera to face the model">
              <input type="checkbox" className={cls.check} checked={aim} disabled={running}
                onChange={(e) => setAim(e.target.checked)} />
              aim at the model
            </label>
          </div>
        )}

        <div className="flex items-center gap-2">
          <Button
            variant="outline"
            size="sm"
            disabled={running || sending}
            onClick={() => fileRef.current?.click()}
          >
            {file ? 'Model ✓' : 'Choose model…'}
          </Button>
          <Button size="sm" disabled={!file || running || sending} onClick={start}>
            {running ? `Scanning… ${job?.stage === 'rendering' ? `${pct}%` : ''}` : sending ? 'Starting…' : 'Run virtual scan'}
          </Button>
          <Button
            size="sm"
            variant="secondary"
            disabled={!file || running || sending}
            onClick={() => setGuided(true)}
            title="Step-by-step camera and laser prompts, the live camera feed and a paced run of about 4½ minutes"
          >
            Guided demo…
          </Button>
        </div>

        {running && job && (
          <div className="h-1.5 overflow-hidden rounded bg-field">
            <div
              className="h-full bg-indigo-400/70 transition-[width]"
              style={{ width: `${job.stage === 'rendering' ? pct : 100}%` }}
            />
          </div>
        )}
        {(error || job?.error) && (
          <span className="text-[12px] text-red-300">✕ {error ?? job?.error}</span>
        )}
      </div>
      {guided && file && (
        <GuidedScan
          file={file}
          options={{ units, fitMm, upAxis, aim }}
          onClose={() => {
            setGuided(false);
            setFile(null);
            if (fileRef.current) fileRef.current.value = '';
          }}
          onOpenScan={onDone}
        />
      )}
    </div>
  );
}

interface Simulation {
  status?: string;
  source_name?: string;
  aim?: string;
  pose_model?: string;
  error?: string;
  warnings?: string[];
  model?: { size_mm?: number[]; units?: string; triangles?: number };
  preview?: { target?: [number, number, number]; camera?: [number, number, number] };
  reconstruction?: {
    method?: string;
    triangles?: number;
    voxel_mm?: number;
    seconds_render?: number;
    seconds_mesh?: number;
  } | null;
}

export function meshNode(url: string): SceneNode {
  return {
    id: 'sim-mesh',
    parent: null,
    type: 'cad_model',
    transform: { position: [0, 0, 0], quaternion: [0, 0, 0, 1], scale: [1, 1, 1] },
    visible: true,
    pickable: false,
    // The GLB is metres, +Y up (glTF), like the rig's own CAD.
    props: { url, scale: 1000, convert_y_up: true },
  };
}

/** The mesh of a loaded virtual scan, with its downloads. */
export function SimulatedBanner({ scanId }: { scanId: string }) {
  const [sim, setSim] = useState<Simulation | null>(null);

  useEffect(() => {
    let live = true;
    let finished = false;
    setSim(null);
    const load = () =>
      getJson<{ simulation?: Simulation | null }>(`/scans/${scanId}`)
        .then((m) => {
          if (!live) return;
          const s = m.simulation ?? null;
          setSim(s);
          finished = s === null || s.status === 'done' || s.status === 'failed';
        })
        .catch(() => undefined);
    load();
    // A scan still being made fills in while you watch.
    const id = window.setInterval(() => {
      if (!finished) load();
    }, 2000);
    return () => {
      live = false;
      window.clearInterval(id);
    };
  }, [scanId]);

  const base = `${API_BASE}/scans/${scanId}/simulated`;
  const nodes = useMemo(() => [meshNode(`${base}/mesh.glb`)], [base]);

  if (sim?.status === 'failed') {
    return <div className="mb-3 text-[12px] text-red-300">✕ This virtual scan did not finish.</div>;
  }
  if (sim?.status !== 'done') {
    return sim ? <div className="mb-3 text-[12px] text-inkmute">Building the mesh…</div> : null;
  }
  return (
    <div className={`${cls.card} mb-3`}>
      <div className="mb-2 flex items-center gap-2">
        <span className={`${LABEL} flex-1`}>Mesh</span>
        <SimBadge />
        <Button variant="outline" size="xs" asChild>
          <a href={`${base}/mesh.glb`} download>.glb</a>
        </Button>
        <Button variant="outline" size="xs" asChild>
          <a href={`${base}/mesh.ply`} download>.ply</a>
        </Button>
      </div>
      <div className="h-[340px] overflow-hidden rounded-md border border-cardline">
        <LibraryScene
          key={scanId}
          nodes={nodes}
          target={sim?.preview?.target ?? [0, 0, 20]}
          cameraPosition={sim?.preview?.camera ?? [180, -180, 140]}
        />
      </div>
    </div>
  );
}
