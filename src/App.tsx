import { useCallback, useEffect, useRef, useState } from 'react';
import {
  ArrowDown,
  ArrowLeft,
  ArrowRight,
  ArrowUp,
  ChevronDown,
  ChevronUp,
  Compass,
  Pause,
  Play,
  Radar,
  Radio,
  RotateCcw,
  Square,
  Sliders,
} from 'lucide-react';
import {
  AtlasViewport,
  type CameraMode,
  type ViewportOptions,
} from './components/AtlasViewport.tsx';
import { LidarRadar, type RadarViewMode } from './components/LidarRadar.tsx';
import {
  ATLAS_URDF,
  BRIDGE_TOPICS,
  LIDAR_SPEC,
  TELEOP_DEFAULTS,
} from './sim/constants.ts';
import { OccupancyGrid } from './sim/occupancyGrid.ts';
import {
  buildTelemetrySnapshot,
  createInitialRobotState,
  resetRobotState,
  type TelemetrySnapshot,
} from './sim/simulation.ts';

type DockTab = 'teleop' | 'lidar' | 'topics' | 'spec';

function radToDeg(rad: number): number {
  return (rad * 180) / Math.PI;
}

export default function App() {
  const robotStateRef = useRef(createInitialRobotState());
  const occupancyGridRef = useRef(new OccupancyGrid());

  const [telemetry, setTelemetry] = useState<TelemetrySnapshot>(() =>
    buildTelemetrySnapshot(robotStateRef.current)
  );
  const [scanTick, setScanTick] = useState(0);

  const [paused, setPaused] = useState(false);
  const [showLidarRays, setShowLidarRays] = useState(true);
  const [showLidarPoints, setShowLidarPoints] = useState(true);
  const [showTfFrames, setShowTfFrames] = useState(true);
  const [showOdomTrail, setShowOdomTrail] = useState(true);
  const [cameraMode, setCameraMode] = useState<CameraMode>('orbit');
  const [resetToken, setResetToken] = useState(0);

  const [dockOpen, setDockOpen] = useState(true);
  const [activeTab, setActiveTab] = useState<DockTab>('teleop');
  const [radarMode, setRadarMode] = useState<RadarViewMode>('scan');

  const [linearSpeed, setLinearSpeed] = useState<number>(
    TELEOP_DEFAULTS.linearSpeed
  );
  const [angularSpeed, setAngularSpeed] = useState<number>(
    TELEOP_DEFAULTS.angularSpeed
  );
  const [activeCommand, setActiveCommand] = useState<string | null>(null);

  const linearSpeedRef = useRef(linearSpeed);
  linearSpeedRef.current = linearSpeed;
  const angularSpeedRef = useRef(angularSpeed);
  angularSpeedRef.current = angularSpeed;

  const pulseTimeoutRef = useRef<number | null>(null);
  const activeHoldRef = useRef<Set<string>>(new Set());

  const setCmdVel = useCallback(
    (vx: number, wz: number, label: string | null) => {
      robotStateRef.current.cmdVx = vx;
      robotStateRef.current.cmdWz = wz;
      setActiveCommand(label);
    },
    []
  );

  const clearPulseTimer = useCallback(() => {
    if (pulseTimeoutRef.current !== null) {
      window.clearTimeout(pulseTimeoutRef.current);
      pulseTimeoutRef.current = null;
    }
  }, []);

  const triggerPulse = useCallback(
    (vx: number, wz: number, label: string) => {
      clearPulseTimer();
      setCmdVel(vx, wz, label);
      pulseTimeoutRef.current = window.setTimeout(() => {
        if (activeHoldRef.current.size === 0) {
          setCmdVel(0, 0, null);
        }
        pulseTimeoutRef.current = null;
      }, TELEOP_DEFAULTS.pulseDuration * 1000);
    },
    [clearPulseTimer, setCmdVel]
  );

  const applyHeldKeys = useCallback(() => {
    const keys = activeHoldRef.current;
    let vx = 0;
    let wz = 0;
    let label: string | null = null;
    if (keys.has('fwd')) {
      vx += linearSpeedRef.current;
      label = 'fwd';
    }
    if (keys.has('back')) {
      vx -= linearSpeedRef.current;
      label = 'back';
    }
    if (keys.has('left')) {
      wz += angularSpeedRef.current;
      label = 'left';
    }
    if (keys.has('right')) {
      wz -= angularSpeedRef.current;
      label = 'right';
    }
    setCmdVel(vx, wz, label);
  }, [setCmdVel]);

  const handleStop = useCallback(() => {
    clearPulseTimer();
    activeHoldRef.current.clear();
    setCmdVel(0, 0, null);
  }, [clearPulseTimer, setCmdVel]);

  const handleReset = useCallback(() => {
    clearPulseTimer();
    activeHoldRef.current.clear();
    resetRobotState(robotStateRef.current);
    occupancyGridRef.current.reset();
    occupancyGridRef.current.integrateScan(robotStateRef.current);
    setActiveCommand(null);
    setResetToken((t) => t + 1);
  }, [clearPulseTimer]);

  const handleClearMap = useCallback(() => {
    occupancyGridRef.current.reset();
    occupancyGridRef.current.integrateScan(robotStateRef.current);
    setScanTick((t) => t + 1);
  }, []);

  // Keyboard teleop matching atlas_teleop.py (i, ,, j, l) + Arrow/WASD + Space stop + H toggle dock
  useEffect(() => {
    const mapKey = (key: string): string | null => {
      switch (key) {
        case 'i':
        case 'w':
        case 'ArrowUp':
          return 'fwd';
        case ',':
        case 's':
        case 'ArrowDown':
          return 'back';
        case 'j':
        case 'a':
        case 'ArrowLeft':
          return 'left';
        case 'l':
        case 'd':
        case 'ArrowRight':
          return 'right';
        default:
          return null;
      }
    };

    const onKeyDown = (e: KeyboardEvent) => {
      const target = e.target as HTMLElement | null;
      if (target && (target.tagName === 'INPUT' || target.tagName === 'TEXTAREA')) {
        return;
      }
      const k = e.key.length === 1 ? e.key.toLowerCase() : e.key;
      if (k === 'h') {
        setDockOpen((prev) => !prev);
        return;
      }
      if (k === ' ' || k === 'k') {
        e.preventDefault();
        handleStop();
        return;
      }
      const action = mapKey(k);
      if (!action) return;
      e.preventDefault();
      clearPulseTimer();
      activeHoldRef.current.add(action);
      applyHeldKeys();
    };

    const onKeyUp = (e: KeyboardEvent) => {
      const k = e.key.length === 1 ? e.key.toLowerCase() : e.key;
      const action = mapKey(k);
      if (!action) return;
      activeHoldRef.current.delete(action);
      applyHeldKeys();
    };

    const onBlur = () => {
      activeHoldRef.current.clear();
      setCmdVel(0, 0, null);
    };

    window.addEventListener('keydown', onKeyDown);
    window.addEventListener('keyup', onKeyUp);
    window.addEventListener('blur', onBlur);
    return () => {
      window.removeEventListener('keydown', onKeyDown);
      window.removeEventListener('keyup', onKeyUp);
      window.removeEventListener('blur', onBlur);
    };
  }, [applyHeldKeys, clearPulseTimer, handleStop, setCmdVel]);

  const onScanUpdate = useCallback(() => {
    setScanTick((t) => t + 1);
  }, []);

  const viewportOptions: ViewportOptions = {
    paused,
    showLidarRays,
    showLidarPoints,
    showTfFrames,
    showOdomTrail,
    cameraMode,
    resetToken,
  };

  const holdStart = (action: string, vx: number, wz: number) => () => {
    clearPulseTimer();
    activeHoldRef.current.add(action);
    setCmdVel(vx, wz, action);
  };

  const holdEnd = (action: string) => () => {
    if (activeHoldRef.current.has(action)) {
      activeHoldRef.current.delete(action);
      applyHeldKeys();
    }
  };

  return (
    <div className="relative w-full h-full overflow-hidden bg-slate-950">
      <AtlasViewport
        robotStateRef={robotStateRef}
        occupancyGridRef={occupancyGridRef}
        options={viewportOptions}
        onTelemetry={setTelemetry}
        onScanUpdate={onScanUpdate}
      />

      {/* Minimal Top-Left Header Badge */}
      <div className="pointer-events-auto fixed top-4 left-4 z-20 flex items-center gap-3 rounded-xl border border-slate-700/80 bg-slate-900/90 px-3.5 py-2 shadow-lg">
        <div className="flex flex-col">
          <div className="flex items-center gap-2">
            <span className="h-2.5 w-2.5 rounded-sm bg-blue-500" />
            <h1 className="text-sm font-semibold tracking-tight text-slate-100">
              ATLAS Simulation
            </h1>
            <span className="rounded bg-slate-800 px-1.5 py-0.5 text-[10px] font-medium text-slate-300 font-mono-num">
              atlas_world
            </span>
          </div>
          <div className="mt-0.5 flex items-center gap-3 text-[11px] text-slate-400 font-mono-num">
            <span>t={telemetry.simTime.toFixed(1)}s</span>
            <span>
              x={telemetry.x.toFixed(2)} y={telemetry.y.toFixed(2)} m
            </span>
            <span>yaw={radToDeg(telemetry.yaw).toFixed(0)}°</span>
            {telemetry.colliding && (
              <span className="text-amber-400 font-semibold">CONTACT</span>
            )}
          </div>
        </div>
      </div>

      {/* Collapsible Unified Bottom Control Dock */}
      <div className="pointer-events-none fixed bottom-4 left-1/2 z-20 flex w-[min(900px,95vw)] -translate-x-1/2 flex-col items-center">
        <button
          type="button"
          onClick={() => setDockOpen((prev) => !prev)}
          className="pointer-events-auto mb-1.5 flex items-center gap-1.5 rounded-t-lg rounded-b-sm border border-slate-700/80 bg-slate-900/92 px-3 py-1 text-[11px] font-medium text-slate-200 hover:bg-slate-800 transition-colors cursor-pointer"
        >
          {dockOpen ? (
            <>
              <ChevronDown className="h-3.5 w-3.5 text-slate-400" />
              Hide Controls
            </>
          ) : (
            <>
              <ChevronUp className="h-3.5 w-3.5 text-slate-400" />
              Show Controls
            </>
          )}
        </button>

        {dockOpen && (
          <div className="pointer-events-auto w-full rounded-2xl border border-slate-700/80 bg-slate-900/92 shadow-2xl overflow-hidden">
            {/* Tab Bar */}
            <div className="flex flex-wrap items-center justify-between gap-2 border-b border-slate-800 px-3 py-2">
              <div className="flex items-center gap-1">
                {(
                  [
                    { id: 'teleop', label: 'Teleop', icon: Compass },
                    { id: 'lidar', label: 'Lidar / SLAM', icon: Radar },
                    { id: 'topics', label: 'Topics', icon: Radio },
                    { id: 'spec', label: 'URDF Spec', icon: Sliders },
                  ] as const
                ).map((tab) => {
                  const Icon = tab.icon;
                  const active = activeTab === tab.id;
                  return (
                    <button
                      key={tab.id}
                      type="button"
                      onClick={() => setActiveTab(tab.id)}
                      className={`flex items-center gap-1.5 rounded-lg px-2.5 py-1.5 text-xs font-medium transition-colors cursor-pointer ${
                        active
                          ? 'bg-blue-600 text-white'
                          : 'text-slate-300 hover:bg-slate-800 hover:text-white'
                      }`}
                    >
                      <Icon className="h-3.5 w-3.5" />
                      {tab.label}
                    </button>
                  );
                })}
              </div>

              <div className="flex items-center gap-1.5">
                <button
                  type="button"
                  onClick={() => setPaused((p) => !p)}
                  className="flex items-center gap-1 rounded-lg border border-slate-700 bg-slate-800 px-2.5 py-1 text-xs font-medium text-slate-100 hover:bg-slate-700 cursor-pointer"
                >
                  {paused ? (
                    <>
                      <Play className="h-3 w-3 text-emerald-400" />
                      Play
                    </>
                  ) : (
                    <>
                      <Pause className="h-3 w-3 text-amber-400" />
                      Pause
                    </>
                  )}
                </button>
                <button
                  type="button"
                  onClick={handleReset}
                  className="flex items-center gap-1 rounded-lg border border-slate-700 bg-slate-800 px-2.5 py-1 text-xs font-medium text-slate-100 hover:bg-slate-700 cursor-pointer"
                >
                  <RotateCcw className="h-3 w-3 text-sky-400" />
                  Reset
                </button>
              </div>
            </div>

            {/* Panel Content */}
            <div className="px-4 py-3">
              {activeTab === 'teleop' && (
                <div className="flex flex-wrap items-center justify-between gap-4">
                  {/* D-Pad matching atlas_teleop.py keys */}
                  <div className="flex items-center gap-3">
                    <div className="grid grid-cols-3 gap-1.5">
                      <div />
                      <button
                        type="button"
                        onPointerDown={holdStart('fwd', linearSpeed, 0)}
                        onPointerUp={holdEnd('fwd')}
                        onPointerLeave={holdEnd('fwd')}
                        onClick={() => triggerPulse(linearSpeed, 0, 'fwd')}
                        title="Forward (i / W / Up)"
                        className={`flex h-9 w-10 items-center justify-center rounded-lg border text-xs font-semibold cursor-pointer ${
                          activeCommand === 'fwd'
                            ? 'border-blue-400 bg-blue-600 text-white'
                            : 'border-slate-700 bg-slate-800 text-slate-200 hover:bg-slate-700'
                        }`}
                      >
                        <ArrowUp className="h-4 w-4" />
                      </button>
                      <div />
                      <button
                        type="button"
                        onPointerDown={holdStart('left', 0, angularSpeed)}
                        onPointerUp={holdEnd('left')}
                        onPointerLeave={holdEnd('left')}
                        onClick={() => triggerPulse(0, angularSpeed, 'left')}
                        title="Turn Left (j / A / Left)"
                        className={`flex h-9 w-10 items-center justify-center rounded-lg border text-xs font-semibold cursor-pointer ${
                          activeCommand === 'left'
                            ? 'border-blue-400 bg-blue-600 text-white'
                            : 'border-slate-700 bg-slate-800 text-slate-200 hover:bg-slate-700'
                        }`}
                      >
                        <ArrowLeft className="h-4 w-4" />
                      </button>
                      <button
                        type="button"
                        onClick={handleStop}
                        title="Stop (Space / k)"
                        className="flex h-9 w-10 items-center justify-center rounded-lg border border-rose-700/70 bg-rose-950/70 text-rose-300 hover:bg-rose-900/80 cursor-pointer"
                      >
                        <Square className="h-3.5 w-3.5 fill-current" />
                      </button>
                      <button
                        type="button"
                        onPointerDown={holdStart('right', 0, -angularSpeed)}
                        onPointerUp={holdEnd('right')}
                        onPointerLeave={holdEnd('right')}
                        onClick={() => triggerPulse(0, -angularSpeed, 'right')}
                        title="Turn Right (l / D / Right)"
                        className={`flex h-9 w-10 items-center justify-center rounded-lg border text-xs font-semibold cursor-pointer ${
                          activeCommand === 'right'
                            ? 'border-blue-400 bg-blue-600 text-white'
                            : 'border-slate-700 bg-slate-800 text-slate-200 hover:bg-slate-700'
                        }`}
                      >
                        <ArrowRight className="h-4 w-4" />
                      </button>
                      <div />
                      <button
                        type="button"
                        onPointerDown={holdStart('back', -linearSpeed, 0)}
                        onPointerUp={holdEnd('back')}
                        onPointerLeave={holdEnd('back')}
                        onClick={() => triggerPulse(-linearSpeed, 0, 'back')}
                        title="Backward (, / S / Down)"
                        className={`flex h-9 w-10 items-center justify-center rounded-lg border text-xs font-semibold cursor-pointer ${
                          activeCommand === 'back'
                            ? 'border-blue-400 bg-blue-600 text-white'
                            : 'border-slate-700 bg-slate-800 text-slate-200 hover:bg-slate-700'
                        }`}
                      >
                        <ArrowDown className="h-4 w-4" />
                      </button>
                      <div />
                    </div>

                    <div className="text-[11px] text-slate-400 leading-relaxed">
                      <div className="font-semibold text-slate-200 mb-0.5">
                        /cmd_vel (keys: i , j l)
                      </div>
                      <div className="font-mono-num text-slate-300">
                        lin.x: {telemetry.vx.toFixed(2)} m/s
                      </div>
                      <div className="font-mono-num text-slate-300">
                        ang.z: {telemetry.wz.toFixed(2)} rad/s
                      </div>
                      <div className="mt-0.5 text-[10px] text-slate-500">
                        Arrows or WASD also drive · Space stops
                      </div>
                    </div>
                  </div>

                  {/* Speed Sliders */}
                  <div className="flex flex-col gap-2 min-w-[180px]">
                    <label className="flex flex-col gap-1 text-[11px] text-slate-300">
                      <div className="flex justify-between">
                        <span>Linear Speed</span>
                        <span className="font-mono-num text-sky-300">
                          {linearSpeed.toFixed(2)} m/s
                        </span>
                      </div>
                      <input
                        type="range"
                        min={0.05}
                        max={0.6}
                        step={0.05}
                        value={linearSpeed}
                        onChange={(e) => setLinearSpeed(parseFloat(e.target.value))}
                        className="accent-blue-500 cursor-pointer"
                      />
                    </label>
                    <label className="flex flex-col gap-1 text-[11px] text-slate-300">
                      <div className="flex justify-between">
                        <span>Angular Speed</span>
                        <span className="font-mono-num text-sky-300">
                          {angularSpeed.toFixed(2)} rad/s
                        </span>
                      </div>
                      <input
                        type="range"
                        min={0.2}
                        max={1.5}
                        step={0.1}
                        value={angularSpeed}
                        onChange={(e) => setAngularSpeed(parseFloat(e.target.value))}
                        className="accent-blue-500 cursor-pointer"
                      />
                    </label>
                  </div>

                  {/* Camera Mode & Quick Overlays */}
                  <div className="flex flex-col gap-2">
                    <div className="text-[11px] font-medium text-slate-400">
                      Camera Mode
                    </div>
                    <div className="flex items-center gap-1">
                      {(['orbit', 'follow', 'top'] as const).map((mode) => (
                        <button
                          key={mode}
                          type="button"
                          onClick={() => setCameraMode(mode)}
                          className={`rounded-md px-2.5 py-1 text-xs capitalize cursor-pointer ${
                            cameraMode === mode
                              ? 'bg-sky-600 text-white'
                              : 'bg-slate-800 text-slate-300 hover:bg-slate-700'
                          }`}
                        >
                          {mode}
                        </button>
                      ))}
                    </div>
                    <div className="flex flex-wrap items-center gap-1.5 pt-0.5">
                      {[
                        { label: 'Rays', val: showLidarRays, set: setShowLidarRays },
                        { label: 'Points', val: showLidarPoints, set: setShowLidarPoints },
                        { label: 'TF', val: showTfFrames, set: setShowTfFrames },
                        { label: 'Trail', val: showOdomTrail, set: setShowOdomTrail },
                      ].map((opt) => (
                        <button
                          key={opt.label}
                          type="button"
                          onClick={() => opt.set((v) => !v)}
                          className={`rounded border px-2 py-0.5 text-[11px] cursor-pointer ${
                            opt.val
                              ? 'border-emerald-500/60 bg-emerald-950/70 text-emerald-300'
                              : 'border-slate-700 bg-slate-800/80 text-slate-400'
                          }`}
                        >
                          {opt.label}
                        </button>
                      ))}
                    </div>
                  </div>
                </div>
              )}

              {activeTab === 'lidar' && (
                <div className="flex flex-wrap items-center gap-5">
                  <div className="w-[168px] shrink-0">
                    <LidarRadar
                      robotStateRef={robotStateRef}
                      occupancyGridRef={occupancyGridRef}
                      mode={radarMode}
                      scanTick={scanTick}
                    />
                  </div>
                  <div className="flex-1 min-w-[220px] flex flex-col gap-3">
                    <div className="flex flex-wrap items-center gap-2">
                      <button
                        type="button"
                        onClick={() => setRadarMode('scan')}
                        className={`rounded-lg px-3 py-1.5 text-xs font-medium cursor-pointer ${
                          radarMode === 'scan'
                            ? 'bg-blue-600 text-white'
                            : 'bg-slate-800 text-slate-300 hover:bg-slate-700'
                        }`}
                      >
                        /scan Polar (360°)
                      </button>
                      <button
                        type="button"
                        onClick={() => setRadarMode('slam')}
                        className={`rounded-lg px-3 py-1.5 text-xs font-medium cursor-pointer ${
                          radarMode === 'slam'
                            ? 'bg-blue-600 text-white'
                            : 'bg-slate-800 text-slate-300 hover:bg-slate-700'
                        }`}
                      >
                        5 cm SLAM Map
                      </button>
                      {radarMode === 'slam' && (
                        <button
                          type="button"
                          onClick={handleClearMap}
                          className="rounded-lg border border-slate-700 bg-slate-800 px-2.5 py-1.5 text-xs text-slate-200 hover:bg-slate-700 cursor-pointer"
                        >
                          Clear Map
                        </button>
                      )}
                    </div>

                    <div className="grid grid-cols-2 sm:grid-cols-4 gap-2 text-xs">
                      <div className="rounded-lg border border-slate-800 bg-slate-950/80 px-2.5 py-2">
                        <div className="text-[10px] text-slate-400">Rays</div>
                        <div className="font-mono-num font-semibold text-slate-100">
                          {telemetry.validRays}/{LIDAR_SPEC.samples}
                        </div>
                      </div>
                      <div className="rounded-lg border border-slate-800 bg-slate-950/80 px-2.5 py-2">
                        <div className="text-[10px] text-slate-400">Min Range</div>
                        <div className="font-mono-num font-semibold text-rose-300">
                          {telemetry.minRange.toFixed(2)} m
                        </div>
                      </div>
                      <div className="rounded-lg border border-slate-800 bg-slate-950/80 px-2.5 py-2">
                        <div className="text-[10px] text-slate-400">Max Hit</div>
                        <div className="font-mono-num font-semibold text-sky-300">
                          {telemetry.maxValidRange.toFixed(2)} m
                        </div>
                      </div>
                      <div className="rounded-lg border border-slate-800 bg-slate-950/80 px-2.5 py-2">
                        <div className="text-[10px] text-slate-400">Scan Rate</div>
                        <div className="font-mono-num font-semibold text-emerald-300">
                          {LIDAR_SPEC.updateRateHz} Hz (#{telemetry.scanCount})
                        </div>
                      </div>
                    </div>

                    <div className="flex flex-wrap gap-2 text-[11px] text-slate-400">
                      <span>Range: {LIDAR_SPEC.minRange}–{LIDAR_SPEC.maxRange} m</span>
                      <span>·</span>
                      <span>Resolution: {LIDAR_SPEC.resolution} m</span>
                      <span>·</span>
                      <span>Frame: lidar_link (z = {ATLAS_URDF.lidarOffsetZ} m)</span>
                    </div>
                  </div>
                </div>
              )}

              {activeTab === 'topics' && (
                <div className="grid grid-cols-1 sm:grid-cols-2 lg:grid-cols-3 gap-2">
                  {BRIDGE_TOPICS.map((item) => {
                    let liveValue = '';
                    if (item.topic === '/clock') {
                      liveValue = `sec=${telemetry.simTime.toFixed(2)}`;
                    } else if (item.topic === '/cmd_vel') {
                      liveValue = `v=${telemetry.cmdVx.toFixed(2)} w=${telemetry.cmdWz.toFixed(2)}`;
                    } else if (item.topic === '/odom') {
                      liveValue = `(${telemetry.x.toFixed(2)}, ${telemetry.y.toFixed(2)}, ${radToDeg(telemetry.yaw).toFixed(0)}°)`;
                    } else if (item.topic === '/tf') {
                      liveValue = 'odom → base_link → lidar_link';
                    } else if (item.topic === '/joint_states') {
                      liveValue = `L=${telemetry.leftWheelAngle.toFixed(1)} R=${telemetry.rightWheelAngle.toFixed(1)} rad`;
                    } else if (item.topic === '/scan') {
                      liveValue = `${telemetry.validRays} pts, min=${telemetry.minRange.toFixed(2)}m`;
                    }

                    return (
                      <div
                        key={item.topic}
                        className="rounded-lg border border-slate-800 bg-slate-950/80 px-3 py-2 flex flex-col gap-0.5"
                      >
                        <div className="flex items-center justify-between gap-2">
                          <span className="font-mono-num text-xs font-semibold text-sky-300">
                            {item.topic}
                          </span>
                          <span
                            className={`text-[9px] font-medium px-1.5 py-0.5 rounded ${
                              item.direction === 'ROS_TO_GZ'
                                ? 'bg-amber-950/80 text-amber-300'
                                : 'bg-emerald-950/80 text-emerald-300'
                            }`}
                          >
                            {item.direction === 'ROS_TO_GZ' ? 'IN' : 'OUT'}
                          </span>
                        </div>
                        <div className="text-[10px] text-slate-500 truncate">
                          {item.rosType}
                        </div>
                        <div className="mt-1 font-mono-num text-[11px] text-slate-200 truncate">
                          {liveValue}
                        </div>
                      </div>
                    );
                  })}
                </div>
              )}

              {activeTab === 'spec' && (
                <div className="grid grid-cols-2 sm:grid-cols-4 gap-2 text-xs">
                  <div className="rounded-lg border border-slate-800 bg-slate-950/80 px-3 py-2">
                    <div className="text-[10px] text-slate-400">Body (L×W×H)</div>
                    <div className="font-mono-num text-slate-100 mt-0.5">
                      {ATLAS_URDF.bodyX} × {ATLAS_URDF.bodyY} × {ATLAS_URDF.bodyZ} m
                    </div>
                  </div>
                  <div className="rounded-lg border border-slate-800 bg-slate-950/80 px-3 py-2">
                    <div className="text-[10px] text-slate-400">Drive Wheels</div>
                    <div className="font-mono-num text-slate-100 mt-0.5">
                      r={ATLAS_URDF.wheelR} m · gap={ATLAS_URDF.wheelSeparation} m
                    </div>
                  </div>
                  <div className="rounded-lg border border-slate-800 bg-slate-950/80 px-3 py-2">
                    <div className="text-[10px] text-slate-400">Casters (Front/Back)</div>
                    <div className="font-mono-num text-slate-100 mt-0.5">
                      r={ATLAS_URDF.casterR} m · x=±{ATLAS_URDF.casterX} m
                    </div>
                  </div>
                  <div className="rounded-lg border border-slate-800 bg-slate-950/80 px-3 py-2">
                    <div className="text-[10px] text-slate-400">Lidar Mount</div>
                    <div className="font-mono-num text-slate-100 mt-0.5">
                      z=+{ATLAS_URDF.lidarOffsetZ} m · {LIDAR_SPEC.samples} pts
                    </div>
                  </div>
                  <div className="rounded-lg border border-slate-800 bg-slate-950/80 px-3 py-2">
                    <div className="text-[10px] text-slate-400">Arena Walls</div>
                    <div className="font-mono-num text-slate-100 mt-0.5">
                      6.1 × 6.1 × 0.5 m
                    </div>
                  </div>
                  <div className="rounded-lg border border-slate-800 bg-slate-950/80 px-3 py-2">
                    <div className="text-[10px] text-slate-400">Box Obstacle</div>
                    <div className="font-mono-num text-slate-100 mt-0.5">
                      (1.2, 0.8) · 0.5³ m
                    </div>
                  </div>
                  <div className="rounded-lg border border-slate-800 bg-slate-950/80 px-3 py-2">
                    <div className="text-[10px] text-slate-400">Cylinder Obstacle</div>
                    <div className="font-mono-num text-slate-100 mt-0.5">
                      (-1.0, -1.0) · r=0.25 m
                    </div>
                  </div>
                  <div className="rounded-lg border border-slate-800 bg-slate-950/80 px-3 py-2">
                    <div className="text-[10px] text-slate-400">DiffDrive / Odom</div>
                    <div className="font-mono-num text-slate-100 mt-0.5">
                      {ATLAS_URDF.odomPublishHz} Hz · #{telemetry.odomCount}
                    </div>
                  </div>
                </div>
              )}
            </div>
          </div>
        )}
      </div>
    </div>
  );
}
