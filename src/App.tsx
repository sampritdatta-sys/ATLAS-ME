import { useCallback, useEffect, useMemo, useRef, useState } from 'react';
import {
  ArrowDown,
  ArrowLeft,
  ArrowRight,
  ArrowUp,
  Check,
  ChevronDown,
  ChevronUp,
  Compass,
  Copy,
  Cpu,
  Download,
  Flag,
  MapPin,
  Package,
  Pause,
  Play,
  Plus,
  Radar,
  Radio,
  RotateCcw,
  ShieldAlert,
  Square,
  Trash2,
  Trophy,
  UserRound,
} from 'lucide-react';
import {
  AtlasViewport,
  type CameraMode,
  type FollowTelemetry,
  type ViewportOptions,
} from './components/AtlasViewport.tsx';
import { LidarRadar, type RadarViewMode } from './components/LidarRadar.tsx';
import { PidChart } from './components/PidChart.tsx';
import {
  downloadBundleZip,
  generateRos2BundleFiles,
} from './export/rosBundle.ts';
import {
  BRIDGE_TOPICS,
  DEFAULT_NAV2_CONFIG,
  LIDAR_SPEC,
  TELEOP_DEFAULTS,
  type Nav2Config,
} from './sim/constants.ts';
import {
  CHARACTER_RADIUS,
  createInitialCharacterState,
  type CharacterPattern,
} from './sim/character.ts';
import { OccupancyGrid } from './sim/occupancyGrid.ts';
import { DEFAULT_PID_CONFIG, type PidConfig } from './sim/pidController.ts';
import {
  pickBestReachableFrontier,
  planGlobalPath,
  type NavBenchmarkEntry,
  type Waypoint,
} from './sim/planner.ts';
import {
  buildTelemetrySnapshot,
  computeLidarScan,
  createInitialRobotState,
  resetRobotState,
  type TelemetrySnapshot,
} from './sim/simulation.ts';
import {
  WORLD_LIST,
  WORLDS,
  type CylinderObstacle,
  type WorldId,
} from './sim/worlds.ts';

type DockTab = 'teleop' | 'nav' | 'pid' | 'topics' | 'bundle';

function radToDeg(rad: number): number {
  return (rad * 180) / Math.PI;
}

export default function App() {
  const [worldId, setWorldId] = useState<WorldId>('atlas_world');
  const world = WORLDS[worldId];

  const robotStateRef = useRef(createInitialRobotState(world));
  const characterStateRef = useRef(createInitialCharacterState(world));
  const occupancyGridRef = useRef(new OccupancyGrid(0.05, world.mapExtent));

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
  const [radarMode, setRadarMode] = useState<RadarViewMode>('nav2');

  // Teleop state
  const [linearSpeed, setLinearSpeed] = useState<number>(
    TELEOP_DEFAULTS.linearSpeed
  );
  const [angularSpeed, setAngularSpeed] = useState<number>(
    TELEOP_DEFAULTS.angularSpeed
  );
  const [activeCommand, setActiveCommand] = useState<string | null>(null);

  // Start & Finish course state
  const [startPoint, setStartPoint] = useState<Waypoint>({
    x: world.defaultStart.x,
    y: world.defaultStart.y,
  });
  const [finishPoint, setFinishPoint] = useState<Waypoint>({
    x: world.defaultFinish.x,
    y: world.defaultFinish.y,
  });
  const [mapClickMode, setMapClickMode] = useState<'finish' | 'start'>('finish');
  const [runActive, setRunActive] = useState(false);
  const [runResult, setRunResult] = useState<{
    timeSec: number;
    distanceM: number;
    collided: boolean;
  } | null>(null);
  const [bestTimes, setBestTimes] = useState<Partial<Record<WorldId, number>>>({});
  const runStartTimeRef = useRef<number>(0);
  const runStartDistRef = useRef<number>(0);

  // Nav2 & dynamic obstacles state
  const [dynamicObstacles, setDynamicObstacles] = useState<CylinderObstacle[]>([]);
  const [navConfig, setNavConfig] = useState<Nav2Config>(DEFAULT_NAV2_CONFIG);
  const [scanRateHz, setScanRateHz] = useState<number>(20);
  const [exploring, setExploring] = useState(false);
  const exploringRef = useRef(false);
  exploringRef.current = exploring;
  const [followMode, setFollowMode] = useState(false);
  const [followDistance, setFollowDistance] = useState<number>(0.95);
  const [charPattern, setCharPattern] = useState<CharacterPattern>('patrol');
  const [charSpeed, setCharSpeed] = useState<number>(0.22);
  const [followInfo, setFollowInfo] = useState<FollowTelemetry>({
    distance: 1.5,
    status: 'following',
    x: 0.2,
    y: -0.4,
  });
  const [navGoal, setNavGoal] = useState<Waypoint | null>(null);
  const [navPath, setNavPath] = useState<Waypoint[]>([]);
  const [navMessage, setNavMessage] = useState<string>(
    'Click Start Auto Run, Explore Field, Follow, or click the map'
  );
  const [benchmarks, setBenchmarks] = useState<NavBenchmarkEntry[]>([]);
  const navStartTimeRef = useRef<number>(0);

  // ESP32 PID config & watchdog test
  const [pidConfig, setPidConfig] = useState<PidConfig>(DEFAULT_PID_CONFIG);
  const [watchdogTest, setWatchdogTest] = useState(false);

  // Pi 5 bundle viewer state
  const bundleFiles = useMemo(
    () => generateRos2BundleFiles(pidConfig, navConfig),
    [pidConfig, navConfig]
  );
  const [selectedFilePath, setSelectedFilePath] = useState<string>(
    bundleFiles[0].path
  );
  const [copiedPath, setCopiedPath] = useState<string | null>(null);
  const [exportStatus, setExportStatus] = useState<string | null>(null);

  const selectedFile =
    bundleFiles.find((f) => f.path === selectedFilePath) ?? bundleFiles[0];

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
      robotStateRef.current.lastCmdSimTime = robotStateRef.current.simTime;
      setActiveCommand(label);
    },
    []
  );

  const cancelNav = useCallback(() => {
    setExploring(false);
    setFollowMode(false);
    setNavGoal(null);
    setNavPath([]);
  }, []);

  const clearPulseTimer = useCallback(() => {
    if (pulseTimeoutRef.current !== null) {
      window.clearTimeout(pulseTimeoutRef.current);
      pulseTimeoutRef.current = null;
    }
  }, []);

  const triggerPulse = useCallback(
    (vx: number, wz: number, label: string, ms = TELEOP_DEFAULTS.pulseDuration * 1000) => {
      cancelNav();
      setWatchdogTest(false);
      clearPulseTimer();
      setCmdVel(vx, wz, label);
      pulseTimeoutRef.current = window.setTimeout(() => {
        if (activeHoldRef.current.size === 0) {
          setCmdVel(0, 0, null);
        }
        pulseTimeoutRef.current = null;
      }, ms);
    },
    [cancelNav, clearPulseTimer, setCmdVel]
  );

  const applyHeldKeys = useCallback(() => {
    const keys = activeHoldRef.current;
    if (keys.size > 0) {
      cancelNav();
      setWatchdogTest(false);
    }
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
  }, [cancelNav, setCmdVel]);

  const handleStop = useCallback(() => {
    clearPulseTimer();
    activeHoldRef.current.clear();
    cancelNav();
    setRunActive(false);
    setCmdVel(0, 0, null);
  }, [cancelNav, clearPulseTimer, setCmdVel]);

  const handleReset = useCallback(() => {
    clearPulseTimer();
    activeHoldRef.current.clear();
    cancelNav();
    setWatchdogTest(false);
    setRunActive(false);
    setRunResult(null);
    setDynamicObstacles([]);
    resetRobotState(robotStateRef.current, world);
    robotStateRef.current.x = startPoint.x;
    robotStateRef.current.y = startPoint.y;
    robotStateRef.current.yaw = Math.atan2(
      finishPoint.y - startPoint.y,
      finishPoint.x - startPoint.x
    );
    characterStateRef.current = createInitialCharacterState(world);
    characterStateRef.current.speed = charSpeed;
    const resetObs: CylinderObstacle[] =
      world.id === 'follow_room'
        ? [
            ...[],
            {
              id: 'character',
              x: characterStateRef.current.x,
              y: characterStateRef.current.y,
              z: 0.75,
              radius: CHARACTER_RADIUS,
              length: 1.5,
              dynamic: true,
            },
          ]
        : [];
    computeLidarScan(robotStateRef.current, world, resetObs);
    occupancyGridRef.current.resize(world.mapExtent, 0.05);
    occupancyGridRef.current.integrateScan(robotStateRef.current);
    setActiveCommand(null);
    setNavMessage(
      world.id === 'follow_room'
        ? 'Ready in clean Follow Room — click Follow to track character'
        : 'Ready at Start pad'
    );
    setResetToken((t) => t + 1);
  }, [cancelNav, clearPulseTimer, world, startPoint, finishPoint, charSpeed]);

  const handleSwitchWorld = useCallback(
    (nextId: WorldId) => {
      const nextWorld = WORLDS[nextId];
      clearPulseTimer();
      activeHoldRef.current.clear();
      cancelNav();
      setWatchdogTest(false);
      setRunActive(false);
      setRunResult(null);
      setDynamicObstacles([]);
      setBenchmarks([]);
      setWorldId(nextId);
      setStartPoint({ x: nextWorld.defaultStart.x, y: nextWorld.defaultStart.y });
      setFinishPoint({ x: nextWorld.defaultFinish.x, y: nextWorld.defaultFinish.y });
      resetRobotState(robotStateRef.current, nextWorld);
      characterStateRef.current = createInitialCharacterState(nextWorld);
      characterStateRef.current.speed = charSpeed;
      setCharPattern(characterStateRef.current.pattern);
      occupancyGridRef.current.resize(nextWorld.mapExtent, 0.05);
      occupancyGridRef.current.integrateScan(robotStateRef.current);
      setNavMessage(
        nextId === 'follow_room'
          ? 'Clean Follow Room ready — click Follow or click the floor to move the character'
          : `Loaded ${nextWorld.name} — ready for Start → Finish run`
      );
      setResetToken((t) => t + 1);
    },
    [cancelNav, clearPulseTimer, charSpeed]
  );

  const startFollowMode = useCallback(() => {
    const cleanWorld = WORLDS.follow_room;
    clearPulseTimer();
    activeHoldRef.current.clear();
    setWatchdogTest(false);
    setPaused(false);
    setExploring(false);
    setRunActive(false);
    setRunResult(null);
    setNavGoal(null);
    setNavPath([]);

    if (worldId !== 'follow_room') {
      setDynamicObstacles([]);
      setBenchmarks([]);
      setWorldId('follow_room');
      setStartPoint({ x: cleanWorld.defaultStart.x, y: cleanWorld.defaultStart.y });
      setFinishPoint({ x: cleanWorld.defaultFinish.x, y: cleanWorld.defaultFinish.y });
      resetRobotState(robotStateRef.current, cleanWorld);
      occupancyGridRef.current.resize(cleanWorld.mapExtent, 0.05);
      occupancyGridRef.current.integrateScan(robotStateRef.current);
      setResetToken((t) => t + 1);
    }

    const nextChar = createInitialCharacterState(cleanWorld);
    nextChar.speed = charSpeed;
    nextChar.pattern = charPattern === 'idle' ? 'patrol' : charPattern;
    characterStateRef.current = nextChar;
    setCharPattern(nextChar.pattern);
    setFollowMode(true);
    setFollowInfo({
      distance: Math.hypot(
        nextChar.x - robotStateRef.current.x,
        nextChar.y - robotStateRef.current.y
      ),
      status: 'following',
      x: nextChar.x,
      y: nextChar.y,
    });
    setNavMessage('Following character in clean Follow Room — click floor to steer them');
  }, [clearPulseTimer, worldId, charSpeed, charPattern]);

  const handleSetCharPattern = useCallback((pattern: CharacterPattern) => {
    characterStateRef.current.pattern = pattern;
    setCharPattern(pattern);
    if (pattern === 'click') {
      setNavMessage('Click anywhere on the Follow Room floor to walk the character there');
    }
  }, []);

  const handleSetCharSpeed = useCallback((speed: number) => {
    characterStateRef.current.speed = speed;
    setCharSpeed(speed);
  }, []);

  const handleFloorClick = useCallback((pt: Waypoint) => {
    characterStateRef.current.pattern = 'click';
    characterStateRef.current.targetX = pt.x;
    characterStateRef.current.targetY = pt.y;
    setCharPattern('click');
    setNavMessage(
      `Walking character to (${pt.x.toFixed(1)}, ${pt.y.toFixed(1)})`
    );
  }, []);

  const startCourseRun = useCallback(
    (autonomous: boolean) => {
      clearPulseTimer();
      activeHoldRef.current.clear();
      setWatchdogTest(false);
      setPaused(false);
      setExploring(false);
      setFollowMode(false);
      setRunResult(null);

      // Move robot cleanly to Start pad facing Finish
      const st = robotStateRef.current;
      st.x = startPoint.x;
      st.y = startPoint.y;
      st.yaw = Math.atan2(
        finishPoint.y - startPoint.y,
        finishPoint.x - startPoint.x
      );
      st.vx = 0;
      st.wz = 0;
      st.cmdVx = 0;
      st.cmdWz = 0;
      st.totalDistance = 0;
      st.colliding = false;
      st.watchdogTripped = false;
      st.lastCmdSimTime = st.simTime;
      st.lastScanTime = -1;
      st.esp32.reset();
      setActiveCommand(null);

      const planningObs: CylinderObstacle[] =
        world.id === 'follow_room'
          ? [
              ...dynamicObstacles,
              {
                id: 'character',
                x: characterStateRef.current.x,
                y: characterStateRef.current.y,
                z: 0.75,
                radius: CHARACTER_RADIUS,
                length: 1.5,
                dynamic: true,
              },
            ]
          : dynamicObstacles;

      // Refresh lidar immediately at the Start pose so clearances are never stale
      computeLidarScan(st, world, planningObs);
      occupancyGridRef.current.resize(world.mapExtent, 0.05);
      occupancyGridRef.current.integrateScan(st);

      runStartTimeRef.current = st.simTime;
      runStartDistRef.current = 0;
      navStartTimeRef.current = st.simTime;
      setResetToken((t) => t + 1);

      if (autonomous) {
        const path = planGlobalPath(
          startPoint.x,
          startPoint.y,
          finishPoint.x,
          finishPoint.y,
          world,
          planningObs,
          navConfig.inflationRadius
        );
        if (!path) {
          setRunActive(false);
          setNavGoal(null);
          setNavPath([]);
          setNavMessage('Finish path blocked — move Start/Finish or clear obstacles');
          return;
        }
        setFinishPoint(finishPoint);
        setNavGoal(finishPoint);
        setNavPath(path);
        setRunActive(true);
        setNavMessage('Autonomous run in progress: Start → Finish');
      } else {
        setNavGoal(null);
        setNavPath([]);
        setRunActive(true);
        setNavMessage('Manual run started — drive to the Finish gate!');
      }
    },
    [clearPulseTimer, startPoint, finishPoint, world, dynamicObstacles, navConfig.inflationRadius]
  );

  const startExploreField = useCallback(() => {
    clearPulseTimer();
    activeHoldRef.current.clear();
    setWatchdogTest(false);
    setPaused(false);
    setRunResult(null);
    setRadarMode('slam');

    const st = robotStateRef.current;
    occupancyGridRef.current.integrateScan(st);
    const frontiers = occupancyGridRef.current.detectFrontiers(st.x, st.y);
    const next = pickBestReachableFrontier(
      st.x,
      st.y,
      frontiers,
      world,
      dynamicObstacles,
      navConfig.inflationRadius
    );

    if (!next) {
      const pct = (occupancyGridRef.current.exploredRatio() * 100).toFixed(0);
      setExploring(false);
      setRunActive(false);
      setNavGoal(null);
      setNavPath([]);
      setNavMessage(`Field already mapped (${pct}% explored)`);
      return;
    }

    runStartTimeRef.current = st.simTime;
    runStartDistRef.current = st.totalDistance;
    navStartTimeRef.current = st.simTime;
    setExploring(true);
    setRunActive(true);
    setNavGoal(next.target);
    setNavPath(next.path);
    setNavMessage(
      `Exploring field — ${frontiers.length} frontier${frontiers.length === 1 ? '' : 's'} remaining`
    );
    setScanTick((t) => t + 1);
  }, [clearPulseTimer, world, dynamicObstacles, navConfig.inflationRadius]);

  const handleMapClick = useCallback(
    (pt: Waypoint) => {
      if (followMode) {
        handleFloorClick(pt);
        return;
      }
      if (mapClickMode === 'start') {
        setStartPoint(pt);
        setRunResult(null);
        if (!runActive) {
          robotStateRef.current.x = pt.x;
          robotStateRef.current.y = pt.y;
          robotStateRef.current.yaw = Math.atan2(
            finishPoint.y - pt.y,
            finishPoint.x - pt.x
          );
          setResetToken((t) => t + 1);
        }
        setNavMessage(`Start pad moved to (${pt.x.toFixed(1)}, ${pt.y.toFixed(1)})`);
      } else {
        setExploring(false);
        setFinishPoint(pt);
        setRunResult(null);
        const st = robotStateRef.current;
        setWatchdogTest(false);
        const path = planGlobalPath(
          st.x,
          st.y,
          pt.x,
          pt.y,
          world,
          dynamicObstacles,
          navConfig.inflationRadius
        );
        if (!path) {
          setNavMessage('Finish blocked or too close to a wall — pick an open spot');
          return;
        }
        setNavGoal(pt);
        setNavPath(path);
        setRunActive(true);
        runStartTimeRef.current = st.simTime;
        runStartDistRef.current = st.totalDistance;
        navStartTimeRef.current = st.simTime;
        setNavMessage(`Finish set to (${pt.x.toFixed(1)}, ${pt.y.toFixed(1)}) — driving!`);
      }
    },
    [followMode, handleFloorClick, mapClickMode, runActive, finishPoint, world, dynamicObstacles, navConfig.inflationRadius]
  );

  const sendNavGoal = useCallback(
    (goal: Waypoint) => {
      setExploring(false);
      setFinishPoint(goal);
      setRunResult(null);
      const st = robotStateRef.current;
      setWatchdogTest(false);
      const path = planGlobalPath(
        st.x,
        st.y,
        goal.x,
        goal.y,
        world,
        dynamicObstacles,
        navConfig.inflationRadius
      );
      if (!path) {
        setNavMessage('Finish blocked or too close to a wall — pick an open spot');
        return;
      }
      setNavGoal(goal);
      setNavPath(path);
      setRunActive(true);
      runStartTimeRef.current = st.simTime;
      runStartDistRef.current = st.totalDistance;
      navStartTimeRef.current = st.simTime;
      setNavMessage(`Navigating to Finish (${goal.x.toFixed(1)}, ${goal.y.toFixed(1)})`);
    },
    [world, dynamicObstacles, navConfig.inflationRadius]
  );

  const handleGoalReached = useCallback(
    (collidedDuringNav: boolean) => {
      const st = robotStateRef.current;

      if (exploringRef.current) {
        occupancyGridRef.current.integrateScan(st);
        const frontiers = occupancyGridRef.current.detectFrontiers(st.x, st.y);
        const next = pickBestReachableFrontier(
          st.x,
          st.y,
          frontiers,
          world,
          dynamicObstacles,
          navConfig.inflationRadius
        );
        const pct = (occupancyGridRef.current.exploredRatio() * 100).toFixed(0);
        if (next) {
          setNavGoal(next.target);
          setNavPath(next.path);
          setNavMessage(
            `Scanning field (${pct}% mapped) — ${frontiers.length} frontier${frontiers.length === 1 ? '' : 's'} left`
          );
          setScanTick((t) => t + 1);
          return;
        }
        const duration = Math.max(0.1, st.simTime - runStartTimeRef.current);
        const distanceM = Math.max(0, st.totalDistance - runStartDistRef.current);
        setExploring(false);
        setRunActive(false);
        setNavGoal(null);
        setNavPath([]);
        setRunResult({ timeSec: duration, distanceM, collided: collidedDuringNav });
        setNavMessage(`Field scan complete — ${pct}% mapped in ${duration.toFixed(1)}s`);
        setScanTick((t) => t + 1);
        return;
      }

      const target = navGoal ?? finishPoint;
      const duration = Math.max(
        0.1,
        st.simTime - (runActive ? runStartTimeRef.current : navStartTimeRef.current)
      );
      const distanceM = Math.max(0, st.totalDistance - runStartDistRef.current);
      const result: NavBenchmarkEntry['result'] = collidedDuringNav
        ? 'collision'
        : 'reached';

      setBenchmarks((prev) => [
        {
          id: prev.length + 1,
          goalX: target.x,
          goalY: target.y,
          result,
          durationSec: duration,
        },
        ...prev,
      ]);

      setRunActive(false);
      setRunResult({ timeSec: duration, distanceM, collided: collidedDuringNav });
      if (!collidedDuringNav) {
        setBestTimes((prev) => {
          const cur = prev[worldId];
          if (cur === undefined || duration < cur) {
            return { ...prev, [worldId]: duration };
          }
          return prev;
        });
      }

      setNavMessage(
        collidedDuringNav
          ? `Finished in ${duration.toFixed(1)}s (with contact)`
          : `Finished cleanly in ${duration.toFixed(1)}s!`
      );
      setNavGoal(null);
      setNavPath([]);
    },
    [navGoal, finishPoint, runActive, worldId, world, dynamicObstacles, navConfig.inflationRadius]
  );

  const handleNavBlocked = useCallback(() => {
    if (!navGoal) return;
    const st = robotStateRef.current;
    const planningObs: CylinderObstacle[] =
      world.id === 'follow_room'
        ? [
            ...dynamicObstacles,
            {
              id: 'character',
              x: characterStateRef.current.x,
              y: characterStateRef.current.y,
              z: 0.75,
              radius: CHARACTER_RADIUS,
              length: 1.5,
              dynamic: true,
            },
          ]
        : dynamicObstacles;
    const replanned = planGlobalPath(
      st.x,
      st.y,
      navGoal.x,
      navGoal.y,
      world,
      planningObs,
      navConfig.inflationRadius
    );
    if (replanned) {
      setNavPath(replanned);
      setNavMessage('Obstacle detected — replanned global path');
      return;
    }

    if (exploringRef.current) {
      const frontiers = occupancyGridRef.current.detectFrontiers(st.x, st.y);
      const alt = pickBestReachableFrontier(
        st.x,
        st.y,
        frontiers,
        world,
        planningObs,
        navConfig.inflationRadius
      );
      if (alt) {
        setNavGoal(alt.target);
        setNavPath(alt.path);
        setNavMessage('Frontier blocked — switching to next reachable area');
        return;
      }
      const pct = (occupancyGridRef.current.exploredRatio() * 100).toFixed(0);
      setExploring(false);
      setRunActive(false);
      setNavGoal(null);
      setNavPath([]);
      setNavMessage(`Field scan stopped — ${pct}% mapped`);
      return;
    }

    setNavMessage('Path blocked — waiting or clear obstacle');
  }, [navGoal, world, dynamicObstacles, navConfig.inflationRadius]);

  const handleDropObstacleAhead = useCallback(() => {
    const st = robotStateRef.current;
    const dist = 0.85;
    const ox = st.x + Math.cos(st.yaw) * dist;
    const oy = st.y + Math.sin(st.yaw) * dist;
    const newObs: CylinderObstacle = {
      id: `dyn_${Date.now()}`,
      x: ox,
      y: oy,
      z: 0.25,
      radius: 0.22,
      length: 0.5,
      color: 0xe11d48,
      dynamic: true,
    };
    setDynamicObstacles((prev) => {
      const next = [...prev, newObs];
      if (navGoal) {
        const replanned = planGlobalPath(
          st.x,
          st.y,
          navGoal.x,
          navGoal.y,
          world,
          next,
          navConfig.inflationRadius
        );
        if (replanned) {
          setNavPath(replanned);
          setNavMessage('Dynamic obstacle dropped — replanned around it');
        } else {
          setNavMessage('Dynamic obstacle blocks goal corridor');
        }
      }
      return next;
    });
  }, [navGoal, world, navConfig.inflationRadius]);

  const handleClearMap = useCallback(() => {
    occupancyGridRef.current.reset();
    occupancyGridRef.current.integrateScan(robotStateRef.current);
    setScanTick((t) => t + 1);
  }, []);

  const handleExportMap = useCallback(async () => {
    const pngBlob = await occupancyGridRef.current.exportMapPngBlob();
    const yaml = occupancyGridRef.current.exportMapYaml('atlas_map.png');
    if (pngBlob) {
      const u1 = URL.createObjectURL(pngBlob);
      const a1 = document.createElement('a');
      a1.href = u1;
      a1.download = 'atlas_map.png';
      a1.click();
      URL.revokeObjectURL(u1);
    }
    const yBlob = new Blob([yaml], { type: 'text/yaml' });
    const u2 = URL.createObjectURL(yBlob);
    const a2 = document.createElement('a');
    a2.href = u2;
    a2.download = 'atlas_map.yaml';
    a2.click();
    URL.revokeObjectURL(u2);
    setExportStatus('Exported atlas_map.png + atlas_map.yaml');
    window.setTimeout(() => setExportStatus(null), 2600);
  }, []);

  const handleDownloadZip = useCallback(async () => {
    const pngBlob = await occupancyGridRef.current.exportMapPngBlob();
    const yaml = occupancyGridRef.current.exportMapYaml('atlas_map.png');
    await downloadBundleZip(bundleFiles, pngBlob, yaml);
    setExportStatus('Downloaded atlas_pi5_ros2_bundle.zip');
    window.setTimeout(() => setExportStatus(null), 3000);
  }, [bundleFiles]);

  const handleCopyFile = useCallback(async () => {
    await navigator.clipboard.writeText(selectedFile.content);
    setCopiedPath(selectedFile.path);
    window.setTimeout(() => setCopiedPath(null), 1600);
  }, [selectedFile]);

  // Keyboard controls matching atlas_teleop.py (i , j l) + Arrow/WASD + Space stop + H hide dock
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
      if (!navGoal) setCmdVel(0, 0, null);
    };

    window.addEventListener('keydown', onKeyDown);
    window.addEventListener('keyup', onKeyUp);
    window.addEventListener('blur', onBlur);
    return () => {
      window.removeEventListener('keydown', onKeyDown);
      window.removeEventListener('keyup', onKeyUp);
      window.removeEventListener('blur', onBlur);
    };
  }, [applyHeldKeys, clearPulseTimer, handleStop, navGoal, setCmdVel]);

  const onScanUpdate = useCallback(() => {
    setScanTick((t) => t + 1);
  }, []);

  const viewportOptions: ViewportOptions = {
    world,
    startPoint,
    finishPoint,
    runActive,
    exploring,
    followMode,
    followDistance,
    scanRateHz,
    dynamicObstacles,
    navPath,
    navGoal,
    navConfig,
    pidConfig,
    watchdogTest,
    paused,
    showLidarRays,
    showLidarPoints,
    showTfFrames,
    showOdomTrail,
    cameraMode,
    resetToken,
  };

  const holdStart = (action: string, vx: number, wz: number) => () => {
    cancelNav();
    setWatchdogTest(false);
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

  const reachedCount = benchmarks.filter((b) => b.result === 'reached').length;

  return (
    <div className="relative w-full h-full overflow-hidden bg-slate-950">
      <AtlasViewport
        robotStateRef={robotStateRef}
        characterStateRef={characterStateRef}
        occupancyGridRef={occupancyGridRef}
        options={viewportOptions}
        onTelemetry={setTelemetry}
        onScanUpdate={onScanUpdate}
        onGoalReached={handleGoalReached}
        onNavBlocked={handleNavBlocked}
        onFloorClick={handleFloorClick}
        onFollowTelemetry={setFollowInfo}
      />

      {/* Top-Left Title + World Selector */}
      <div className="pointer-events-auto fixed top-4 left-4 z-20 flex flex-wrap items-center gap-3 rounded-xl border border-slate-700/80 bg-slate-900/92 px-3.5 py-2 shadow-lg">
        <div className="flex flex-col">
          <div className="flex items-center gap-2">
            <span className="h-2.5 w-2.5 rounded-sm bg-blue-500" />
            <h1 className="text-sm font-semibold tracking-tight text-slate-100">
              ATLAS Software Suite
            </h1>
            <select
              aria-label="Select world"
              value={worldId}
              onChange={(e) => handleSwitchWorld(e.target.value as WorldId)}
              className="rounded border border-slate-700 bg-slate-800 px-1.5 py-0.5 text-[11px] font-medium text-slate-200 cursor-pointer"
            >
              {WORLD_LIST.map((w) => (
                <option key={w.id} value={w.id}>
                  {w.name}
                </option>
              ))}
            </select>
          </div>
          <div className="mt-0.5 flex items-center gap-3 text-[11px] text-slate-400 font-mono-num">
            <span>t={telemetry.simTime.toFixed(1)}s</span>
            <span>
              x={telemetry.x.toFixed(2)} y={telemetry.y.toFixed(2)} m
            </span>
            <span>yaw={radToDeg(telemetry.yaw).toFixed(0)}°</span>
            {telemetry.watchdogTripped && (
              <span className="text-rose-400 font-semibold">WATCHDOG</span>
            )}
            {telemetry.colliding && (
              <span className="text-amber-400 font-semibold">CONTACT</span>
            )}
          </div>
        </div>
      </div>

      {/* Top-Right Start -> Finish / Follow Character Mission Bar */}
      <div className="pointer-events-auto fixed top-4 right-4 z-20 flex flex-col gap-2 rounded-xl border border-slate-700/80 bg-slate-900/92 px-3.5 py-2.5 shadow-lg min-w-[275px]">
        <div className="flex items-center justify-between gap-2">
          <div className="flex items-center gap-1.5 text-xs font-semibold text-slate-100">
            {followMode ? (
              <UserRound className="h-3.5 w-3.5 text-violet-400" />
            ) : exploring ? (
              <Radar className="h-3.5 w-3.5 text-cyan-400" />
            ) : (
              <Flag className="h-3.5 w-3.5 text-amber-400" />
            )}
            <span>
              {followMode
                ? 'Follow Character'
                : exploring
                  ? 'Field Exploration'
                  : 'Start → Finish'}
            </span>
          </div>
          {followMode ? (
            <span className="text-[10px] font-mono-num text-violet-300 capitalize">
              {followInfo.status} · {followInfo.distance.toFixed(2)}m
            </span>
          ) : exploring ? (
            <span className="text-[10px] font-mono-num text-cyan-300">
              {(occupancyGridRef.current.exploredRatio() * 100).toFixed(0)}% mapped
            </span>
          ) : (
            bestTimes[worldId] !== undefined && (
              <span className="flex items-center gap-1 text-[10px] font-mono-num text-amber-300">
                <Trophy className="h-3 w-3" />
                {bestTimes[worldId]!.toFixed(1)}s
              </span>
            )
          )}
        </div>

        {followMode ? (
          <div className="flex flex-col gap-2">
            <div className="flex items-center gap-1">
              {(
                [
                  { id: 'patrol', label: 'Patrol' },
                  { id: 'figure8', label: 'Fig-8' },
                  { id: 'circle', label: 'Circle' },
                  { id: 'click', label: 'Click' },
                  { id: 'idle', label: 'Hold' },
                ] as const
              ).map((p) => (
                <button
                  key={p.id}
                  type="button"
                  onClick={() => handleSetCharPattern(p.id)}
                  className={`flex-1 rounded py-1 text-[10px] font-medium cursor-pointer ${
                    charPattern === p.id
                      ? 'bg-violet-600 text-white'
                      : 'border border-slate-700 bg-slate-800 text-slate-300 hover:bg-slate-700'
                  }`}
                >
                  {p.label}
                </button>
              ))}
            </div>

            <div className="grid grid-cols-2 gap-2 text-[10px] text-slate-300">
              <label className="flex flex-col gap-0.5">
                <div className="flex justify-between">
                  <span>Follow Dist</span>
                  <span className="font-mono-num text-violet-300">
                    {followDistance.toFixed(2)}m
                  </span>
                </div>
                <input
                  type="range"
                  min={0.6}
                  max={1.8}
                  step={0.05}
                  value={followDistance}
                  onChange={(e) => setFollowDistance(parseFloat(e.target.value))}
                  className="accent-violet-500 cursor-pointer"
                />
              </label>
              <label className="flex flex-col gap-0.5">
                <div className="flex justify-between">
                  <span>Walk Speed</span>
                  <span className="font-mono-num text-violet-300">
                    {charSpeed.toFixed(2)} m/s
                  </span>
                </div>
                <input
                  type="range"
                  min={0.1}
                  max={0.32}
                  step={0.02}
                  value={charSpeed}
                  onChange={(e) => handleSetCharSpeed(parseFloat(e.target.value))}
                  className="accent-violet-500 cursor-pointer"
                />
              </label>
            </div>

            <div className="flex items-center justify-between gap-2">
              <span className="text-[10px] text-slate-400">
                Click floor to move character
              </span>
              <button
                type="button"
                onClick={handleStop}
                className="rounded-lg border border-rose-700 bg-rose-950/80 px-2.5 py-1 text-xs font-medium text-rose-300 hover:bg-rose-900 cursor-pointer"
              >
                Stop
              </button>
            </div>
          </div>
        ) : (
          <div className="flex items-center gap-1.5">
            {!runActive ? (
              <>
                <button
                  type="button"
                  onClick={() => startCourseRun(true)}
                  className="flex items-center justify-center gap-1 rounded-lg bg-emerald-600 px-2.5 py-1.5 text-xs font-semibold text-white hover:bg-emerald-500 cursor-pointer"
                >
                  <Play className="h-3 w-3 fill-current" />
                  Auto
                </button>
                <button
                  type="button"
                  onClick={startExploreField}
                  className="flex items-center justify-center gap-1 rounded-lg bg-cyan-700 px-2.5 py-1.5 text-xs font-semibold text-white hover:bg-cyan-600 cursor-pointer"
                >
                  <Radar className="h-3 w-3" />
                  Explore
                </button>
                <button
                  type="button"
                  onClick={startFollowMode}
                  className="flex items-center justify-center gap-1 rounded-lg bg-violet-600 px-2.5 py-1.5 text-xs font-semibold text-white hover:bg-violet-500 cursor-pointer"
                >
                  <UserRound className="h-3 w-3" />
                  Follow
                </button>
                <button
                  type="button"
                  onClick={() => startCourseRun(false)}
                  className="rounded-lg border border-slate-700 bg-slate-800 px-2 py-1.5 text-xs font-medium text-slate-200 hover:bg-slate-700 cursor-pointer"
                >
                  Manual
                </button>
              </>
            ) : (
              <>
                <div className="flex-1 flex items-center gap-2 rounded-lg border border-slate-700 bg-slate-950/90 px-2.5 py-1 text-[11px] font-mono-num text-emerald-300">
                  <span>
                    {Math.max(0, telemetry.simTime - runStartTimeRef.current).toFixed(1)}s
                  </span>
                  <span className="text-slate-500">·</span>
                  <span className="text-sky-300">
                    {Math.max(0, telemetry.totalDistance - runStartDistRef.current).toFixed(2)}m
                  </span>
                  <span className="text-slate-500">·</span>
                  <span className="text-cyan-300">
                    {(occupancyGridRef.current.exploredRatio() * 100).toFixed(0)}%
                  </span>
                </div>
                <button
                  type="button"
                  onClick={handleStop}
                  className="rounded-lg border border-rose-700 bg-rose-950/80 px-2.5 py-1 text-xs font-medium text-rose-300 hover:bg-rose-900 cursor-pointer"
                >
                  Stop
                </button>
              </>
            )}
          </div>
        )}

        {runResult && !runActive && !followMode && (
          <div
            className={`flex items-center justify-between gap-2 rounded-lg border px-2.5 py-1.5 text-[11px] font-mono-num ${
              runResult.collided
                ? 'border-amber-600/70 bg-amber-950/50 text-amber-200'
                : 'border-emerald-600/70 bg-emerald-950/50 text-emerald-200'
            }`}
          >
            <span className="font-semibold font-sans">
              {runResult.collided ? 'Finished (Contact)' : 'Clean Finish!'}
            </span>
            <span>
              {runResult.timeSec.toFixed(1)}s · {runResult.distanceM.toFixed(2)}m
            </span>
          </div>
        )}
      </div>

      {/* Collapsible Unified Bottom Control Dock */}
      <div className="pointer-events-none fixed bottom-4 left-1/2 z-20 flex w-[min(960px,96vw)] -translate-x-1/2 flex-col items-center">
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
          <div className="pointer-events-auto w-full rounded-2xl border border-slate-700/80 bg-slate-900/94 shadow-2xl overflow-hidden">
            {/* Tab Bar */}
            <div className="flex flex-wrap items-center justify-between gap-2 border-b border-slate-800 px-3 py-2">
              <div className="flex flex-wrap items-center gap-1">
                {(
                  [
                    { id: 'teleop', label: 'Teleop', icon: Compass },
                    { id: 'nav', label: 'SLAM & Nav2', icon: Radar },
                    { id: 'pid', label: 'ESP32 PID', icon: Cpu },
                    { id: 'topics', label: 'Topics', icon: Radio },
                    { id: 'bundle', label: 'Pi 5 Bundle', icon: Package },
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

            {/* Content Panels */}
            <div className="px-4 py-3 max-h-[290px] overflow-y-auto">
              {/* TAB 1: TELEOP */}
              {activeTab === 'teleop' && (
                <div className="flex flex-wrap items-center justify-between gap-4">
                  <div className="flex items-center gap-3">
                    <div className="grid grid-cols-3 gap-1.5">
                      <div />
                      <button
                        type="button"
                        onPointerDown={holdStart('fwd', linearSpeed, 0)}
                        onPointerUp={holdEnd('fwd')}
                        onPointerLeave={holdEnd('fwd')}
                        onClick={() => triggerPulse(linearSpeed, 0, 'fwd')}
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
                      <div className="font-semibold text-slate-200">
                        /cmd_vel (keys: i , j l)
                      </div>
                      <div className="font-mono-num text-slate-300">
                        lin.x: {telemetry.vx.toFixed(2)} m/s · ang.z: {telemetry.wz.toFixed(2)} rad/s
                      </div>
                      <div className="text-[10px] text-slate-500">
                        Arrows or WASD drive · Space stops · H toggles dock
                      </div>
                    </div>
                  </div>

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
                        max={0.5}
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
                        max={1.4}
                        step={0.1}
                        value={angularSpeed}
                        onChange={(e) => setAngularSpeed(parseFloat(e.target.value))}
                        className="accent-blue-500 cursor-pointer"
                      />
                    </label>
                  </div>

                  <div className="flex flex-col gap-2">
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
                    <div className="flex flex-wrap items-center gap-1.5">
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

              {/* TAB 2: SLAM & NAV2 */}
              {activeTab === 'nav' && (
                <div className="flex flex-wrap items-start gap-4">
                  <div className="w-[172px] shrink-0 flex flex-col gap-1.5">
                    <LidarRadar
                      robotStateRef={robotStateRef}
                      occupancyGridRef={occupancyGridRef}
                      world={world}
                      startPoint={startPoint}
                      finishPoint={finishPoint}
                      dynamicObstacles={dynamicObstacles}
                      navPath={navPath}
                      navGoal={navGoal}
                      mode={radarMode}
                      scanTick={scanTick}
                      characterPos={
                        worldId === 'follow_room' || followMode
                          ? {
                              x: characterStateRef.current.x,
                              y: characterStateRef.current.y,
                            }
                          : null
                      }
                      followActive={followMode}
                      onSelectGoal={handleMapClick}
                    />
                    <div className="flex gap-1">
                      {(
                        [
                          { id: 'scan', label: 'Scan' },
                          { id: 'slam', label: 'SLAM' },
                          { id: 'nav2', label: 'Nav2' },
                        ] as const
                      ).map((m) => (
                        <button
                          key={m.id}
                          type="button"
                          onClick={() => setRadarMode(m.id)}
                          className={`flex-1 rounded py-1 text-[10px] font-medium cursor-pointer ${
                            radarMode === m.id
                              ? 'bg-blue-600 text-white'
                              : 'bg-slate-800 text-slate-300 hover:bg-slate-700'
                          }`}
                        >
                          {m.label}
                        </button>
                      ))}
                    </div>
                    <div className="flex gap-1">
                      <button
                        type="button"
                        onClick={() => setMapClickMode('start')}
                        className={`flex-1 rounded border py-0.5 text-[10px] font-medium cursor-pointer ${
                          mapClickMode === 'start'
                            ? 'border-emerald-500 bg-emerald-950/80 text-emerald-300'
                            : 'border-slate-700 bg-slate-800 text-slate-400'
                        }`}
                      >
                        Set Start (S)
                      </button>
                      <button
                        type="button"
                        onClick={() => setMapClickMode('finish')}
                        className={`flex-1 rounded border py-0.5 text-[10px] font-medium cursor-pointer ${
                          mapClickMode === 'finish'
                            ? 'border-amber-500 bg-amber-950/80 text-amber-300'
                            : 'border-slate-700 bg-slate-800 text-slate-400'
                        }`}
                      >
                        Set Finish (F)
                      </button>
                    </div>
                  </div>

                  <div className="flex-1 min-w-[260px] flex flex-col gap-2.5">
                    <div className="flex flex-wrap items-center justify-between gap-2">
                      <span className="text-xs font-medium text-sky-300">
                        {navMessage}
                      </span>
                      <span className="text-[11px] font-mono-num text-slate-400">
                        Benchmark: {reachedCount}/{benchmarks.length} (goal: 20)
                      </span>
                    </div>

                    <div className="flex flex-wrap items-center gap-1.5">
                      {world.sampleGoals.map((g) => (
                        <button
                          key={g.label}
                          type="button"
                          onClick={() => sendNavGoal({ x: g.x, y: g.y })}
                          className="flex items-center gap-1 rounded-md border border-slate-700 bg-slate-800 px-2 py-1 text-[11px] text-slate-200 hover:bg-slate-700 cursor-pointer"
                        >
                          <MapPin className="h-3 w-3 text-amber-400" />
                          {g.label}
                        </button>
                      ))}
                      {navGoal && (
                        <button
                          type="button"
                          onClick={cancelNav}
                          className="rounded-md border border-rose-700 bg-rose-950/70 px-2 py-1 text-[11px] text-rose-300 hover:bg-rose-900 cursor-pointer"
                        >
                          Cancel Goal
                        </button>
                      )}
                    </div>

                    <div className="flex flex-wrap items-center gap-1.5">
                      <button
                        type="button"
                        onClick={handleDropObstacleAhead}
                        className="flex items-center gap-1 rounded-md border border-rose-700/70 bg-rose-950/60 px-2.5 py-1 text-[11px] text-rose-200 hover:bg-rose-900/70 cursor-pointer"
                      >
                        <Plus className="h-3 w-3" />
                        Drop Obstacle Ahead
                      </button>
                      {dynamicObstacles.length > 0 && (
                        <button
                          type="button"
                          onClick={() => setDynamicObstacles([])}
                          className="flex items-center gap-1 rounded-md border border-slate-700 bg-slate-800 px-2.5 py-1 text-[11px] text-slate-300 hover:bg-slate-700 cursor-pointer"
                        >
                          <Trash2 className="h-3 w-3" />
                          Clear ({dynamicObstacles.length})
                        </button>
                      )}
                      <button
                        type="button"
                        onClick={handleClearMap}
                        className="rounded-md border border-slate-700 bg-slate-800 px-2.5 py-1 text-[11px] text-slate-300 hover:bg-slate-700 cursor-pointer"
                      >
                        Reset Map
                      </button>
                      <button
                        type="button"
                        onClick={handleExportMap}
                        className="flex items-center gap-1 rounded-md border border-emerald-700/70 bg-emerald-950/60 px-2.5 py-1 text-[11px] text-emerald-300 hover:bg-emerald-900/70 cursor-pointer"
                      >
                        <Download className="h-3 w-3" />
                        Export Map PNG + YAML
                      </button>
                    </div>

                    <div className="grid grid-cols-2 sm:grid-cols-4 gap-2 pt-0.5 text-[11px]">
                      <label className="flex flex-col gap-0.5 text-slate-300">
                        <div className="flex justify-between">
                          <span>Nav2 Speed</span>
                          <span className="font-mono-num text-sky-300">
                            {navConfig.maxLinearSpeed.toFixed(2)} m/s
                          </span>
                        </div>
                        <input
                          type="range"
                          min={0.1}
                          max={0.45}
                          step={0.05}
                          value={navConfig.maxLinearSpeed}
                          onChange={(e) =>
                            setNavConfig((c) => ({
                              ...c,
                              maxLinearSpeed: parseFloat(e.target.value),
                            }))
                          }
                          className="accent-blue-500 cursor-pointer"
                        />
                      </label>
                      <label className="flex flex-col gap-0.5 text-slate-300">
                        <div className="flex justify-between">
                          <span>Inflation</span>
                          <span className="font-mono-num text-sky-300">
                            {navConfig.inflationRadius.toFixed(2)} m
                          </span>
                        </div>
                        <input
                          type="range"
                          min={0.16}
                          max={0.45}
                          step={0.02}
                          value={navConfig.inflationRadius}
                          onChange={(e) =>
                            setNavConfig((c) => ({
                              ...c,
                              inflationRadius: parseFloat(e.target.value),
                            }))
                          }
                          className="accent-blue-500 cursor-pointer"
                        />
                      </label>
                      <div className="flex flex-col gap-1">
                        <span className="text-[10px] text-slate-400">Scan Rate</span>
                        <div className="flex gap-1">
                          {([10, 20, 30] as const).map((hz) => (
                            <button
                              key={hz}
                              type="button"
                              onClick={() => setScanRateHz(hz)}
                              className={`flex-1 rounded py-1 text-[10px] font-mono-num font-medium cursor-pointer ${
                                scanRateHz === hz
                                  ? 'bg-cyan-600 text-white'
                                  : 'border border-slate-700 bg-slate-800 text-slate-300 hover:bg-slate-700'
                              }`}
                            >
                              {hz}Hz
                            </button>
                          ))}
                        </div>
                      </div>
                      <div className="rounded-lg border border-slate-800 bg-slate-950/80 px-2.5 py-1 font-mono-num text-slate-300">
                        <div className="text-[10px] text-slate-500">Coverage · Latency</div>
                        <div className="flex items-center justify-between gap-1 text-[11px]">
                          <span className="text-cyan-300">
                            {(occupancyGridRef.current.exploredRatio() * 100).toFixed(0)}%
                          </span>
                          <span className="text-slate-500">·</span>
                          <span className="text-amber-300">
                            {occupancyGridRef.current.frontiers.length}F
                          </span>
                          <span className="text-slate-500">·</span>
                          <span className="text-emerald-300">
                            {telemetry.lastScanMs.toFixed(2)}ms
                          </span>
                        </div>
                      </div>
                    </div>

                    <div className="flex flex-wrap items-center justify-between gap-2 rounded-lg border border-slate-800 bg-slate-950/70 px-2.5 py-1 text-[10px] font-mono-num text-slate-400">
                      <span>Sectors (m):</span>
                      <div className="flex flex-wrap items-center gap-2.5">
                        <span>FL <strong className="text-slate-200">{Number.isFinite(telemetry.sectors.frontLeft) ? telemetry.sectors.frontLeft.toFixed(2) : '∞'}</strong></span>
                        <span>F <strong className={telemetry.sectors.front < 0.45 ? 'text-rose-400' : 'text-emerald-300'}>{Number.isFinite(telemetry.sectors.front) ? telemetry.sectors.front.toFixed(2) : '∞'}</strong></span>
                        <span>FR <strong className="text-slate-200">{Number.isFinite(telemetry.sectors.frontRight) ? telemetry.sectors.frontRight.toFixed(2) : '∞'}</strong></span>
                        <span>L <strong className="text-slate-200">{Number.isFinite(telemetry.sectors.left) ? telemetry.sectors.left.toFixed(2) : '∞'}</strong></span>
                        <span>R <strong className="text-slate-200">{Number.isFinite(telemetry.sectors.right) ? telemetry.sectors.right.toFixed(2) : '∞'}</strong></span>
                        <span>Rear <strong className="text-slate-200">{Number.isFinite(telemetry.sectors.rear) ? telemetry.sectors.rear.toFixed(2) : '∞'}</strong></span>
                      </div>
                    </div>
                  </div>
                </div>
              )}

              {/* TAB 3: ESP32 PID */}
              {activeTab === 'pid' && (
                <div className="grid grid-cols-1 md:grid-cols-12 gap-4 items-center">
                  <div className="md:col-span-5 flex flex-col gap-2">
                    <PidChart history={telemetry.pidHistory} />
                    <div className="flex flex-wrap items-center justify-between gap-2 text-[11px] font-mono-num">
                      <span className="text-sky-300">L PWM: {telemetry.leftPwm}</span>
                      <span className="text-emerald-300">R PWM: {telemetry.rightPwm}</span>
                      <span className="text-slate-400">
                        Ticks: {telemetry.leftTicks} / {telemetry.rightTicks}
                      </span>
                    </div>
                  </div>

                  <div className="md:col-span-7 flex flex-col gap-2.5">
                    <div className="grid grid-cols-2 sm:grid-cols-3 gap-2.5 text-[11px]">
                      {(
                        [
                          { key: 'kp', label: 'Kp', min: 0.2, max: 6, step: 0.1 },
                          { key: 'ki', label: 'Ki', min: 0, max: 8, step: 0.1 },
                          { key: 'kd', label: 'Kd', min: 0, max: 0.5, step: 0.02 },
                          { key: 'gearRatio', label: 'Gear Ratio', min: 10, max: 100, step: 5 },
                          { key: 'encoderPpr', label: 'Encoder PPR', min: 7, max: 32, step: 1 },
                          { key: 'watchdogMs', label: 'Watchdog (ms)', min: 200, max: 1500, step: 50 },
                        ] as const
                      ).map((field) => (
                        <label key={field.key} className="flex flex-col gap-0.5 text-slate-300">
                          <div className="flex justify-between">
                            <span>{field.label}</span>
                            <span className="font-mono-num text-sky-300">
                              {pidConfig[field.key]}
                            </span>
                          </div>
                          <input
                            type="range"
                            min={field.min}
                            max={field.max}
                            step={field.step}
                            value={pidConfig[field.key]}
                            onChange={(e) =>
                              setPidConfig((prev) => ({
                                ...prev,
                                [field.key]: parseFloat(e.target.value),
                              }))
                            }
                            className="accent-blue-500 cursor-pointer"
                          />
                        </label>
                      ))}
                    </div>

                    <div className="flex flex-wrap items-center gap-2">
                      <button
                        type="button"
                        onClick={() => triggerPulse(0.25, 0, 'fwd', 1200)}
                        className="rounded-md bg-blue-600 px-3 py-1 text-xs font-medium text-white hover:bg-blue-500 cursor-pointer"
                      >
                        Run Step Test (0.25 m/s)
                      </button>
                      <button
                        type="button"
                        onClick={() => setWatchdogTest((w) => !w)}
                        className={`flex items-center gap-1 rounded-md border px-3 py-1 text-xs font-medium cursor-pointer ${
                          watchdogTest
                            ? 'border-rose-500 bg-rose-700 text-white'
                            : 'border-rose-700/70 bg-rose-950/60 text-rose-300 hover:bg-rose-900/70'
                        }`}
                      >
                        <ShieldAlert className="h-3.5 w-3.5" />
                        {watchdogTest ? 'Watchdog Tripped (Resume)' : 'Kill /cmd_vel (Test Watchdog)'}
                      </button>
                      <span className="text-[11px] text-slate-400">
                        {pidConfig.encoderPpr * pidConfig.gearRatio * 4} ticks/wheel rev
                      </span>
                    </div>
                  </div>
                </div>
              )}

              {/* TAB 4: TOPICS */}
              {activeTab === 'topics' && (
                <div className="grid grid-cols-1 sm:grid-cols-2 lg:grid-cols-4 gap-2">
                  {BRIDGE_TOPICS.map((item) => {
                    let liveValue = '';
                    if (item.topic === '/clock') liveValue = `sec=${telemetry.simTime.toFixed(2)}`;
                    else if (item.topic === '/cmd_vel')
                      liveValue = `v=${telemetry.cmdVx.toFixed(2)} w=${telemetry.cmdWz.toFixed(2)}`;
                    else if (item.topic === '/odom')
                      liveValue = `(${telemetry.x.toFixed(2)}, ${telemetry.y.toFixed(2)}, ${radToDeg(telemetry.yaw).toFixed(0)}°)`;
                    else if (item.topic === '/imu')
                      liveValue = `gz=${telemetry.imuAngVelZ.toFixed(2)} ax=${telemetry.imuAccelX.toFixed(2)}`;
                    else if (item.topic === '/tf') liveValue = 'map→odom→base_link→laser';
                    else if (item.topic === '/joint_states')
                      liveValue = `L=${telemetry.leftWheelAngle.toFixed(1)} R=${telemetry.rightWheelAngle.toFixed(1)}`;
                    else if (item.topic === '/scan')
                      liveValue = `${telemetry.validRays}/${LIDAR_SPEC.samples} pts, min=${telemetry.minRange.toFixed(2)}m`;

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

              {/* TAB 5: RASPBERRY PI 5 ROS 2 BUNDLE */}
              {activeTab === 'bundle' && (
                <div className="flex flex-col gap-2.5">
                  <div className="flex flex-wrap items-center justify-between gap-2">
                    <div className="text-xs text-slate-300">
                      Complete Ubuntu 24.04 / ROS 2 Jazzy workspace + ESP32 Arduino sketch synced with your live PID &amp; Nav2 settings.
                    </div>
                    <div className="flex items-center gap-2">
                      {exportStatus && (
                        <span className="text-[11px] text-emerald-400">
                          {exportStatus}
                        </span>
                      )}
                      <button
                        type="button"
                        onClick={handleDownloadZip}
                        className="flex items-center gap-1.5 rounded-lg bg-emerald-600 px-3 py-1.5 text-xs font-semibold text-white hover:bg-emerald-500 cursor-pointer"
                      >
                        <Download className="h-3.5 w-3.5" />
                        Download Pi 5 Bundle (.zip)
                      </button>
                    </div>
                  </div>

                  <div className="grid grid-cols-1 md:grid-cols-12 gap-2.5">
                    <div className="md:col-span-5 max-h-[195px] overflow-y-auto rounded-lg border border-slate-800 bg-slate-950/90 p-1.5 flex flex-col gap-0.5">
                      {bundleFiles.map((f) => (
                        <button
                          key={f.path}
                          type="button"
                          onClick={() => setSelectedFilePath(f.path)}
                          className={`text-left rounded px-2 py-1 text-[11px] font-mono-num truncate cursor-pointer ${
                            f.path === selectedFile.path
                              ? 'bg-blue-600 text-white'
                              : 'text-slate-300 hover:bg-slate-800'
                          }`}
                        >
                          {f.path}
                        </button>
                      ))}
                    </div>

                    <div className="md:col-span-7 flex flex-col rounded-lg border border-slate-800 bg-slate-950/90 overflow-hidden">
                      <div className="flex items-center justify-between border-b border-slate-800 px-2.5 py-1.5">
                        <span className="text-[10px] text-slate-400 truncate">
                          {selectedFile.description}
                        </span>
                        <button
                          type="button"
                          onClick={handleCopyFile}
                          className="flex items-center gap-1 rounded bg-slate-800 px-2 py-0.5 text-[10px] text-slate-200 hover:bg-slate-700 cursor-pointer shrink-0"
                        >
                          {copiedPath === selectedFile.path ? (
                            <>
                              <Check className="h-3 w-3 text-emerald-400" />
                              Copied
                            </>
                          ) : (
                            <>
                              <Copy className="h-3 w-3" />
                              Copy
                            </>
                          )}
                        </button>
                      </div>
                      <pre className="max-h-[160px] overflow-auto p-2.5 text-[10px] leading-relaxed text-slate-200 font-mono-num">
                        {selectedFile.content || '# empty resource marker file'}
                      </pre>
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
