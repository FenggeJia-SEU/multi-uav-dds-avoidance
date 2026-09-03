import { useCallback, useEffect, useMemo, useRef, useState } from "react";
import type { StreamState, VisualizationSnapshot } from "../types";
import {
  DEMO_CYCLE_TICKS,
  demoCycleProgress,
  makeDemoSnapshot,
  type DemoPlannerId,
  type DemoScenarioId,
} from "./demoScenario";
import {
  appendSnapshot,
  parseSnapshot,
} from "./snapshot";

const DEFAULT_WS_URL = "ws://127.0.0.1:8765/ws";
const RECONNECT_DELAY_MS = 3000;
const FALLBACK_DELAY_MS = 1200;

export interface VisualizationStream {
  snapshot: VisualizationSnapshot;
  frames: VisualizationSnapshot[];
  cursor: number;
  paused: boolean;
  streamState: StreamState;
  gatewayUrl: string;
  invalidFrameCount: number;
  demoScenario: DemoScenarioId;
  demoPlanner: DemoPlannerId;
  demoProgress: number;
  setDemoScenario: (scenario: DemoScenarioId) => void;
  setDemoPlanner: (planner: DemoPlannerId) => void;
  restartDemo: () => void;
  togglePaused: () => void;
  seek: (index: number) => void;
  jumpToLatest: () => void;
}

export function useVisualizationStream(): VisualizationStream {
  const gatewayUrl =
    import.meta.env.VITE_GATEWAY_WS_URL?.trim() || DEFAULT_WS_URL;
  const [demoScenario, setDemoScenario] =
    useState<DemoScenarioId>("HEAD_ON");
  const [demoPlanner, setDemoPlanner] =
    useState<DemoPlannerId>("ORCA");
  const [demoRevision, setDemoRevision] = useState(0);
  const initial = useMemo(
    () => makeDemoSnapshot(0, Date.now(), "HEAD_ON", "ORCA"),
    [],
  );
  const [frames, setFrames] = useState<VisualizationSnapshot[]>([initial]);
  const [cursor, setCursor] = useState(0);
  const [paused, setPaused] = useState(false);
  const [streamState, setStreamState] =
    useState<StreamState>("CONNECTING");
  const [invalidFrameCount, setInvalidFrameCount] = useState(0);
  const [demoProgress, setDemoProgress] = useState(0);
  const pausedRef = useRef(paused);
  const demoTickRef = useRef(1);
  const modeRef = useRef(initial.data_mode);

  useEffect(() => {
    pausedRef.current = paused;
  }, [paused]);

  const publish = useCallback((
    snapshot: VisualizationSnapshot,
    resetHistory = false,
  ) => {
    setFrames((previous) => {
      const next =
        !resetHistory && modeRef.current === snapshot.data_mode
          ? appendSnapshot(previous, snapshot)
          : [snapshot];
      modeRef.current = snapshot.data_mode;
      if (!pausedRef.current) setCursor(next.length - 1);
      return next;
    });
  }, []);

  useEffect(() => {
    const snapshot = makeDemoSnapshot(
      0,
      Date.now(),
      demoScenario,
      demoPlanner,
    );
    demoTickRef.current = 1;
    modeRef.current = "DEMO";
    setFrames([snapshot]);
    setCursor(0);
    setPaused(false);
    setDemoProgress(0);
  }, [demoPlanner, demoRevision, demoScenario]);

  useEffect(() => {
    let disposed = false;
    let socket: WebSocket | null = null;
    let fallbackTimer: number | null = null;
    let demoTimer: number | null = null;
    let reconnectTimer: number | null = null;

    const stopDemo = () => {
      if (demoTimer !== null) window.clearInterval(demoTimer);
      demoTimer = null;
    };

    const emitDemo = () => {
      const tick = demoTickRef.current;
      const cycleTick = tick % DEMO_CYCLE_TICKS;
      const resetHistory = tick > 0 && cycleTick === 0;
      publish(
        makeDemoSnapshot(
          tick,
          Date.now(),
          demoScenario,
          demoPlanner,
        ),
        resetHistory,
      );
      setDemoProgress(demoCycleProgress(tick));
      demoTickRef.current += 1;
    };

    const startDemo = (fallback: boolean) => {
      if (disposed) return;
      if (fallback) setStreamState("DEMO_FALLBACK");
      if (demoTimer !== null) return;
      emitDemo();
      demoTimer = window.setInterval(emitDemo, 100);
    };

    const connect = () => {
      if (disposed) return;
      if (demoTimer === null) setStreamState("CONNECTING");
      socket = new WebSocket(gatewayUrl);

      fallbackTimer = window.setTimeout(
        () => startDemo(true),
        FALLBACK_DELAY_MS,
      );

      socket.onopen = () => {
        if (fallbackTimer !== null) window.clearTimeout(fallbackTimer);
        fallbackTimer = null;
        setStreamState("CONNECTED");
      };

      socket.onmessage = (event) => {
        if (typeof event.data !== "string") return;
        const snapshot = parseSnapshot(event.data);
        if (snapshot) {
          setStreamState("CONNECTED");
          if (snapshot.data_mode === "DEMO") {
            startDemo(false);
          } else {
            stopDemo();
            publish(snapshot);
          }
        } else {
          setInvalidFrameCount((count) => count + 1);
        }
      };

      socket.onerror = () => socket?.close();
      socket.onclose = () => {
        if (fallbackTimer !== null) window.clearTimeout(fallbackTimer);
        fallbackTimer = null;
        startDemo(true);
        if (!disposed) {
          reconnectTimer = window.setTimeout(connect, RECONNECT_DELAY_MS);
        }
      };
    };

    connect();
    return () => {
      disposed = true;
      socket?.close();
      stopDemo();
      if (fallbackTimer !== null) window.clearTimeout(fallbackTimer);
      if (reconnectTimer !== null) window.clearTimeout(reconnectTimer);
    };
  }, [demoPlanner, demoRevision, demoScenario, gatewayUrl, publish]);

  const safeCursor = Math.min(cursor, frames.length - 1);
  const snapshot = frames[safeCursor] ?? initial;

  const seek = useCallback((index: number) => {
    setPaused(true);
    setCursor(Math.max(0, index));
  }, []);

  const jumpToLatest = useCallback(() => {
    setPaused(false);
    setCursor(frames.length - 1);
  }, [frames.length]);

  const togglePaused = useCallback(() => {
    setPaused((current) => {
      const next = !current;
      if (!next) setCursor(frames.length - 1);
      return next;
    });
  }, [frames.length]);

  const restartDemo = useCallback(() => {
    setDemoRevision((revision) => revision + 1);
  }, []);

  return {
    snapshot,
    frames,
    cursor: safeCursor,
    paused,
    streamState,
    gatewayUrl,
    invalidFrameCount,
    demoScenario,
    demoPlanner,
    demoProgress,
    setDemoScenario,
    setDemoPlanner,
    restartDemo,
    togglePaused,
    seek,
    jumpToLatest,
  };
}
