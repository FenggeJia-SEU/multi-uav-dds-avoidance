import { useCallback, useEffect, useMemo, useReducer, useRef, useState } from "react";
import type { SourceSelection, StreamState } from "../types";
import { ageLiveSnapshot, emptySnapshot, historyReducer, initialHistory } from "./sourceSession";
import { initialPlayback, playbackReducer, type Recording } from "./recording";
import { connectGateway } from "./gatewayConnection";

const DEFAULT_WS_URL = "ws://127.0.0.1:8765/ws";

export function useVisualizationStream() {
  const [sourceSelection, setSelection] = useState<SourceSelection>("REAL");
  const [gatewayUrl, setGatewayUrl] = useState(import.meta.env.VITE_GATEWAY_WS_URL?.trim() || DEFAULT_WS_URL);
  const [connectionRevision, setConnectionRevision] = useState(0);
  const [playback, replay] = useReducer(playbackReducer, initialPlayback);
  const fileReplay = playback.recording !== null;
  const [history, dispatch] = useReducer(historyReducer, initialHistory);
  const [streamState, setStreamState] = useState<StreamState>("CONNECTING");
  const [connectionDetail, setConnectionDetail] = useState("");
  const [invalidFrameCount, setInvalidFrameCount] = useState(0);
  const [clock, setClock] = useState(0);
  const receivedAt = useRef(0);

  useEffect(() => {
    const timer = window.setInterval(() => setClock(performance.now()), 250);
    return () => window.clearInterval(timer);
  }, []);

  useEffect(() => {
    dispatch({ type: "reset" });
    setInvalidFrameCount(0);
    receivedAt.current = 0;
    if (playback.recording) {
      setStreamState("FILE_REPLAY");
      setConnectionDetail("本机记录文件 · 未连接网关；位置、DDS 回调和指标均为记录时的历史数据。");
      return;
    }
    return connectGateway(gatewayUrl, sourceSelection, {
      onSnapshot: (snapshot, reset) => {
        receivedAt.current = performance.now();
        setClock(receivedAt.current);
        dispatch({ type: "receive", snapshot, reset });
      },
      onState: (state, detail) => { setStreamState(state); setConnectionDetail(detail); },
      onInvalid: () => setInvalidFrameCount((count) => count + 1),
    });
  }, [sourceSelection, gatewayUrl, connectionRevision, playback.recording]);

  useEffect(() => {
    if (!playback.recording || !playback.playing) return;
    let previous = performance.now();
    const timer = window.setInterval(() => {
      const now = performance.now(); replay({ type: "tick", elapsedMs: now-previous }); previous = now;
    }, 50);
    return () => window.clearInterval(timer);
  }, [playback.recording, playback.playing, playback.speed]);
  const frames = playback.recording?.frames ?? history.frozen ?? history.live;
  const paused = fileReplay ? !playback.playing : history.frozen !== null;
  const cursor = Math.max(0, Math.min(fileReplay ? playback.cursor : history.cursor, frames.length - 1));
  const rawSnapshot = frames[cursor] ?? emptySnapshot(sourceSelection);
  const receivedAgeMs = fileReplay ? 0 : Math.max(0, clock - receivedAt.current);
  const snapshot = useMemo(() => (paused || fileReplay) ? rawSnapshot : ageLiveSnapshot(rawSnapshot, receivedAgeMs,
    ["DISCONNECTED", "STALLED", "SOURCE_MISMATCH", "SOURCE_FAILED"].includes(streamState)),
  [paused, fileReplay, rawSnapshot, receivedAgeMs, streamState]);

  const connectToGateway = useCallback((address: string) => {
    replay({ type: "close" });
    setGatewayUrl(address.trim());
    setConnectionRevision((revision) => revision + 1);
  }, []);
  const setSourceSelection = useCallback((selection: SourceSelection) => {
    replay({ type: "close" }); setSelection(selection);
  }, []);
  const loadRecording = useCallback((recording: Recording, autoplay = false) => {
    replay({ type: "load", recording, autoplay });
  }, []);
  const setReplaySpeed = useCallback((speed: number) => replay({ type: "speed", speed }), []);
  const togglePaused = useCallback(() => fileReplay ? replay({ type: "toggle" })
    : dispatch({ type: paused ? "resume" : "pause" }), [paused, fileReplay]);
  const seek = useCallback((index: number) => fileReplay ? replay({ type: "seek", cursor: index })
    : dispatch({ type: "seek", cursor: index }), [fileReplay]);
  const jumpToLatest = useCallback(() => fileReplay ? replay({ type: "seek", cursor: frames.length-1 })
    : dispatch({ type: "resume" }), [fileReplay, frames.length]);

  return { fileReplay, recordingProvenance: playback.recording?.provenance,
    replaySpeed: playback.speed, setReplaySpeed, loadRecording,
    snapshot, frames, cursor, paused, streamState, gatewayUrl, invalidFrameCount,
    togglePaused, seek, jumpToLatest, sourceSelection, setSourceSelection, connectToGateway,
    connectionDetail, receivedAgeMs };
}
