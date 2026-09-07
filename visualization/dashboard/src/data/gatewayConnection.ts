import type { SourceSelection, StreamState, VisualizationSnapshot } from "../types";
import { parseSnapshot } from "./snapshot";
import { matchesSource, sourceStreamState } from "./sourceSession";

interface ConnectionCallbacks {
  onSnapshot: (snapshot: VisualizationSnapshot, resetHistory: boolean) => void;
  onState: (state: StreamState, detail: string) => void;
  onInvalid: () => void;
}

export function connectGateway(url: string, selection: SourceSelection, callbacks: ConnectionCallbacks,
  createSocket: (url: string) => WebSocket = (address) => new WebSocket(address)) {
  let disposed = false;
  let socket: WebSocket | null = null;
  let retry: ReturnType<typeof setTimeout> | undefined;
  let watchdog: ReturnType<typeof setTimeout> | undefined;
  const clearWatchdog = () => clearTimeout(watchdog);
  const armWatchdog = () => {
    clearWatchdog();
    watchdog = setTimeout(() => {
      if (!disposed) callbacks.onState("STALLED", "3 秒未收到匹配的数据帧；保留最后位置。");
    }, 3000);
  };
  const connect = () => {
    if (disposed) return;
    callbacks.onState("CONNECTING", "等待网关及所选数据源。");
    let current: WebSocket;
    try {
      const parsed = new URL(url);
      if (!["ws:", "wss:"].includes(parsed.protocol)) throw new Error("protocol");
      current = createSocket(url);
      socket = current;
    } catch {
      callbacks.onState("DISCONNECTED", "网关地址无效或浏览器拒绝连接，请检查 ws:// 或 wss:// 地址。");
      return;
    }
    let firstFrame = true;
    const active = () => !disposed && socket === current;
    armWatchdog();
    current.onopen = () => {
      if (!active()) return;
      callbacks.onState("WAITING", "WebSocket 已连接，尚未收到匹配的数据帧。");
      armWatchdog();
    };
    current.onmessage = (event) => {
      if (!active()) return;
      const snapshot = typeof event.data === "string" ? parseSnapshot(event.data) : null;
      if (!snapshot) { callbacks.onInvalid(); return; }
      if (!matchesSource(snapshot, selection)) {
        firstFrame = true;
        clearWatchdog();
        callbacks.onState("SOURCE_MISMATCH", `网关来源：${snapshot.source?.kind ?? snapshot.data_mode}。请检查网关端口及 --source-kind。`);
        return;
      }
      armWatchdog();
      callbacks.onSnapshot(snapshot, firstFrame);
      firstFrame = false;
      callbacks.onState(sourceStreamState(snapshot), snapshot.source?.state === "HEALTHY" || !snapshot.source
        ? "已接收所选数据源。网关连接与 DDS 监控状态分别显示。"
        : `上游状态：${snapshot.source.state}；画面保留最后记录。`);
    };
    current.onerror = () => { if (active()) current.close(); };
    current.onclose = () => {
      if (!active()) return;
      socket = null;
      clearWatchdog();
      callbacks.onState("DISCONNECTED", "网关连接断开，3 秒后重试；保留最后位置。");
      retry = setTimeout(connect, 3000);
    };
  };
  connect();
  return () => {
    disposed = true;
    clearTimeout(retry);
    clearWatchdog();
    socket?.close();
  };
}
