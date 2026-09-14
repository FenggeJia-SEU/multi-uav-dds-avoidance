import { afterEach, beforeEach, describe, expect, it, vi } from "vitest";
import { connectGateway } from "./gatewayConnection";
import { makeTestSnapshot } from "./testSnapshot";
import type { VisualizationSnapshot } from "../types";

class FakeSocket {
  onopen: (() => void) | null = null;
  onclose: (() => void) | null = null;
  onerror: (() => void) | null = null;
  onmessage: ((event: { data: string }) => void) | null = null;
  close() { this.onclose?.(); }
  emit(snapshot: VisualizationSnapshot) { this.onmessage?.({ data: JSON.stringify(snapshot) }); }
}
function frame(): VisualizationSnapshot {
  return { ...makeTestSnapshot(0, 1000), data_mode: "LIVE", source: {
    kind: "REAL", session_id: "fake", state: "HEALTHY", last_update_age_ms: 0, stale_after_ms: 1000,
  } };
}
function setup() {
  const sockets: FakeSocket[] = [];
  const callbacks = { onSnapshot: vi.fn(), onState: vi.fn(), onInvalid: vi.fn() };
  const stop = connectGateway("ws://127.0.0.1:8765/ws", "REAL", callbacks, () => {
    const socket = new FakeSocket(); sockets.push(socket); return socket as unknown as WebSocket;
  });
  return { sockets, callbacks, stop };
}
beforeEach(() => vi.useFakeTimers());
afterEach(() => vi.useRealTimers());
describe("gateway lifecycle", () => {
  it("waits for a matching frame even when the socket is open; rejects demo frames", () => {
    const { sockets, callbacks, stop } = setup();
    sockets[0].onopen?.();
    expect(callbacks.onState).toHaveBeenLastCalledWith("WAITING", expect.any(String));
    sockets[0].emit(makeTestSnapshot(0, 1));
    expect(callbacks.onSnapshot).not.toHaveBeenCalled();
    expect(callbacks.onState).toHaveBeenLastCalledWith("SOURCE_MISMATCH", expect.any(String));
    sockets[0].emit(frame());
    expect(callbacks.onSnapshot).toHaveBeenLastCalledWith(frame(), true);
    stop();
  });
  it("times out silent or malformed streams and respects stale metadata despite incoming frames", () => {
    const { sockets, callbacks, stop } = setup();
    sockets[0].onopen?.();
    sockets[0].onmessage?.({ data: "bad json" });
    vi.advanceTimersByTime(3001);
    expect(callbacks.onInvalid).toHaveBeenCalledOnce();
    expect(callbacks.onState).toHaveBeenLastCalledWith("STALLED", expect.any(String));
    const stale = frame(); stale.source!.state = "STALE";
    sockets[0].emit(stale);
    expect(callbacks.onState).toHaveBeenLastCalledWith("STALLED", expect.any(String));
    stop();
  });
  it("rejects binary frames and recovers after the next valid snapshot", () => {
    const { sockets, callbacks, stop } = setup();

    sockets[0].onopen?.();

    sockets[0].onmessage?.({
      data: new Uint8Array([1, 2, 3]),
    } as unknown as { data: string });

    expect(callbacks.onInvalid).toHaveBeenCalledOnce();
    expect(callbacks.onSnapshot).not.toHaveBeenCalled();

    sockets[0].emit(frame());

    expect(callbacks.onSnapshot).toHaveBeenLastCalledWith(frame(), true);

    stop();
  });
  it("reconnects without generating demo data and resets the incoming trajectory", () => {
    const { sockets, callbacks, stop } = setup();
    sockets[0].emit(frame());
    sockets[0].close();
    expect(callbacks.onState).toHaveBeenLastCalledWith("DISCONNECTED", expect.any(String));
    vi.advanceTimersByTime(3000);
    expect(sockets).toHaveLength(2);
    expect(callbacks.onSnapshot).toHaveBeenCalledOnce();
    sockets[1].emit(frame());
    expect(callbacks.onSnapshot).toHaveBeenLastCalledWith(frame(), true);
    stop();
  });
  it("ignores late old-socket callbacks and cancels retries on source switch/unmount", () => {
    const { sockets, callbacks, stop } = setup();
    const lateMessage = sockets[0].onmessage;
    stop();
    lateMessage?.({ data: JSON.stringify(frame()) });
    sockets[0].onopen?.();
    vi.advanceTimersByTime(10000);
    expect(sockets).toHaveLength(1);
    expect(callbacks.onSnapshot).not.toHaveBeenCalled();
    expect(vi.getTimerCount()).toBe(0);
  });
  it("reports invalid endpoints without throwing through React", () => {
    const callbacks = { onSnapshot: vi.fn(), onState: vi.fn(), onInvalid: vi.fn() };
    const stop = connectGateway("not-a-websocket", "REAL", callbacks);
    expect(callbacks.onState).toHaveBeenLastCalledWith("DISCONNECTED", expect.any(String));
    stop();
  });
});
