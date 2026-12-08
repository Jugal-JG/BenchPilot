// The WebSocket to /api/ws: every change to the current run, as it happens.
// Reconnects by itself (e.g. after the API was restarted). The 3D view's frames go to
// `feed` (outside React state: ~30 a second, and only the 3D view draws them).

import { useEffect, useReducer } from "react";
import type { BenchFeed } from "./bench3d.ts";
import { socketUrl } from "./api.ts";
import { initialLive, liveReducer } from "./logic.ts";
import type { LiveAction, LiveState } from "./logic.ts";
import type { ServerMessage } from "./types.ts";

export function useLive(feed: BenchFeed): [LiveState, (a: LiveAction) => void] {
  const [state, dispatch] = useReducer(liveReducer, initialLive);
  useEffect(() => {
    let socket: WebSocket | null = null;
    let retry: number | undefined;
    let closed = false;
    const open = () => {
      socket = new WebSocket(socketUrl());
      socket.onmessage = (e) => {
        const message = JSON.parse(e.data as string) as ServerMessage;
        if (message.type === "bench" || message.type === "bench_wells") return feed.push(message);
        if (message.type === "hello") feed.hello(message.bench);
        dispatch({ type: "message", message });
      };
      socket.onclose = () => {
        dispatch({ type: "connected", connected: false });
        if (!closed) retry = window.setTimeout(open, 1500);
      };
    };
    open();
    return () => {
      closed = true;
      window.clearTimeout(retry);
      socket?.close();
    };
  }, [feed]);
  return [state, dispatch];
}
