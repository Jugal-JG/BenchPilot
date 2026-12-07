// The WebSocket to /api/ws: every change to the current run, as it happens.
// Reconnects by itself (e.g. after the API was restarted).

import { useEffect, useReducer } from "react";
import { socketUrl } from "./api.ts";
import { initialLive, liveReducer } from "./logic.ts";
import type { LiveAction, LiveState } from "./logic.ts";
import type { ServerMessage } from "./types.ts";

export function useLive(): [LiveState, (a: LiveAction) => void] {
  const [state, dispatch] = useReducer(liveReducer, initialLive);
  useEffect(() => {
    let socket: WebSocket | null = null;
    let retry: number | undefined;
    let closed = false;
    const open = () => {
      socket = new WebSocket(socketUrl());
      socket.onmessage = (e) => dispatch({ type: "message", message: JSON.parse(e.data as string) as ServerMessage });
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
  }, []);
  return [state, dispatch];
}
