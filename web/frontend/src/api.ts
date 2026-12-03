import { useEffect, useRef, useState } from "react";
import type { ActionResult, Snapshot, StationConfig } from "./types";

export async function fetchConfig(): Promise<StationConfig> {
  const r = await fetch("/api/config");
  if (!r.ok) throw new Error(`/api/config ${r.status}`);
  return r.json();
}

/** path 例：safety/estop、gripper/hw_left/initialize、arm/hw_right/stop */
export async function postAction(path: string, body?: unknown): Promise<ActionResult> {
  try {
    const r = await fetch(`/api/${path}`, body === undefined ? { method: "POST" }
      : { method: "POST", headers: { "Content-Type": "application/json" }, body: JSON.stringify(body) });
    const res = await r.json().catch(() => ({}));
    if (!r.ok) return { success: false, message: typeof res.detail === "string" ? res.detail : `HTTP ${r.status}` };
    return res as ActionResult;
  } catch (e) {
    return { success: false, message: `网关不可达：${(e as Error).message}` };
  }
}

export type Link = "connecting" | "open" | "closed";

/** 订阅 /ws 状态快照（网关 10 Hz 推送），断线 1 s 后自动重连。 */
export function useSnapshot(): { snap: Snapshot | null; link: Link; lastRx: number } {
  const [snap, setSnap] = useState<Snapshot | null>(null);
  const [link, setLink] = useState<Link>("connecting");
  const [lastRx, setLastRx] = useState(0);
  const timer = useRef<number | undefined>(undefined);

  useEffect(() => {
    let ws: WebSocket | null = null;
    let alive = true;
    const connect = () => {
      const proto = location.protocol === "https:" ? "wss" : "ws";
      ws = new WebSocket(`${proto}://${location.host}/ws`);
      setLink("connecting");
      ws.onopen = () => setLink("open");
      ws.onmessage = (ev) => {
        setSnap(JSON.parse(ev.data));
        setLastRx(Date.now());
      };
      ws.onclose = () => {
        setLink("closed");
        if (alive) timer.current = window.setTimeout(connect, 1000);
      };
      ws.onerror = () => ws?.close();
    };
    connect();
    return () => {
      alive = false;
      window.clearTimeout(timer.current);
      ws?.close();
    };
  }, []);

  return { snap, link, lastRx };
}
