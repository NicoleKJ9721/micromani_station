import { defineConfig } from "vite";
import react from "@vitejs/plugin-react";

// 构建产物输出到 web/dist，由 web_gateway 直接托管（运行机器上不需要 node）。
// 开发时 `npm run dev`，/api 与 /ws 代理到本机 gateway（默认 8080）。
export default defineConfig({
  plugins: [react()],
  build: { outDir: "../dist", emptyOutDir: true, chunkSizeWarningLimit: 800 },
  server: {
    proxy: {
      "/api": "http://127.0.0.1:8080",
      "/ws": { target: "ws://127.0.0.1:8080", ws: true },
    },
  },
});
