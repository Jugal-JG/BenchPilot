import { defineConfig } from "vite";
import react from "@vitejs/plugin-react";

// `npm run dev` serves the dashboard on http://localhost:5173 and passes /api
// (and its WebSocket) to the BenchPilot API on port 8000. `npm run build` writes
// dist/, which the API itself serves at http://localhost:8000.
export default defineConfig({
  plugins: [react()],
  server: {
    host: "127.0.0.1",
    proxy: { "/api": { target: "http://127.0.0.1:8000", ws: true } },
  },
  build: { outDir: "dist", emptyOutDir: true },
});
