import { defineConfig } from "vite";
import { resolve } from "node:path";

export default defineConfig({
  // Robot meshes stay in public/: the dev server serves them, and the Python
  // server serves /robot/ from public/ so builds do not copy ~110 MB of STL.
  build: {
    copyPublicDir: false,
    // Second page: the read-only "How the arm's motors work" explainer (explain.html).
    rollupOptions: { input: { main: resolve(import.meta.dirname, "index.html"), explain: resolve(import.meta.dirname, "explain.html") } },
  },
  server: { proxy: { "/api": "http://127.0.0.1:8776" } },
});
