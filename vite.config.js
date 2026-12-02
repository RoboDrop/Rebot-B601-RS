import { defineConfig } from "vite";

export default defineConfig({
  // Robot meshes stay in public/: the dev server serves them, and the Python
  // server serves /robot/ from public/ so builds do not copy ~110 MB of STL.
  build: { copyPublicDir: false },
  server: { proxy: { "/api": "http://127.0.0.1:8776" } },
});
