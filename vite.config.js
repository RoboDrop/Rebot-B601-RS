import { defineConfig } from "vite";
import { rmSync } from "node:fs";

export default defineConfig({
  // Finder or filesystem services can recreate metadata while Vite removes
  // copied robot assets. Node's recursive removal can retry ENOTEMPTY safely.
  plugins: [{
    name: "clean-generated-build",
    apply: "build",
    buildStart() {
      rmSync(new URL("./dist/", import.meta.url), {
        recursive: true, force: true, maxRetries: 5, retryDelay: 100,
      });
    },
  }],
  build: { emptyOutDir: false }, // Already cleaned with bounded retries above.
  server: { proxy: { "/api": "http://127.0.0.1:8776" } },
});
