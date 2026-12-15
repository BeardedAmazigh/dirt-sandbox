import { defineConfig } from 'vite';
import { execSync } from 'node:child_process';

/** The commit the game was built from (shown in benchmark reports), or 'dev'. */
function buildId() {
  try { return execSync('git rev-parse --short HEAD', { stdio: ['ignore', 'pipe', 'ignore'] }).toString().trim(); } catch { return 'dev'; }
}

export default defineConfig({
  base: './',
  build: { target: 'es2022', chunkSizeWarningLimit: 4000 },
  define: { __BUILD__: JSON.stringify(buildId()) },
});
