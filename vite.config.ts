import { execFileSync } from 'node:child_process';
import { defineConfig } from 'vite';

function buildId() {
  if (process.env.GITHUB_SHA) return process.env.GITHUB_SHA;
  try {
    return execFileSync('git', ['rev-parse', '--short', 'HEAD'], { encoding: 'utf8', stdio: ['ignore', 'pipe', 'ignore'] }).trim();
  } catch {
    return 'build-' + new Date().toISOString();
  }
}

export default defineConfig({ define: { __SCAN_BUILD_ID__: JSON.stringify(buildId()) } });
