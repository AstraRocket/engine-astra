#!/usr/bin/env node
// Builds the astra kernel and vendors it into the web app, the way engine-java/build-engine.mjs does for TeaVM.
//   node build-kernel.mjs            test natively (layout included), build the release .wasm, copy it into web/
//   node build-kernel.mjs --check    test natively only; fails if ts/layout.generated.ts is stale
//   node build-kernel.mjs --layout   rewrite ts/layout.generated.ts from the kernel's structs, then test
import { execFileSync } from 'node:child_process';
import { copyFileSync, existsSync, mkdirSync, statSync } from 'node:fs';
import { dirname, join } from 'node:path';
import { fileURLToPath } from 'node:url';
import process from 'node:process';

const root = dirname(fileURLToPath(import.meta.url));
const kernelDir = join(root, 'kernel');
const target = 'wasm32-unknown-unknown';
const built = join(kernelDir, 'target', target, 'release', 'astra_kernel.wasm');
// In public/, beside the TeaVM modules: Vite serves it verbatim and the loader fetches it.
const dest = join(root, '..', 'web', 'public', 'engine', 'astra-kernel.wasm');

const cargo = (args, env = {}) =>
  execFileSync('cargo', args, {
    cwd: kernelDir,
    stdio: 'inherit',
    env: { ...process.env, ...env },
  });

const layoutOnly = process.argv.includes('--layout');
const checkOnly = process.argv.includes('--check');

if (layoutOnly) {
  cargo(['test', '--quiet', 'typescript_layout_is_current'], {
    ASTRA_WRITE_LAYOUT: '1',
  });
  console.error('build-kernel: wrote ts/layout.generated.ts');
}
cargo(['test', '--quiet']);
if (layoutOnly || checkOnly) process.exit(0);

cargo(['build', '--release', '--target', target]);
if (!existsSync(built)) {
  console.error(`build-kernel: expected output not found: ${built}`);
  process.exit(1);
}
mkdirSync(dirname(dest), { recursive: true });
copyFileSync(built, dest);
console.error(`build-kernel: ${statSync(dest).size} bytes -> web/public/engine/astra-kernel.wasm`);
