#!/usr/bin/env node
// Builds the astra kernel and vendors it into the web app, the way engine-java/build-engine.mjs does for TeaVM.
//   node build-kernel.mjs                 test natively, build the release .wasm, copy it and the loader (ts/) into
//                                         the simulator's web/ (SIMULATOR_WEB, else ../web, else ../simulator/web)
//   node build-kernel.mjs --check         the whole kernel check, CI's included: rustfmt, clippy with warnings as
//                                         errors, then the native tests
//   node build-kernel.mjs --loader-check  fails when web's vendored loader is not the copy of ts/ a build writes
//   node build-kernel.mjs --wasm          only the release .wasm, built as `npm run build` builds it, copied nowhere
//                                         (CI's astra-wasm job compares it with web's)
import { execFileSync } from 'node:child_process';
import { copyFileSync, existsSync, mkdirSync, readFileSync, statSync, writeFileSync } from 'node:fs';
import { homedir } from 'node:os';
import { dirname, join, resolve } from 'node:path';
import { fileURLToPath } from 'node:url';
import process from 'node:process';

const root = dirname(fileURLToPath(import.meta.url));
const kernelDir = join(root, 'kernel');
const target = 'wasm32-unknown-unknown';
const built = join(kernelDir, 'target', target, 'release', 'astra_kernel.wasm');

// The simulator's web app: SIMULATOR_WEB when set; else ../web, with engine-astra inside a simulator checkout;
// else ../simulator/web, with engine-astra beside one.
const isWeb = (dir) => {
  try {
    return JSON.parse(readFileSync(join(dir, 'package.json'), 'utf8')).name === 'astrarocket-web';
  } catch {
    return false;
  }
};
const webRoot = () => {
  const set = process.env.SIMULATOR_WEB;
  if (set) {
    if (!isWeb(resolve(set))) throw new Error(`SIMULATOR_WEB=${set} is not the simulator's web folder`);
    return resolve(set);
  }
  const dir = [join(root, '..', 'web'), join(root, '..', 'simulator', 'web')].find(isWeb);
  if (!dir) {
    throw new Error('No simulator web folder at ../web or ../simulator/web. Set SIMULATOR_WEB to the one to use.');
  }
  return dir;
};

// The loader as web vendors it: web reads astra's contract types from its own src/engine/types.ts, which re-exports
// them.
const LOADER_FILES = ['kernel.ts', 'design.ts'];
const vendorDir = () => join(webRoot(), 'src', 'engine', 'vendor', 'astra');
const vendored = (file) =>
  `// COPIED from engine-astra/ts/${file} by engine-astra's \`npm run build\`. Do not edit here.\n` +
  readFileSync(join(root, 'ts', file), 'utf8').replace("from '../contract/types'", "from '../../types'");

if (process.argv.includes('--loader-check')) {
  const stale = LOADER_FILES.filter((file) => {
    const at = join(vendorDir(), file);
    return !existsSync(at) || readFileSync(at, 'utf8') !== vendored(file);
  });
  if (stale.length > 0) {
    console.error(`build-kernel: web's vendored ${stale.join(', ')} differ from engine-astra/ts. Run \`npm run build\`.`);
    process.exit(1);
  }
  process.exit(0);
}

const cargo = (args, env) =>
  execFileSync('cargo', args, { cwd: kernelDir, stdio: 'inherit', env: { ...process.env, ...env } });

// The release .wasm. A dependency's panic locations carry its absolute source path under the Cargo home
// (C:\Users\<name>\.cargo\registry\src\...), which differs per machine and would name the builder's account in the
// shipped file, so the Cargo home is remapped to a fixed prefix. The kernel's own paths are already relative.
// CARGO_ENCODED_RUSTFLAGS (0x1f between flags) keeps a Cargo home with spaces in it one flag.
const buildWasm = () => {
  const cargoHome = process.env.CARGO_HOME || join(homedir(), '.cargo');
  cargo(['build', '--release', '--locked', '--target', target], {
    CARGO_ENCODED_RUSTFLAGS: `--remap-path-prefix=${cargoHome}=/cargo`,
  });
  if (!existsSync(built)) {
    console.error(`build-kernel: expected output not found: ${built}`);
    process.exit(1);
  }
};

if (process.argv.includes('--wasm')) {
  buildWasm();
  process.exit(0);
}

const checkOnly = process.argv.includes('--check');

if (checkOnly) {
  cargo(['fmt', '--check']);
  cargo(['clippy', '--all-targets', '--', '-D', 'warnings']);
}
cargo(['test', '--quiet']);
if (checkOnly) process.exit(0);

buildWasm();
// In public/, beside the TeaVM modules: Vite serves it verbatim and the loader fetches it.
const dest = join(webRoot(), 'public', 'engine', 'astra-kernel.wasm');
mkdirSync(dirname(dest), { recursive: true });
copyFileSync(built, dest);
console.error(`build-kernel: ${statSync(dest).size} bytes -> ${dest}`);

// The loader beside it, as engine-java vendors its module.
const vendor = vendorDir();
mkdirSync(vendor, { recursive: true });
for (const file of LOADER_FILES) writeFileSync(join(vendor, file), vendored(file));
console.error(`build-kernel: loader -> ${vendor}`);
