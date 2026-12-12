#!/usr/bin/env node
// Builds the astra kernel into dist/astra-kernel.wasm, the file a release publishes.
//   node build-kernel.mjs          test natively, build the release .wasm, copy it to dist/astra-kernel.wasm and
//                                  print its size and SHA-256
//   node build-kernel.mjs --check  the whole kernel check, CI's included: rustfmt, clippy with warnings as errors,
//                                  then the native tests
//   node build-kernel.mjs --wasm   only the release .wasm into dist/, built as `npm run build` builds it, no tests
import { execFileSync } from 'node:child_process';
import { createHash } from 'node:crypto';
import { copyFileSync, existsSync, mkdirSync, readFileSync } from 'node:fs';
import { homedir } from 'node:os';
import { dirname, join } from 'node:path';
import { fileURLToPath } from 'node:url';
import process from 'node:process';

const root = dirname(fileURLToPath(import.meta.url));
const kernelDir = join(root, 'kernel');
const target = 'wasm32-unknown-unknown';
const built = join(kernelDir, 'target', target, 'release', 'astra_kernel.wasm');
const distDir = join(root, 'dist');
const dest = join(distDir, 'astra-kernel.wasm');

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
  mkdirSync(distDir, { recursive: true });
  copyFileSync(built, dest);
  const bytes = readFileSync(dest);
  const sha256 = createHash('sha256').update(bytes).digest('hex');
  console.error(`build-kernel: ${bytes.length} bytes, sha256 ${sha256} -> ${dest}`);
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
