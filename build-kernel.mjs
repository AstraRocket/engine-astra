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
  const version = cargoVersion();
  const stated = wasmVersion(bytes);
  if (stated !== version) {
    console.error(`build-kernel: the .wasm says version ${stated ?? '(none)'}, kernel/Cargo.toml says ${version}`);
    process.exit(1);
  }
  const sha256 = createHash('sha256').update(bytes).digest('hex');
  console.error(`build-kernel: ${version}, ${bytes.length} bytes, sha256 ${sha256} -> ${dest}`);
};

/** kernel/Cargo.toml's [package] version, which a release is tagged with. */
function cargoVersion() {
  const toml = readFileSync(join(kernelDir, 'Cargo.toml'), 'utf8');
  // The [package] table: from its header to the next table's.
  const pkg = /^\[package\]$([\s\S]*?)(?=^\[|(?![\s\S]))/m.exec(toml)?.[1] ?? '';
  const m = /^version\s*=\s*"([^"]+)"/m.exec(pkg);
  if (!m) {
    console.error('build-kernel: no [package] version in kernel/Cargo.toml');
    process.exit(1);
  }
  return m[1];
}

/** The text of the .wasm's `astra_version` custom section (kernel/src/lib.rs), or null when it has none. */
function wasmVersion(bytes) {
  const leb = (at) => {
    let value = 0;
    let shift = 0;
    for (;;) {
      const b = bytes[at++];
      value += (b & 0x7f) * 2 ** shift;
      shift += 7;
      if (b < 0x80) return [value, at];
    }
  };
  let at = 8; // the magic number and the format version
  while (at < bytes.length) {
    const id = bytes[at];
    const [size, start] = leb(at + 1);
    if (id === 0) {
      const [length, name] = leb(start);
      if (Buffer.from(bytes.subarray(name, name + length)).toString('utf8') === 'astra_version') {
        return Buffer.from(bytes.subarray(name + length, start + size)).toString('utf8');
      }
    }
    at = start + size;
  }
  return null;
}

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
