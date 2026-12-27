#!/usr/bin/env node
// Raises the kernel's version, the one a release packs: kernel/Cargo.toml and its entry in kernel/Cargo.lock.
//   node version.mjs          patch, 0.7.1 to 0.7.2
//   node version.mjs minor    0.7.1 to 0.8.0
//   node version.mjs major    0.7.1 to 1.0.0
// Prints what it did as library-cli --updateversion does in the simulator. Makes no git commit or tag.
// version.bat and version.sh run it.
import { readFileSync, writeFileSync } from 'node:fs';
import { dirname, join } from 'node:path';
import { fileURLToPath } from 'node:url';
import process from 'node:process';

const root = dirname(fileURLToPath(import.meta.url));
const tomlPath = join(root, 'kernel', 'Cargo.toml');
const lockPath = join(root, 'kernel', 'Cargo.lock');

const part = process.argv[2] ?? 'patch';
if (!['patch', 'minor', 'major'].includes(part)) {
  console.log(`Unknown part '${part}': use patch, minor or major.`);
  process.exit(1);
}

const toml = readFileSync(tomlPath, 'utf8');
const tomlVersion = /^version = "(\d+)\.(\d+)\.(\d+)"/m;
const match = toml.match(tomlVersion);
if (!match) {
  console.log(`No version found in ${tomlPath}.`);
  process.exit(1);
}
const [major, minor, patch] = match.slice(1).map(Number);
const to =
  part === 'major' ? `${major + 1}.0.0` : part === 'minor' ? `${major}.${minor + 1}.0` : `${major}.${minor}.${patch + 1}`;

const lock = readFileSync(lockPath, 'utf8');
const lockVersion = /(name = "astra-kernel"\r?\nversion = ")[^"]+"/;
if (!lockVersion.test(lock)) {
  console.log(`No astra-kernel entry found in ${lockPath}.`);
  process.exit(1);
}

writeFileSync(tomlPath, toml.replace(tomlVersion, `version = "${to}"`));
writeFileSync(lockPath, lock.replace(lockVersion, `$1${to}"`));

const now = new Date();
const date = [now.getMonth() + 1, now.getDate()].map((n) => String(n).padStart(2, '0')).join('/') + `/${now.getFullYear()}`;
console.log(`Updated version with '${to}', '${date}'.`);
