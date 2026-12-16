#!/usr/bin/env node
// engine-astra's goldens: every design input replayed through engine-java's facade on the JVM (src/astra/GoldenMain.java),
// written to kernel/tests/java. Gradle is engine-java's pinned wrapper; engine-java is ENGINE_JAVA when set, else
// ../../engine-java. Extra arguments pass to Gradle, e.g. -PgoldenInputs=<dir> -PgoldenOut=<dir>.
// `--serve <port>` answers a host's facade calls on the JVM instead (src/astra/ServeMain.java).
import { spawnSync } from 'node:child_process';
import { copyFileSync, existsSync, mkdirSync, readFileSync } from 'node:fs';
import { dirname, resolve } from 'node:path';
import process from 'node:process';
import { fileURLToPath, pathToFileURL } from 'node:url';

const here = dirname(fileURLToPath(import.meta.url));
const engineJava = resolve(process.env.ENGINE_JAVA ?? resolve(here, '..', '..', 'engine-java'));
if (!existsSync(resolve(engineJava, 'gradle-exec.mjs'))) {
  console.error(`engine-java not found at ${engineJava}; set ENGINE_JAVA`);
  process.exit(1);
}
const { gradleArgv, javaExe } = await import(pathToFileURL(resolve(engineJava, 'gradle-exec.mjs')).href);

// Gradle verifies dependencies by the root build's gradle/verification-metadata.xml, so this build takes engine-java's,
// copied in before a run and never kept here: the included build resolves the same dependencies, by its hashes.
mkdirSync(resolve(here, 'gradle'), { recursive: true });
// Only when it differs: a host can start several of these at once.
const metadata = (dir) => readFileSync(resolve(dir, 'gradle', 'verification-metadata.xml'));
if (!existsSync(resolve(here, 'gradle', 'verification-metadata.xml')) || !metadata(here).equals(metadata(engineJava))) {
  copyFileSync(resolve(engineJava, 'gradle', 'verification-metadata.xml'), resolve(here, 'gradle', 'verification-metadata.xml'));
}

const args = process.argv.slice(2);
if (args[0] === '--serve' && !/^\d+$/.test(args[1] ?? '')) {
  console.error('usage: run.mjs --serve <port>');
  process.exit(2);
}
const task = args[0] === '--serve' ? ['serve', `-PservePort=${args[1]}`] : ['goldens', ...args];

const env = { ...process.env, ENGINE_JAVA: engineJava };
if (env.JAVA_HOME && !existsSync(env.JAVA_HOME)) delete env.JAVA_HOME;
const res = spawnSync(
  javaExe(env),
  gradleArgv(engineJava, ['-p', here, ...task, '--console=plain'], env),
  { cwd: here, env, stdio: 'inherit' },
);
process.exit(res.status ?? 1);
