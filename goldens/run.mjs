#!/usr/bin/env node
// engine-astra's goldens: every design input replayed through engine-java's facade on the JVM (src/astra/GoldenMain.java),
// written to kernel/tests/java. Gradle is engine-java's pinned wrapper; engine-java is ENGINE_JAVA when set, else
// ../../engine-java. Extra arguments pass to Gradle, e.g. -PgoldenInputs=<dir> -PgoldenOut=<dir>.
import { spawnSync } from 'node:child_process';
import { copyFileSync, existsSync, mkdirSync } from 'node:fs';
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
// copied in before every run and never kept here: the included build resolves the same dependencies, by its hashes.
mkdirSync(resolve(here, 'gradle'), { recursive: true });
copyFileSync(resolve(engineJava, 'gradle', 'verification-metadata.xml'), resolve(here, 'gradle', 'verification-metadata.xml'));

const env = { ...process.env, ENGINE_JAVA: engineJava };
if (env.JAVA_HOME && !existsSync(env.JAVA_HOME)) delete env.JAVA_HOME;
const res = spawnSync(
  javaExe(env),
  gradleArgv(engineJava, ['-p', here, 'goldens', '--console=plain', ...process.argv.slice(2)], env),
  { cwd: here, env, stdio: 'inherit' },
);
process.exit(res.status ?? 1);
