#!/usr/bin/env node
/**
 * Builds a zero-dependency Single Executable Application (SEA) for STM32 360 Sound Radar.
 * Bundles webapp/server.mjs + all HTML/CSS/JS/JSON assets into one standalone binary.
 *
 * Usage:
 *   node scripts/build-standalone.mjs
 */
import fs from "node:fs";
import path from "node:path";
import { execFileSync } from "node:child_process";

const ROOT = process.cwd();
const WEBAPP_DIR = path.join(ROOT, "webapp");
const DIST_DIR = path.join(ROOT, "dist");
fs.mkdirSync(DIST_DIR, { recursive: true });

// 1. Collect all static webapp assets as base64
const assets = {};
function walk(dir) {
  for (const ent of fs.readdirSync(dir, { withFileTypes: true })) {
    const full = path.join(dir, ent.name);
    if (ent.isDirectory()) {
      if (ent.name !== "node_modules") walk(full);
      continue;
    }
    const rel = path.relative(WEBAPP_DIR, full).replace(/\\/g, "/");
    if (rel === "server.mjs") continue;
    assets[rel] = fs.readFileSync(full).toString("base64");
  }
}
walk(WEBAPP_DIR);

// 2. Transform server.mjs ESM node:* imports to CJS for Node SEA
let serverSrc = fs.readFileSync(path.join(WEBAPP_DIR, "server.mjs"), "utf8");
serverSrc = serverSrc.replace(/^#![^\n]*\n/, "");
serverSrc = serverSrc.replace(
  /^import\s+\{([^}]+)\}\s+from\s+"(node:[^"]+)";/gm,
  (_, names, mod) => `const {${names}} = require("${mod}");`
);
serverSrc = serverSrc.replace(
  /^import\s+(\w+)\s+from\s+"(node:[^"]+)";/gm,
  (_, name, mod) => `const ${name} = require("${mod}");`
);
serverSrc = serverSrc.replace(/import\.meta\.url/g, '""');

const bundlePath = path.join(DIST_DIR, "bundle.cjs");
const bundleSrc = [
  '"use strict";',
  `globalThis.__EMBEDDED_ASSETS__ = ${JSON.stringify(assets)};`,
  serverSrc,
].join("\n");
fs.writeFileSync(bundlePath, bundleSrc, "utf8");

// 3. Build SEA executable via Node --build-sea
const isWinTarget = process.platform === "win32" || process.argv.includes("--win");
const outName = isWinTarget ? "stm32-sound-radar-win-x64.exe" : "stm32-sound-radar-linux-x64";
const outPath = path.join(DIST_DIR, outName);
const seaConfigPath = path.join(DIST_DIR, "sea-config.json");

const seaConfig = {
  main: bundlePath,
  output: outPath,
  disableExperimentalSEAWarning: true,
  useSnapshot: false,
  useCodeCache: false,
};
fs.writeFileSync(seaConfigPath, JSON.stringify(seaConfig, null, 2), "utf8");

console.log(`Bundled ${Object.keys(assets).length} web assets into ${bundlePath}`);
execFileSync(process.execPath, [`--build-sea=${seaConfigPath}`], { stdio: "inherit" });
if (!isWinTarget) fs.chmodSync(outPath, 0o755);
console.log(`Built standalone executable: ${outPath}`);
