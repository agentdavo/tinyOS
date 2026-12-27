#!/usr/bin/env node
// SPDX-License-Identifier: MIT OR Apache-2.0
// Writes commit and date on the published pages, and the commit behind the address of every
// script, so that a browser never mixes an old script with a new page. pages.yml runs it on its
// copy of the site, never on the repository.
// Usage: node scripts/stamp_pages.js <site> <commit> <date, ISO>
"use strict";
const fs = require("fs"), path = require("path");
const [site, commit, date] = process.argv.slice(2);
if (!site || !/^[0-9a-f]{7,40}$/.test(commit || "") || isNaN(new Date(date))) { console.error("usage: stamp_pages.js <site> <commit> <date>"); process.exit(1); }
const v = commit.slice(0, 7), when = new Date(date).toISOString().slice(0, 16).replace("T", " ") + " UTC", dir = path.join(site, "machines");
const pages = [path.join(site, "index.html"), ...fs.readdirSync(dir).filter((f) => f.endsWith(".html")).map((f) => path.join(dir, f))];
let stamped = 0;
for (const f of pages) {
  const old = fs.readFileSync(f, "utf8");
  const text = old.replace(/(<script src="[^":?]+\.js)"/g, `$1?v=${v}"`)
    .replace(/(id="version"[^>]*) data-version="">[^<]*</, (m, a) => { ++stamped; return `${a} data-version="${v}">Version ${v}, ${when}.<`; });
  fs.writeFileSync(f, text);
}
if (stamped < 3) { console.error(`only ${stamped} pages have a place for the version`); process.exit(1); }
fs.writeFileSync(path.join(dir, "version.txt"), `${v} ${when}\n`);
console.log(`${stamped} pages are version ${v}, ${when}`);
