// SPDX-License-Identifier: MIT OR Apache-2.0
// Which commit a published page is from, and whether a newer one is online. The page's #version
// is filled in by scripts/stamp_pages.js when pages.yml publishes it; a local copy has none.
// Browsers keep a file from GitHub Pages for ten minutes, so an old page loads the new one itself.
"use strict";

(() => {
  const tag = document.getElementById("version"), mine = tag.dataset.version;
  if (!mine) return;
  let asked = 0;
  async function check(loading) {
    asked = Date.now();
    let online = "";
    try { const r = await fetch("version.txt", { cache: "no-store" }); if (r.ok) online = (await r.text()).trim().split(" ")[0]; } catch (e) { return; }      // offline: stay as it is
    if (!/^[0-9a-f]{7,40}$/.test(online) || online === mine) return;
    const url = new URL(location.href), tried = url.searchParams.get("v") === online;
    url.searchParams.set("v", online);
    if (loading && !tried) { location.replace(url); return; }
    // Later, a program may be running or typed in: the page leaves that to whoever uses it.
    if (tag.querySelector("a")) return;
    const a = document.createElement("a");
    a.href = url; a.textContent = "Load the newer version";
    a.addEventListener("click", () => { a.hash = location.hash; });                  // what is shown now, not when it was found
    tag.append(" ", a);
  }
  check(true);
  document.addEventListener("visibilitychange", () => { if (!document.hidden && Date.now() - asked > 600000) check(false); });
})();
