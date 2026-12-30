# SPDX-License-Identifier: MIT OR Apache-2.0
"""Compare the deployed site with the artifact from the same workflow run."""
from concurrent.futures import ThreadPoolExecutor
from hashlib import sha256
import json
import sys
import time
from urllib.parse import quote
from urllib.request import urlopen


def verify(site, commit, digest, attempts=10):
    def fetch(name):
        url = site.rstrip("/") + "/" + quote(name) + "?v=" + commit[:7]
        with urlopen(url, timeout=15) as response:
            return response.read()

    def check(item):
        name, expected = item
        try:
            if sha256(fetch(name)).hexdigest() == expected:
                return None
            return f"{name} differs from the artifact"
        except OSError as exc:
            return f"{name} failed ({exc})"

    for attempt in range(attempts):
        try:
            raw = fetch("pages.json")
            if sha256(raw).hexdigest() != digest:
                raise ValueError("The live manifest differs from the artifact")
            manifest = json.loads(raw)
            if manifest["commit"] != commit or not manifest["pages"]:
                raise ValueError("Missing pages or incorrect commit")
            with ThreadPoolExecutor(max_workers=4) as pool:
                errors = list(filter(None, pool.map(check, manifest["pages"].items())))
            if not errors:
                print(f"Verified {len(manifest['pages'])} live pages for {commit}")
                return
            print(*errors, sep="\n", flush=True)
        except (OSError, ValueError) as exc:
            print(exc, flush=True)
        if attempt + 1 < attempts:
            time.sleep(15)
    raise SystemExit("The live site did not match the Pages build")


if __name__ == "__main__":
    verify(*sys.argv[1:])
