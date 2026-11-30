"""Download pinned B601-RS hardware references; never access robot hardware."""

import argparse
from concurrent.futures import ThreadPoolExecutor
import hashlib
import json
from pathlib import Path, PurePosixPath
import tempfile
import urllib.parse
import urllib.request


ROOT = Path(__file__).resolve().parents[1] / "docs/cad/rebot-b601-rs"


def verified(path, entry):
    if not path.is_file() or path.stat().st_size != entry["size"]:
        return False
    digest = hashlib.sha1(f"blob {entry['size']}\0".encode())
    with path.open("rb") as stream:
        for chunk in iter(lambda: stream.read(1024 * 1024), b""):
            digest.update(chunk)
    return digest.hexdigest() == entry["git_blob_sha1"]


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--verify-only", action="store_true", help="Check all files without network access")
    args = parser.parse_args()
    manifest = json.loads((ROOT / "SOURCE.json").read_text())
    base = f"https://raw.githubusercontent.com/Seeed-Projects/reBot-DevArm/{manifest['commit']}/"

    def fetch(entry):
        relative = PurePosixPath(entry["local_path"])
        if relative.is_absolute() or ".." in relative.parts or relative.parts[0] != "source":
            raise ValueError(f"Unsafe manifest path: {relative}")
        target = ROOT / relative
        if verified(target, entry):
            return "verified"
        if target.exists():
            raise RuntimeError(f"Existing file differs from upstream; preserve/review it before retrying: {target}")
        if args.verify_only:
            raise RuntimeError(f"Missing file: {target}")
        target.parent.mkdir(parents=True, exist_ok=True)
        temporary = None
        try:
            url = base + urllib.parse.quote(entry["upstream_path"])
            with urllib.request.urlopen(url, timeout=120) as response, tempfile.NamedTemporaryFile(
                dir=target.parent, prefix=".download-", delete=False
            ) as stream:
                temporary = Path(stream.name)
                for chunk in iter(lambda: response.read(1024 * 1024), b""):
                    stream.write(chunk)
            if not verified(temporary, entry):
                raise RuntimeError(f"Downloaded size/hash mismatch: {relative}")
            # Exclusive creation prevents overwriting a file created during download.
            target.hardlink_to(temporary)
            return "downloaded"
        finally:
            if temporary is not None:
                temporary.unlink(missing_ok=True)

    with ThreadPoolExecutor(max_workers=4) as pool:
        results = list(pool.map(fetch, manifest["files"]))
    print(f"Verified {len(results)} files; downloaded {results.count('downloaded')}; "
          f"{sum(entry['size'] for entry in manifest['files']):,} bytes total.")


if __name__ == "__main__":
    main()
