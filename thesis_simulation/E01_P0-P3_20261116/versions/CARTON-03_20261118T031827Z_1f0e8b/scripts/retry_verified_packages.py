"""Fetch the resolver-selected LabelMe packages and verify PyPI SHA256."""
import argparse
from concurrent.futures import ThreadPoolExecutor, as_completed
from datetime import datetime, timezone
import json
from pathlib import Path
import re
import shutil
import time
from urllib.parse import quote, urlparse
from urllib.request import urlopen
from urllib.error import URLError

from prepare_stage_a import hash_file, require_root, write_json


def job(package, version, filename, links, staging):
    endpoint = "https://pypi.org/pypi/" + quote(package) + "/" + quote(version) + "/json"
    with urlopen(endpoint, timeout=20) as response:
        files = json.load(response)["urls"]
    matches = [r for r in files if not r["yanked"] and r["filename"] == filename]
    if len(matches) != 1:
        raise ValueError(f"Cannot bind {filename} to PyPI release")
    record = matches[0]
    digest = record["digests"]["sha256"]
    url = record["url"]
    if urlparse(url).hostname != "files.pythonhosted.org" or not url.startswith("https://"):
        raise ValueError("Unexpected artifact URL")
    target = staging / filename
    if target.is_file() and hash_file(target) == digest:
        return {"filename": filename, "sha256":digest, "bytes":record["size"], "url":url}
    partial = staging / (filename + ".partial")
    candidates = [p for p in links.glob("*/"+filename) if p.stat().st_size == record["size"]]
    for candidate in candidates:
        if hash_file(candidate) == digest:
            shutil.copyfile(candidate, partial)
            break
    else:
        with urlopen(url, timeout=45) as response, partial.open("wb") as file:
            shutil.copyfileobj(response, file, 1024 * 1024)
    if partial.stat().st_size != record["size"] or hash_file(partial) != digest:
        raise ValueError(f"Package download integrity failed {filename}")
    partial.rename(target)
    return {"filename":filename, "sha256":digest, "bytes":record["size"], "url":url}


def fetch_with_retry(package, version, filename, links, staging):
    for attempt in range(4):
        try:
            return job(package, version, filename, links, staging)
        except (OSError, URLError, ValueError) as exc:
            if attempt == 3:
                raise RuntimeError(f"{filename}: {exc}") from exc
            time.sleep(1 + attempt)


def main(root):
    require_root(root)
    staging = root/"environment/wheelhouse"
    staging.mkdir(exist_ok=True)
    log = (root/"logs/labelme_install.log").read_text(encoding="utf-8")
    names = set(re.findall(r"Downloading (\S+\.whl)\.metadata", log))
    if len(names) < 20:
        raise ValueError(f"Resolver did not complete its candidate list: {len(names)}")
    jobs=[(*n.split("-")[:2],n) for n in names]
    jobs += [("labelme","5.5.0","labelme-5.5.0.tar.gz"),("imgviz","1.7.5","imgviz-1.7.5.tar.gz")]
    with ThreadPoolExecutor(max_workers=8) as pool:
        future = [pool.submit(fetch_with_retry,p,v,file,root/"environment/pip_tmp",staging)
                  for p,v,file in sorted(jobs,key=lambda j:(j[0].lower() not in {"scipy","numpy","scikit_image","onnxruntime"}, j[0]))]
        results = []
        errors = []
        for task in as_completed(future):
            try:
                r = task.result()
                results.append(r)
                print(r["filename"],r["bytes"],flush=True)
            except Exception as error:
                errors.append(str(error))
                print(str(error),flush=True)
    if errors:
        raise RuntimeError(errors)
    write_json(root/"environment/wheelhouse_manifest.json",{"metadata_authority":"https://pypi.org",
        "checked_utc":datetime.now(timezone.utc).isoformat(), "files":sorted(results, key=lambda rec: rec["filename"])})


if __name__ == "__main__":
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument("--root", type=Path, required=True)
    main(p.parse_args().root.resolve(strict=True))
