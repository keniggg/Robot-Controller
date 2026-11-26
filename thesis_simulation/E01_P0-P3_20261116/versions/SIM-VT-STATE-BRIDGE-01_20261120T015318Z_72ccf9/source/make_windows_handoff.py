#!/usr/bin/env python3
"""Create or verify a Windows evidence ZIP without running any research code."""
import argparse
import csv
import hashlib
import io
import json
import os
import re
import shutil
import stat
import unicodedata
import zipfile
from pathlib import Path, PurePosixPath

LIST_NAME = "文件清单.csv"
VERIFY_NAME = "ZIP校验.json"
FIELDS = ("path", "bytes", "sha256")
BLOCK = 1024 * 1024
DEVICE = re.compile(r"(CON|PRN|AUX|NUL|CONIN\$|CONOUT\$|COM[1-9¹²³]|LPT[1-9¹²³])$", re.I)
BAD = set('<>:"\\|?*')


def name_key(name):
    parts = name.split("/")
    if (not parts or any(
            not part or part in (".", "..") or part.endswith((" ", "."))
            or part != unicodedata.normalize("NFC", part)
            or any(c in BAD or ord(c) < 32 for c in part)
            or DEVICE.fullmatch(part.split(".")[0].rstrip(" "))
            or len(part.encode("utf-16-le")) // 2 > 255
            for part in parts)
            or len(name.encode("utf-16-le")) // 2 > 200):
        raise ValueError("not a safe relative Windows path: " + repr(name))
    return unicodedata.normalize("NFC", name).casefold()


def register(name, directory, namespace):
    parts = name.split("/")
    for i in range(1, len(parts) + 1):
        prefix = "/".join(parts[:i])
        key = name_key(prefix)
        obj = (prefix, directory or i < len(parts))
        old = namespace.setdefault(key, obj)
        if old != obj:
            raise ValueError("Windows member or directory collision: %r / %r" % (old, obj))


def digest(stream):
    h = hashlib.sha256()
    count = 0
    for chunk in iter(lambda: stream.read(BLOCK), b""):
        h.update(chunk)
        count += len(chunk)
    return count, h.hexdigest()


def file_digest(path):
    with path.open("rb") as handle:
        return digest(handle)


def paths(root, includes, excludes):
    for tokens in (includes, excludes):
        for name in tokens:
            name_key(name)
    excluded = set(excludes)

    def omit(name):
        return (any(name == item or name.startswith(item + "/") for item in excluded)
                or PurePosixPath(name).suffix.lower() in (".pyc", ".pyo")
                or any(p in ("__pycache__", ".git", ".pytest_cache", "pycache")
                       for p in name.split("/")))

    chosen, names = {}, {}
    stack = list(includes)
    while stack:
        name = stack.pop()
        key = name_key(name)
        if omit(name):
            continue
        rel = PurePosixPath(name)
        nodes = [root.joinpath(*rel.parts[:i]) for i in range(1, len(rel.parts) + 1)]
        if any(p.is_symlink() for p in nodes):
            raise ValueError("explicitly exclude symlink from Windows handoff: " + name)
        p = nodes[-1]
        register(name, p.is_dir(), names)
        if p.is_dir():
            if name == "handoff" or name.startswith("handoff/"):
                raise ValueError("handoff output must not include itself: " + name)
            stack.extend(item.relative_to(root).as_posix() for item in p.iterdir())
        elif p.is_file():
            if key == name_key(LIST_NAME):
                raise ValueError("reserved internal manifest: " + name)
            chosen[name] = p
        else:
            raise ValueError("missing source or non-regular file: " + name)
    if not chosen:
        raise ValueError("no selected source files")
    return {name: chosen[name] for name in sorted(chosen)}


def member(name):
    info = zipfile.ZipInfo(name, date_time=(1980, 1, 1, 0, 0, 0))
    info.compress_type = zipfile.ZIP_DEFLATED
    info.create_system = 0  # Windows/DOS; all evidence is regular files
    info.external_attr = 0x20
    return info


def list_bytes(entries):
    stream = io.StringIO(newline="")
    writer = csv.DictWriter(stream, FIELDS, lineterminator="\r\n")
    writer.writeheader()
    writer.writerows(entries)
    return stream.getvalue().encode("utf-8-sig")


def verify(zip_path, external_list=None, expected_sources=None):
    with zipfile.ZipFile(zip_path) as z:
        actual, seen, namespace = {}, set(), {}
        for info in z.infolist():
            name = info.filename
            key = name_key(name)
            kind = stat.S_IFMT(info.external_attr >> 16)
            if (key in seen or info.is_dir() or kind not in (0, stat.S_IFREG)
                    or info.flag_bits & 1):
                raise ValueError("invalid ZIP member: " + name)
            register(name, False, namespace)
            seen.add(key)
            actual[name] = info
        embedded = z.read(LIST_NAME)
        if external_list is not None and external_list.read_bytes() != embedded:
            raise ValueError("embedded and external CSV manifests differ")
        reader = csv.DictReader(io.StringIO(embedded.decode("utf-8-sig"), newline=""))
        if tuple(reader.fieldnames or ()) != FIELDS:
            raise ValueError("manifest header mismatch")
        entries = {}
        for row in reader:
            name = row["path"]
            name_key(name)
            if (not name or name in entries or name == LIST_NAME or name not in actual or None in row
                    or not re.fullmatch(r"[0-9a-f]{64}", row["sha256"] or "")
                    or not re.fullmatch(r"[0-9]+", row["bytes"] or "")):
                raise ValueError("invalid manifest row: " + repr(row))
            entries[name] = (int(row["bytes"]), row["sha256"])
        if set(actual) != set(entries) | {LIST_NAME}:
            raise ValueError("manifest and ZIP member list do not match")
        for name, expected in entries.items():
            with z.open(actual[name], "r") as handle:
                if digest(handle) != expected:
                    raise ValueError("ZIP data hash mismatch: " + name)
        if expected_sources is not None:
            if set(entries) != set(expected_sources):
                raise ValueError("manifest and source file list do not match")
            for name, p in expected_sources.items():
                if file_digest(p) != entries[name]:
                    raise ValueError("source file changed or differs from ZIP: " + name)
    n, sha = file_digest(zip_path)
    return {"file": zip_path.name, "bytes": n, "sha256": sha,
            "verified_member_count_including_manifest": len(actual),
            "verified_payload_files": len(entries),
            "manifest_file": LIST_NAME,
            "manifest_sha256": hashlib.sha256(embedded).hexdigest(),
            "payload_bytes": sum(nbytes for nbytes, _ in entries.values()),
            "source_readback_verified": expected_sources is not None}


def make(root, include, exclude):
    sources = paths(root, include, exclude)
    out = root / "handoff"
    if out.is_symlink():
        raise ValueError("handoff directory cannot be a symlink")
    out.mkdir(exist_ok=True)
    label = "Windows_手动交接_" + root.name + ".zip"
    name_key(label)
    zip_path = out / label
    listing = out / LIST_NAME
    receipt = out / VERIFY_NAME
    extras = [zip_path.with_name(zip_path.name + ".sha256")]
    if any(p.exists() or p.is_symlink() for p in [zip_path, listing, receipt] + extras):
        raise FileExistsError("handoff outputs already present")
    entries = []
    with zipfile.ZipFile(zip_path, "x", compression=zipfile.ZIP_DEFLATED) as z:
        for name, p in sources.items():
            n, h = file_digest(p)
            entries.append(dict(zip(FIELDS, (name, n, h))))
            # Carry true sizes to support ZIP64 if the caller intentionally adds
            # large data. ZipInfo keeps names and metadata deterministic.
            info = member(name)
            info.file_size = n
            with p.open("rb") as i, z.open(info, "w") as o:
                shutil.copyfileobj(i, o, BLOCK)
        embedded = list_bytes(entries)
        z.writestr(member(LIST_NAME), embedded)
    with listing.open("xb") as handle:
        handle.write(embedded)
    result = verify(zip_path, listing, sources)
    with extras[0].open("x", encoding="utf-8", newline="\n") as f:
        f.write(result["sha256"] + "  " + zip_path.name + "\n")
    with receipt.open("x", encoding="utf-8", newline="\n") as f:
        f.write(json.dumps(result, ensure_ascii=False, indent=2) + "\n")
        f.flush()
        os.fsync(f.fileno())
    return result


def main():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("--root", type=Path, default=Path("."))
    p.add_argument("--include", action="append", default=[], metavar="RELATIVE")
    p.add_argument("--exclude", action="append", default=[], metavar="RELATIVE")
    p.add_argument("--verify", type=Path, metavar="ZIP")
    p.add_argument("--external-list", type=Path, metavar="CSV")
    a = p.parse_args()
    if a.verify:
        if a.include or a.exclude:
            p.error("--verify does not use source selection")
        result = verify(a.verify, a.external_list)
    else:
        if not a.include:
            p.error("at least one explicit --include is required")
        if a.external_list:
            p.error("--external-list is for verification only")
        result = make(a.root.resolve(strict=True), a.include, a.exclude)
    print(json.dumps(result, ensure_ascii=False, indent=2))


if __name__ == "__main__":
    main()
