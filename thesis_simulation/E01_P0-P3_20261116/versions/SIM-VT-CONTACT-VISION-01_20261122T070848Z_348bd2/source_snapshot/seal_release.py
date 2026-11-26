"""Seal the offline comparison and independently extract and verify both deliverables."""
import csv
import hashlib
import io
import json
from pathlib import Path
import shutil
import tempfile
import zipfile

from make_windows_handoff import file_digest, list_bytes, member, name_key, verify

ROOT = Path(__file__).resolve().parents[1]
OUT = ROOT / "handoff"

def save_receipt(path, value):
    with path.open("x", encoding="utf-8") as stream:
        json.dump(value, stream, ensure_ascii=False, indent=2)
        stream.write("\n")

def package(label, manifest, names):
    bundle = OUT / (label + "_" + ROOT.name + ".zip")
    listing = OUT / manifest
    entries = []
    identities = set()
    with zipfile.ZipFile(bundle, "x", allowZip64=True) as archive:
        for name in names:
            key = name_key(name)
            if key in identities:
                raise ValueError(name)
            identities.add(key)
            count, digest = file_digest(ROOT / name)
            entries.append(dict(path=name, bytes=count, sha256=digest))
            info = member(name)
            info.file_size = count
            with (ROOT / name).open("rb") as src, archive.open(info, "w") as target:
                shutil.copyfileobj(src, target, 1024 * 1024)
        embedded = list_bytes(entries)
        archive.writestr(member("文件清单.csv"), embedded)
    listing.write_bytes(embedded)
    receipt = verify(bundle, listing)
    with tempfile.TemporaryDirectory(dir=OUT) as temp:
        dest = Path(temp)
        with zipfile.ZipFile(bundle) as archive:
            archive.extractall(dest)
        assert (dest / "文件清单.csv").read_bytes() == embedded
        for row in entries:
            actual = file_digest(dest / row["path"])
            assert actual == (row["bytes"], row["sha256"]), row["path"]
        assert (dest / "results/验收结论.json").read_bytes() == (ROOT / "results/验收结论.json").read_bytes()
        from verify_review import verify as science_readback
        receipt["scientific_readback"] = science_readback(dest)
    receipt["independent_extraction"] = "PASS"
    receipt["verified_on"] = "Ubuntu SSD"
    bundle.with_suffix(".zip.sha256").write_text(receipt["sha256"]+"  "+bundle.name+"\n", encoding="utf-8")
    return receipt

def main():
    assert not any(OUT.iterdir())
    files = sorted(p.relative_to(ROOT).as_posix() for p in ROOT.rglob("*")
                   if p.is_file() and not p.is_symlink() and p.parts[:len(OUT.parts)] != OUT.parts
                   and not set(p.parts) & {"__pycache__", ".cache", "runtime"} and p.suffix != ".pyc"
                   and p.name != "SHA256SUMS")
    full = package("Windows_手动交接", "文件清单.csv", files)
    essential = set(n for n in files if n.startswith("reports/") or n.startswith("configs/") or n in {
        "README_Windows手动交接.md", "experiment_manifest.json","audit/paired_prediction_seal.json",
        "results/验收结论.json","results/paired_summary.json","results/contact13.csv","results/key32.csv"})
    for n in files:
        p = ROOT / n
        if n.startswith(("results/","audit/","tactile_alignment/","anchor_events/")) and p.stat().st_size <= 60000 and p.suffix in (".json",".csv"):
            essential.add(n)
        if n.startswith("source_snapshot/") and p.parent == ROOT / "source_snapshot" and p.suffix==".py" and p.stat().st_size<150000:
            essential.add(n)
    # Fit extra plots only while preserving the strict decimal-byte limit.
    def cost(n):
        import zlib
        return len(zlib.compress((ROOT/n).read_bytes(),6))+3*len(n.encode())+512
    projected = 30000 + sum(map(cost,essential))
    for n in files:
        if n.startswith("figures/thesis_png/") or n.startswith("figures/numerical_sources/"):
            extra=cost(n)
            if projected+extra<4900000:
                projected+=extra
                essential.add(n)
    small = package("CHAT_REVIEW", "CHAT_REVIEW_文件清单.csv", sorted(essential))
    assert small["bytes"] <= 5000000
    save_receipt(OUT/"双包独立解压回执.json", {"full":full,"chat_review":small})
    paths=[ROOT/name for name in files]+sorted(p for p in OUT.iterdir() if p.is_file())
    checks=ROOT/"SHA256SUMS"
    with checks.open("x",encoding="utf-8") as stream:
        for p in paths:
            stream.write(file_digest(p)[1]+"  "+p.relative_to(ROOT).as_posix()+"\n")
    for line in checks.read_text().splitlines():
        digest, name=line.split("  ",1)
        assert file_digest(ROOT/name)[1] == digest, name
    print(json.dumps(dict(verified=len(paths),full=full,small=small),ensure_ascii=False))

if __name__ == "__main__":
    main()
