"""M17: build the release files into dist/.

    python3 scripts/release.py                     # every target this machine can build
    python3 scripts/release.py --targets linux-x86_64,linux-aarch64
    python3 scripts/release.py --list               # which targets, and why one is skipped

For every C target: configure in build-release/<target> (Release, warnings are errors), build, run
the unit tests (directly, or under qemu for aarch64; a QNX build is tested on the Pi instead),
install into a folder with the run script and the docs, and pack it as
fusion-fault-lab-<version>-<target>.tar.gz. Then the Python wheel, and SHA256SUMS over everything.

The same script runs in .github/workflows/release.yml when a tag v<version> is pushed, so a
release on GitHub is built exactly the way it is built here.
"""
from __future__ import annotations

import argparse
import hashlib
import os
import pathlib
import re
import shutil
import subprocess
import sys
import tarfile

ROOT = pathlib.Path(__file__).resolve().parents[1]
DIST = ROOT / "dist"
WORK = ROOT / "build-release"
DOCS = ["README.md", "CHANGELOG.md", "docs/cluster_rules.md", "docs/can_messages.md", "docs/qnx_pi.md"]


def version() -> str:
    text = (ROOT / "src" / "fusionlab" / "__init__.py").read_text(encoding="utf-8")
    return re.search(r'__version__ = "([^"]+)"', text).group(1)


def targets() -> dict[str, dict]:
    """name -> {toolchain, available, why, test}"""
    t = {"linux-x86_64": {"toolchain": None, "test": "native"}}
    t["linux-aarch64"] = {"toolchain": ROOT / "target/cmake/linux-aarch64.cmake", "test": "qemu"}
    t["qnx800-aarch64le"] = {"toolchain": ROOT / "target/cmake/qnx800-aarch64le.cmake", "test": "on the Pi"}
    import platform
    native_ok = sys.platform.startswith("linux") and platform.machine() in ("x86_64", "AMD64")
    t["linux-x86_64"].update(available=native_ok, why="" if native_ok else "not an x86_64 Linux machine")
    a64 = shutil.which("aarch64-linux-gnu-gcc")
    t["linux-aarch64"].update(available=bool(a64), why="" if a64 else "aarch64-linux-gnu-gcc not installed")
    if not shutil.which("qemu-aarch64"):
        t["linux-aarch64"]["test"] = "none (qemu-aarch64 not installed)"
    qnx = shutil.which("qcc") and os.environ.get("QNX_TARGET")
    t["qnx800-aarch64le"].update(available=bool(qnx), why="" if qnx else "QNX SDP not loaded (source qnxsdp-env.sh)")
    return t


def run(cmd: list[str], **kw) -> None:
    print("  $", " ".join(str(c) for c in cmd), flush=True)
    subprocess.run([str(c) for c in cmd], check=True, **kw)


def build_target(name: str, spec: dict, ver: str, skip_tests: bool) -> pathlib.Path:
    print(f"== {name}")
    bdir = WORK / name
    if bdir.exists():
        shutil.rmtree(bdir)
    cfg = ["cmake", "-S", ROOT / "target", "-B", bdir, "-DCMAKE_BUILD_TYPE=Release", "-DWERROR=ON"]
    if spec["toolchain"]:
        cfg.append(f"-DCMAKE_TOOLCHAIN_FILE={spec['toolchain']}")
    run(cfg, stdout=subprocess.DEVNULL)
    run(["cmake", "--build", bdir, "-j", str(os.cpu_count() or 2)], stdout=subprocess.DEVNULL)
    if not skip_tests and spec["test"] in ("native", "qemu"):
        run(["ctest", "--test-dir", bdir, "--output-on-failure"])
    pkg = f"fusion-fault-lab-{ver}-{name}"
    stage = WORK / "stage" / pkg
    if stage.exists():
        shutil.rmtree(stage)
    run(["cmake", "--install", bdir, "--prefix", stage], stdout=subprocess.DEVNULL)
    shutil.copy2(ROOT / "scripts/pi/run_target.sh", stage / "bin" / "run_target.sh")
    shutil.copy2(ROOT / "tests/can_vectors.txt", stage / "bin" / "can_vectors.txt")
    for d in DOCS:
        if (ROOT / d).exists():
            (stage / d).parent.mkdir(parents=True, exist_ok=True)
            shutil.copy2(ROOT / d, stage / d)
    (stage / "BUILD_INFO.txt").write_text(
        f"fusion-fault-lab {ver}\ntarget {name}\ntests: {'skipped' if skip_tests else spec['test']}\n"
        f"git {git_rev()}\n", encoding="utf-8")
    DIST.mkdir(exist_ok=True)
    out = DIST / f"{pkg}.tar.gz"
    with tarfile.open(out, "w:gz") as tar:
        tar.add(stage, arcname=pkg)
    print(f"  -> {rel(out)}")
    return out


def rel(p: pathlib.Path) -> str:
    try:
        return str(p.relative_to(ROOT))
    except ValueError:
        return str(p)


def git_rev() -> str:
    try:
        return subprocess.run(["git", "rev-parse", "--short", "HEAD"], cwd=ROOT, capture_output=True,
                              text=True, check=True).stdout.strip()
    except (OSError, subprocess.CalledProcessError):
        return "unknown"


def build_wheel() -> list[pathlib.Path]:
    print("== python wheel")
    DIST.mkdir(exist_ok=True)
    before = set(DIST.glob("*.whl"))
    run([sys.executable, "-m", "pip", "wheel", ROOT, "--no-deps", "--no-build-isolation", "-w", DIST, "-q"])
    return sorted(set(DIST.glob("*.whl")) - before) or sorted(DIST.glob("fusionlab-*.whl"))


def sha256sums(files: list[pathlib.Path]) -> pathlib.Path:
    lines = []
    for f in sorted(files):
        h = hashlib.sha256(f.read_bytes()).hexdigest()
        lines.append(f"{h}  {f.name}")
    out = DIST / "SHA256SUMS"
    out.write_text("\n".join(lines) + "\n", encoding="utf-8")
    return out


def main(argv=None) -> int:
    ap = argparse.ArgumentParser(prog="scripts/release.py", description=__doc__.split("\n\n")[0])
    ap.add_argument("--targets", default="", help="comma-separated; default: every available target")
    ap.add_argument("--list", action="store_true", help="show the targets and stop")
    ap.add_argument("--no-wheel", action="store_true")
    ap.add_argument("--skip-tests", action="store_true")
    a = ap.parse_args(argv)
    ver, ts = version(), targets()
    if a.list:
        for n, s in ts.items():
            print(f"{n:18s} {'yes' if s['available'] else 'no ':3s}  tests: {s['test']:12s} {s['why']}")
        return 0
    wanted = [t.strip() for t in a.targets.split(",") if t.strip()] or [n for n, s in ts.items() if s["available"]]
    for n in wanted:
        if n not in ts:
            print(f"unknown target {n}; known: {', '.join(ts)}")
            return 2
        if not ts[n]["available"]:
            print(f"cannot build {n}: {ts[n]['why']}")
            return 2
    if DIST.exists():
        for old in DIST.glob(f"*{ver}*"):
            old.unlink()
    files = [build_target(n, ts[n], ver, a.skip_tests) for n in wanted]
    if not a.no_wheel:
        files += build_wheel()
    sums = sha256sums(files)
    print(f"== {ver}: {len(files)} files + {sums.name} in {rel(DIST)}/")
    for f in files:
        print(f"  {f.name}  {f.stat().st_size / 1024:.0f} kB")
    return 0


if __name__ == "__main__":
    sys.exit(main())
