"""M17: the release. One version everywhere, toolchain files that say what they must, release builds
that are complete. The cross-compiler tests skip themselves when the compiler is not installed."""
import json
import pathlib
import re
import shutil
import subprocess
import sys
import tarfile

import pytest

import fusionlab

ROOT = pathlib.Path(__file__).resolve().parents[1]
VERSION = fusionlab.__version__


def test_one_version_everywhere():
    assert re.fullmatch(r"\d+\.\d+\.\d+", VERSION)
    toml = (ROOT / "pyproject.toml").read_text(encoding="utf-8")
    assert re.search(rf'^version = "{re.escape(VERSION)}"', toml, re.M), "pyproject.toml"
    h = (ROOT / "target/include/version.h").read_text(encoding="utf-8")
    assert f'#define FC_VERSION "{VERSION}"' in h, "target/include/version.h"
    cm = (ROOT / "target/CMakeLists.txt").read_text(encoding="utf-8")
    assert f"VERSION {VERSION}" in cm, "project() in target/CMakeLists.txt"
    first = next(l for l in (ROOT / "CHANGELOG.md").read_text(encoding="utf-8").splitlines() if l.startswith("## "))
    assert first.startswith(f"## {VERSION} "), f"the newest CHANGELOG entry is {first!r}"


def test_backend_reports_the_release_version():
    pytest.importorskip("fastapi")
    from fusionlab.backend import VERSION as backend_version
    assert backend_version == VERSION


def test_qnx_toolchain_file_says_what_cmake_needs():
    t = (ROOT / "target/cmake/qnx800-aarch64le.cmake").read_text(encoding="utf-8")
    for line in ("set(CMAKE_SYSTEM_NAME QNX)", "set(CMAKE_SYSTEM_PROCESSOR aarch64)", "set(CMAKE_C_COMPILER qcc)",
                 "set(arch gcc_ntoaarch64le)", "set(CMAKE_C_COMPILER_TARGET ${arch})", "set(CMAKE_SYSROOT $ENV{QNX_TARGET})"):
        assert line in t, line
    assert "FATAL_ERROR" in t, "a missing SDP environment must stop the configure step with a clear message"


def test_documented_cmake_commands_use_absolute_toolchain_paths():
    # cmake resolves a relative CMAKE_TOOLCHAIN_FILE from the build folder: the docs must use $PWD/...
    for f in ["docs/qnx_pi.md", "README.md", "target/CMakeLists.txt", *map(str, (ROOT / "target/cmake").glob("*.cmake")),
              "scripts/pi/deploy.sh"]:
        text = (ROOT / f).read_text(encoding="utf-8")
        for m in re.finditer(r"CMAKE_TOOLCHAIN_FILE=(\S+)", text):
            assert m.group(1).startswith(("$PWD/", "${", "{")), f"{f}: relative toolchain path {m.group(1)}"


def test_pi_scripts_are_valid_sh():
    sh = shutil.which("sh")
    if not sh or sys.platform == "win32":
        pytest.skip("no POSIX sh")
    for f in ("scripts/pi/run_target.sh", "scripts/pi/deploy.sh"):
        r = subprocess.run([sh, "-n", str(ROOT / f)], capture_output=True, text=True)
        assert r.returncode == 0, f"{f}: {r.stderr}"


def test_release_list_runs():
    r = subprocess.run([sys.executable, str(ROOT / "scripts/release.py"), "--list"], capture_output=True, text=True)
    assert r.returncode == 0, r.stderr
    for name in ("linux-x86_64", "linux-aarch64", "qnx800-aarch64le"):
        assert name in r.stdout


@pytest.mark.skipif(not sys.platform.startswith("linux") or not shutil.which("cmake"), reason="needs Linux + cmake")
def test_release_package_is_complete(tmp_path, monkeypatch):
    sys.path.insert(0, str(ROOT / "scripts"))
    import release
    monkeypatch.setattr(release, "DIST", tmp_path / "dist")
    monkeypatch.setattr(release, "WORK", tmp_path / "work")
    spec = release.targets()["linux-x86_64"]
    if not spec["available"]:
        pytest.skip(spec["why"])
    out = release.build_target("linux-x86_64", spec, VERSION, skip_tests=False)
    with tarfile.open(out) as tar:
        names = set(tar.getnames())
    top = f"fusion-fault-lab-{VERSION}-linux-x86_64"
    for f in ("bin/cluster_core", "bin/nav", "bin/display_term", "bin/unit_tests", "bin/run_target.sh",
              "bin/can_vectors.txt", "README.md", "CHANGELOG.md", "docs/qnx_pi.md", "docs/cluster_rules.md", "BUILD_INFO.txt"):
        assert f"{top}/{f}" in names, f
    sums = release.sha256sums([out])
    assert sums.read_text().split()[1] == out.name


def _aarch64_build(tmp_path):
    if not (shutil.which("aarch64-linux-gnu-gcc") and shutil.which("qemu-aarch64") and shutil.which("cmake")):
        pytest.skip("needs aarch64-linux-gnu-gcc, qemu-aarch64 and cmake")
    b = tmp_path / "a64"
    subprocess.run(["cmake", "-S", str(ROOT / "target"), "-B", str(b), "-DCMAKE_BUILD_TYPE=Release",
                    f"-DCMAKE_TOOLCHAIN_FILE={ROOT / 'target/cmake/linux-aarch64.cmake'}"], check=True, capture_output=True)
    subprocess.run(["cmake", "--build", str(b), "-j", "2"], check=True, capture_output=True)
    return b


def test_aarch64_build_passes_its_tests_under_qemu(tmp_path):
    b = _aarch64_build(tmp_path)
    assert "ARM aarch64" in subprocess.run(["file", str(b / "cluster_core")], capture_output=True, text=True).stdout \
        if shutil.which("file") else True
    r = subprocess.run(["ctest", "--test-dir", str(b), "--output-on-failure"], capture_output=True, text=True)
    assert r.returncode == 0, r.stdout[-2000:]
    assert "100% tests passed" in r.stdout


def test_c_nav_is_bit_identical_on_arm64_and_this_cpu(tmp_path):
    native = ROOT / "target/build/nav_replay"
    if not native.exists():
        pytest.skip("native nav_replay not built")
    b = _aarch64_build(tmp_path)
    sys.path.insert(0, str(ROOT / "tests"))
    import test_parity as tp
    from fusionlab.sim import SimConfig, simulate
    inp = tp.replay_input(simulate(SimConfig(seed=tp.SEED)), True)
    a = subprocess.run([str(native)], input=inp, capture_output=True, text=True, check=True).stdout
    q = subprocess.run(["qemu-aarch64", "-L", "/usr/aarch64-linux-gnu", str(b / "nav_replay")],
                       input=inp, capture_output=True, text=True, check=True).stdout
    assert len(a.splitlines()) > 10000
    assert a == q, "the C filter gives different numbers on ARM64 than on this CPU"
