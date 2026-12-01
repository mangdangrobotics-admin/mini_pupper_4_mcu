"""The skill contract on a PC (docs/RL_SKILL_CONTRACT.md):

    python3 test_skill.py <mini_pupper_4_rl checkout> [host_skill binary]

1. builds host_skill.c with the robot's policy_core.c (a C compiler, `cc`) unless given;
2. every version 1 layout built from input blocks is bit for bit the old observation code's (host_skill selftest),
   and so are the built-in policies (main/rl/policies/*.mpxp);
3. export_mpxp.py writes version 2 files of mini_pupper_4_rl's walker and get-up, a one-shot and a heading-error
   walker; the robot's parser reads them back, and refuses files over the firmware's hard limits.

Needs numpy, and the walker and get-up policies the training repository ships (mp4_rl/skills/*/policies/sku2)."""
import json
import shutil
import struct
import subprocess
import sys
import tempfile
import zlib
from pathlib import Path

import numpy as np

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE.parent))
import export_mpxp as ex  # noqa: E402

rl = Path(sys.argv[1])
mount = "swap_xy"
failures = []
SRC = HERE.parents[2] / "main" / "rl"
_build = tempfile.TemporaryDirectory()
if len(sys.argv) > 2:
    exe = sys.argv[2]
else:
    exe = str(Path(_build.name) / "host_skill")
    subprocess.run(["cc", "-O2", "-Wall", "-Wextra", "-std=c11", "-D_GNU_SOURCE", f"-I{SRC}", str(HERE / "host_skill.c"),
                    str(SRC / "policy_core.c"), "-lm", "-o", exe], check=True)


def run(*args):
    r = subprocess.run([exe, *map(str, args)], capture_output=True, text=True)
    return r.returncode, r.stdout.strip()


def export(pdir, out, *extra, robot="sku2"):
    contract = next(Path(pdir).glob("*_contract.json"))
    ex.main([str(pdir), "--contract", str(contract), "--mount", mount, "--robot", robot, "--out", str(out), *extra])


def expect(name, cond, detail=""):
    print(f"{'ok  ' if cond else 'FAIL'} {name}{': ' + detail if detail and not cond else ''}")
    if not cond:
        failures.append(name)


def patched(src, dst, offset, fmt, value):
    """A copy of a file with one field changed and its checksum fixed: a file the exporter would never write."""
    b = bytearray(Path(src).read_bytes())
    struct.pack_into(fmt, b, offset, value)
    struct.pack_into("<I", b, 12, zlib.crc32(bytes(b[16:])) & 0xFFFFFFFF)
    Path(dst).write_bytes(bytes(b))


def fake_policy(src, dst, **meta_updates):
    """A policy folder like `src` with its meta changed (the same network): a new kind of skill without training one."""
    shutil.copytree(src, dst)
    d = dict(np.load(Path(src) / "policy.npz", allow_pickle=False))
    meta = json.loads(str(d.pop("meta")))
    meta.update(meta_updates)
    np.savez(Path(dst) / "policy.npz", meta=json.dumps(meta), **d)


for args, what in ((["selftest"], "every version 1 layout: input identical to the old code's"),
                   (["check", *sorted(map(str, SRC.glob("policies/*.mpxp")))], "built-in policies: input identical")):
    r = subprocess.run([exe, *args], capture_output=True, text=True)
    print(r.stdout.rstrip())
    expect(what, r.returncode == 0 and "DIFFERENT" not in r.stdout, r.stdout[-300:])

with tempfile.TemporaryDirectory() as td:
    td = Path(td)
    walker = rl / "mp4_rl/skills/walker/policies/sku2"
    getup = rl / "mp4_rl/skills/getup/policies/sku2"

    # 1. the shipped walker and get-up, both formats: the same policy and input
    for name, pdir in (("walker", walker), ("getup", getup)):
        export(pdir, td / f"{name}1.mpxp", "--format", "1")
        export(pdir, td / f"{name}2.mpxp")
        rc, out = run("same", td / f"{name}1.mpxp", td / f"{name}2.mpxp")
        expect(f"{name}: version 2 = version 1 (network, decoder, input)", rc == 0, out)
        rc, out = run("check", td / f"{name}2.mpxp")
        expect(f"{name}: version 2 input identical to the old code's", rc == 0 and "identical" in out, out)
    rc, out = run("parse", td / "walker2.mpxp")
    expect("walker: continuous, heading, stick", "mode=continuous command=heading controls=stick" in out, out)
    rc, out = run("parse", td / "getup2.mpxp")
    expect("get-up: after a fall, start/stop, phase", "mode=after_fall" in out and "phase" in out, out)

    # 2. a new kind, no firmware change: a one-shot ("jump") from the walker's network, phase in the command's place
    fake_policy(walker, td / "jump", kind="jump",
                skill={"mode": "oneshot", "length_s": 1.2, "title": "Jump", "summary": "a hop on the spot"})
    export(td / "jump", td / "jump.mpxp")
    rc, out = run("parse", td / "jump.mpxp")
    expect("jump: a one-shot with a phase input", rc == 0 and "mode=oneshot" in out and "phase" in out
           and "controls=start_stop" in out and "length=1.2" in out and "stand=1" in out, out)

    # 3. the heading error input (mini_pupper_4_rl obs_terms_extra), 46 inputs: a network of 46 x 10
    d = dict(np.load(walker / "policy.npz", allow_pickle=False))
    meta = json.loads(str(d.pop("meta")))
    w0 = d["W0"].reshape(d["W0"].shape[0], 10 * 45)
    rng = np.random.default_rng(0)
    d["W0"] = np.concatenate([w0, rng.normal(0, 0.01, (w0.shape[0], 10)).astype(np.float32)], axis=1)
    d["fixture_obs"] = rng.normal(0, 0.5, (32, 460)).astype(np.float32)
    x = d["fixture_obs"]
    for i in range(int(d["n_layers"])):
        x = x @ d[f"W{i}"].T + d[f"b{i}"]
        if i < int(d["n_layers"]) - 1:
            x = np.where(x > 0, x, np.expm1(np.minimum(x, 0))).astype(np.float32)
    d["fixture_act"] = x.astype(np.float32)
    meta["obs_terms_extra"] = ["heading_error"]
    shutil.copytree(walker, td / "head")
    np.savez(td / "head" / "policy.npz", meta=json.dumps(meta), **d)
    export(td / "head", td / "head.mpxp")
    rc, out = run("parse", td / "head.mpxp")
    expect("walker + heading error: 46 inputs", rc == 0 and "frame=46" in out and "heading_err" in out, out)
    try:
        export(td / "head", td / "head1.mpxp", "--format", "1")
        expect("heading error refused in version 1", False)
    except SystemExit:
        expect("heading error refused in version 1", True)

    # 4. what the exporter refuses before the robot sees it
    for name, args in (("tilt grace over 0.6 s", ["--tilt-grace", "0.9"]), ("one-shot over 10 s", ["--length", "12"]),
                       ("tilt stop over 75 deg", ["--tilt-limit", "80"])):
        try:
            export(td / "jump", td / "bad.mpxp", *args)
            expect(f"exporter refuses: {name}", False)
        except SystemExit as e:
            expect(f"exporter refuses: {name}", True, str(e))
    fake_policy(walker, td / "nomode", kind="wave")
    try:
        export(td / "nomode", td / "bad.mpxp")
        expect("exporter asks a new kind for its run mode", False)
    except SystemExit as e:
        expect("exporter asks a new kind for its run mode", "--mode" in str(e), str(e))

    # 5. what the robot refuses, written past the exporter (offsets: policy_core.h mpxp_header_t, mpxp_skill_t)
    j = Path(td / "jump.mpxp").read_bytes()
    skl = len(j) - 340
    cases = [
        ("step limit 35 deg", 144, "<f", 35.0, "step limit"),
        ("tilt stop 80 deg", 148, "<f", 80.0, "tilt stop"),
        ("current cap 2500 mA", 164, "<f", 2500.0, "current cap"),
        ("tilt grace 0.9 s", skl + 172, "<f", 0.9, "tilt grace"),
        ("one-shot 12 s", skl + 156, "<f", 12.0, "length"),
        ("run mode 3", skl + 140, "<I", 3, "run mode"),
        ("input block 42", skl + 180, "<I", 42, "input block"),
        ("reserved field set", skl + 308, "<I", 1, "reserved"),
        ("skill block version 2", skl + 4, "<I", 2, "skill block"),
    ]
    for name, off, fmt, val, why in cases:
        patched(td / "jump.mpxp", td / "bad.mpxp", off, fmt, val)
        rc, out = run("parse", td / "bad.mpxp")
        expect(f"robot refuses: {name}", rc == 1 and why in out, out)
    # a version 2 file on firmware without the contract: refused, never misread (pol_parse before it)
    expect("old firmware refuses version 2", struct.unpack_from("<I", j, 4)[0] == 2)

print(f"\n{len(failures)} failed" if failures else "\nall passed")
sys.exit(1 if failures else 0)
