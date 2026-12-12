#!/usr/bin/env python3
"""
dfu-fleet-upgrade.py - Discover online Tempo-BT devices over BLE, audit their
firmware version & PCB variant, and upgrade any device not running the target
firmware version via dual-core nRF5340 BLE OTA DFU.

Usage:
  tools/dfu-fleet-upgrade.py [--target-version 1.8.0] [--package PATH]
                             [--expected-pcb-variant 0x02] [--dry-run]
                             [--only 0001,0002] [--allow-dirty]
                             [--log-file PATH]

Behavior:
  1. Scans over BLE (using Bleak via smpmgr's Python interpreter) across
     multiple passes to discover all online Tempo-BT* devices.
  2. Connects to each device and queries `tempo settings-get` to record:
     BLE Name, FW Version, Git Commit, PCB Variant, Log Backend, PPS Enabled.
  3. Sequentially upgrades every device whose FW Version != target version
     (or whose commit is `-dirty` unless `--allow-dirty` is passed) using the
     validated dual-core simultaneous MCUboot DFU flow:
       stage app (slot 0) + net (slot 1) -> mark both pending ->
       reset with retry -> verify new running hash + post-DFU settings-get.
  4. Prints a fleet summary table plus an explicit list of all boards with
     discrepancies (e.g., PCB variant != 0x02, unprovisioned BLE name,
     unreachable device, or upgrade failure), then halts.

WARNING: Tempo-BT firmware is built overwrite-only (no OTA rollback).
"""

import argparse
import json
import os
import re
import shutil
import subprocess
import sys
import tempfile
import time
import zipfile
from dataclasses import dataclass, field
from datetime import datetime
from pathlib import Path
from typing import Dict, List, Optional, TextIO, Tuple

ANSI_RE = re.compile(r"\x1b\[[0-9;]*[A-Za-z]")


class _TeeStream:
    """Mirror writes to an existing stream and a log file, flushing each write."""

    def __init__(self, primary: TextIO, log_fh: TextIO) -> None:
        self._primary = primary
        self._log = log_fh

    def write(self, data: str) -> int:
        n = self._primary.write(data)
        self._log.write(data)
        self._log.flush()
        return n

    def flush(self) -> None:
        self._primary.flush()
        self._log.flush()

    def isatty(self) -> bool:
        return self._primary.isatty()


def default_plugin_path(repo: Path) -> str:
    env_val = os.environ.get("TEMPO_SMPMGR_PLUGINS")
    if env_val:
        return env_val
    # Typical layout: <workspace>/tempo-bt/zephyr/tempo-bt-v1 -> <workspace>/tempo-insights/...
    sibling = repo.parent.parent.parent / "tempo-insights" / "smpmgr-extensions" / "plugins"
    return str(sibling)


@dataclass
class DeviceReport:
    name: str
    address: str
    rssi: Optional[int] = None
    pre_fw: str = ""
    pre_commit: str = ""
    post_fw: str = ""
    post_commit: str = ""
    pcb_variant: str = ""
    ble_name_nvm: str = ""
    log_backend: str = ""
    pps_enabled: str = ""
    status: str = "PENDING"
    detail: str = ""
    discrepancies: List[str] = field(default_factory=list)


def strip_ansi(text: str) -> str:
    return ANSI_RE.sub("", text)


def find_smpmgr() -> Tuple[str, str]:
    smpmgr_bin = shutil.which("smpmgr")
    if not smpmgr_bin:
        raise RuntimeError("smpmgr not found on PATH")
    with open(smpmgr_bin, "r", encoding="utf-8", errors="replace") as f:
        shebang = f.readline().strip()
    py_bin = shebang[2:].strip().split()[0] if shebang.startswith("#!") else sys.executable
    return smpmgr_bin, py_bin


def scan_ble_devices(py_bin: str, scan_seconds: float, passes: int) -> List[Tuple[str, str, Optional[int]]]:
    """Discover advertising Tempo-BT* devices using bleak across multiple passes."""
    helper = (
        "import asyncio, json, sys\n"
        "from bleak import BleakScanner\n"
        "async def run(t):\n"
        "    res = await BleakScanner.discover(timeout=t, return_adv=True)\n"
        "    out = []\n"
        "    for addr, (dev, adv) in res.items():\n"
        "        name = dev.name or adv.local_name or ''\n"
        "        if name.startswith('Tempo-BT'):\n"
        "            out.append([name, dev.address.upper(), adv.rssi])\n"
        "    print(json.dumps(out))\n"
        "asyncio.run(run(float(sys.argv[1])))\n"
    )
    found: Dict[str, Tuple[str, Optional[int]]] = {}
    for p in range(1, passes + 1):
        print(f"── BLE scan pass {p}/{passes} ({scan_seconds:.0f}s) ──", flush=True)
        proc = subprocess.run(
            [py_bin, "-c", helper, str(scan_seconds)],
            capture_output=True,
            text=True,
            timeout=scan_seconds + 20,
        )
        if proc.returncode != 0:
            print(f"  WARN: bleak scan pass {p} failed: {proc.stderr.strip()}", flush=True)
            continue
        try:
            items = json.loads(proc.stdout.strip() or "[]")
        except json.JSONDecodeError:
            continue
        for name, addr, rssi in items:
            prev = found.get(addr)
            # Prefer a provisioned Tempo-BT-NNNN name over bare Tempo-BT, and stronger RSSI
            if prev is None or (prev[0] == "Tempo-BT" and name != "Tempo-BT"):
                found[addr] = (name, rssi)
            elif rssi is not None and (prev[1] is None or rssi > prev[1]):
                found[addr] = (prev[0], rssi)
        if p < passes:
            time.sleep(1.0)

    devices = [(name, addr, rssi) for addr, (name, rssi) in found.items()]
    devices.sort(key=lambda x: (x[0], x[1]))
    return devices


def run_cmd(cmd: List[str], timeout: float = 30.0) -> Tuple[int, str, str]:
    try:
        proc = subprocess.run(cmd, capture_output=True, text=True, timeout=timeout)
        return proc.returncode, strip_ansi(proc.stdout), strip_ansi(proc.stderr)
    except subprocess.TimeoutExpired as e:
        out = strip_ansi(e.stdout.decode() if isinstance(e.stdout, bytes) else (e.stdout or ""))
        err = strip_ansi(e.stderr.decode() if isinstance(e.stderr, bytes) else (e.stderr or ""))
        return 124, out, err + "\nTIMEOUT"


def parse_settings_table(output: str) -> Dict[str, str]:
    """Parse rich box-table output from `smpmgr tempo settings-get`."""
    settings: Dict[str, str] = {}
    for line in output.splitlines():
        if "│" not in line:
            continue
        parts = [p.strip() for p in line.split("│") if p.strip()]
        if len(parts) >= 2 and parts[0] != "Setting":
            settings[parts[0]] = parts[1]
    return settings


def get_device_settings(
    smpmgr_bin: str,
    plugin_path: str,
    address: str,
    retries: int = 3,
) -> Optional[Dict[str, str]]:
    cmd = [
        smpmgr_bin,
        f"--plugin-path={plugin_path}",
        "--timeout", "10",
        "--ble", address,
        "tempo", "settings-get",
    ]
    for attempt in range(1, retries + 1):
        rc, out, _ = run_cmd(cmd, timeout=25)
        if rc == 0:
            parsed = parse_settings_table(out)
            if parsed:
                return parsed
        if attempt < retries:
            time.sleep(2.0)
    return None


def parse_image_states(output: str) -> List[Dict[str, object]]:
    states = []
    for blk in output.split("ImageState(")[1:]:
        def g(key: str) -> str:
            m = re.search(key + r"=(True|False|\d+)", blk)
            return m.group(1) if m else "?"

        hm = re.search(r"HashBytes\([^0-9A-Fa-f]*([0-9A-Fa-f]+)", blk)
        h = hm.group(1).upper() if hm else "?"
        slot_s = g("slot")
        img_s = g("image")
        if not slot_s.isdigit() or not img_s.isdigit():
            continue
        states.append({
            "slot": int(slot_s),
            "image": int(img_s),
            "hash": h,
            "active": g("active") == "True",
            "confirmed": g("confirmed") == "True",
            "pending": g("pending") == "True",
        })
    return states


def read_image_states(smpmgr_bin: str, address: str, retries: int = 5, timeout_s: int = 8) -> List[Dict[str, object]]:
    cmd = [smpmgr_bin, "--timeout", str(timeout_s), "--ble", address, "image", "state-read"]
    for attempt in range(1, retries + 1):
        rc, out, _ = run_cmd(cmd, timeout=timeout_s + 12)
        if rc == 0:
            states = parse_image_states(out)
            if states:
                return states
        if attempt < retries:
            time.sleep(2.0)
    return []


def normalize_hex_variant(val: str) -> Optional[int]:
    if not val:
        return None
    try:
        return int(val.strip(), 0)
    except ValueError:
        return None


def dfu_upgrade_device(
    smpmgr_bin: str,
    address: str,
    name: str,
    app_bin: Path,
    net_bin: Path,
) -> Tuple[str, str]:
    """
    Execute validated dual-core nRF5340 BLE OTA DFU for one device.
    Returns (status_code, detail_message) where status_code is one of:
      'UPGRADED', 'SKIPPED_SAME_HASH', 'FAILED'.
    """
    states = read_image_states(smpmgr_bin, address, retries=4)
    old_app = next((s["hash"] for s in states if s["slot"] == 0 and s["image"] == 0), None)
    if not old_app:
        return "FAILED", "baseline image state-read failed"
    print(f"  [{name}] baseline running app={str(old_app)[:16]}…", flush=True)

    # 1. Stage app (image 0) and net (image 1)
    t0 = time.monotonic()
    rc, _, err = run_cmd(
        [smpmgr_bin, "--timeout", "30", "--ble", address, "image", "upload", str(app_bin), "--slot", "0"],
        timeout=150,
    )
    if rc != 0:
        return "FAILED", f"app upload failed (rc={rc}): {err.strip().splitlines()[-1] if err.strip() else ''}"
    print(f"  [{name}] app uploaded in {time.monotonic() - t0:.1f}s", flush=True)

    t0 = time.monotonic()
    rc, _, err = run_cmd(
        [smpmgr_bin, "--timeout", "30", "--ble", address, "image", "upload", str(net_bin), "--slot", "1"],
        timeout=120,
    )
    if rc != 0:
        return "FAILED", f"net upload failed (rc={rc}): {err.strip().splitlines()[-1] if err.strip() else ''}"
    print(f"  [{name}] net uploaded in {time.monotonic() - t0:.1f}s", flush=True)

    # 2. Verify staged hashes
    staged = read_image_states(smpmgr_bin, address, retries=5)
    target_app = next((s["hash"] for s in staged if s["slot"] == 1 and s["image"] == 0), None)
    staged_net = next((s["hash"] for s in staged if s["slot"] == 1 and s["image"] == 1), None)
    if not target_app or not staged_net:
        return "FAILED", "staged app/net slot missing after upload"
    if target_app == old_app:
        return "SKIPPED_SAME_HASH", "device already running identical app binary hash"

    # 3. Mark both images pending
    pending_count = 0
    for attempt in range(1, 5):
        run_cmd([smpmgr_bin, "--timeout", "10", "--ble", address, "image", "state-write", str(target_app), "false"], timeout=20)
        time.sleep(1.0)
        run_cmd([smpmgr_bin, "--timeout", "10", "--ble", address, "image", "state-write", str(staged_net), "false"], timeout=20)
        time.sleep(1.0)
        st = read_image_states(smpmgr_bin, address, retries=3)
        pending_count = sum(1 for s in st if s["pending"])
        print(f"  [{name}] mark-pending attempt {attempt}: pending={pending_count} (expect 2)", flush=True)
        if pending_count >= 2:
            break
        time.sleep(2.0)
    if pending_count < 2:
        return "FAILED", f"pending flags not set (got {pending_count}, expected 2)"

    # 4. Reset + wait for dual-core overwrite swap (~30-45 s)
    swapped = False
    for reset_try in range(1, 5):
        rc, _, _ = run_cmd([smpmgr_bin, "--timeout", "10", "--ble", address, "os", "reset"], timeout=20)
        print(f"  [{name}] reset issued (try {reset_try}, rc={rc}); waiting for swap (~30-45s)…", flush=True)
        t_start = time.monotonic()
        dark = False
        stale = 0
        ignored = False

        while time.monotonic() - t_start < 75.0:
            rc_p, out_p, _ = run_cmd(
                [smpmgr_bin, "--timeout", "4", "--ble", address, "image", "state-read"],
                timeout=12,
            )
            st = parse_image_states(out_p) if rc_p == 0 else []
            run_hash = next((s["hash"] for s in st if s["slot"] == 0 and s["image"] == 0), None)
            if not run_hash:
                dark = True
                time.sleep(2.0)
                continue
            npend = sum(1 for s in st if s["pending"])
            elapsed = int(time.monotonic() - t_start)
            print(f"    t+{elapsed}s running={str(run_hash)[:16]}… pending={npend}", flush=True)
            if run_hash == target_app:
                swapped = True
                break
            if run_hash == old_app and npend == 0:
                return "FAILED", "MCUboot rejected update (rebooted on old image and cleared pending)"
            if not dark:
                stale += 1
                if stale >= 2:
                    ignored = True
                    print(f"    reset not honored (never went offline); retrying reset", flush=True)
                    break
            time.sleep(2.0)

        if swapped:
            break
        if ignored:
            time.sleep(1.0)
            continue

    if not swapped:
        return "FAILED", "swap not confirmed after 4 reset attempts (check via SWD)"

    final_st = read_image_states(smpmgr_bin, address, retries=4)
    active_ok = any(
        s["slot"] == 0 and s["image"] == 0 and s["hash"] == target_app and s["active"] and s["confirmed"]
        for s in final_st
    )
    if not active_ok:
        return "FAILED", "post-swap active+confirmed verification failed"

    return "UPGRADED", f"running={str(target_app)[:16]}…"


def main() -> int:
    here = Path(__file__).resolve().parent
    repo = here.parent

    default_ver = (repo / "app.version").read_text(encoding="utf-8").strip() if (repo / "app.version").exists() else "1.8.0"

    ap = argparse.ArgumentParser(description="Audit and BLE-DFU-upgrade all online Tempo-BT devices.")
    ap.add_argument("--target-version", default=default_ver, help=f"Target FW version (default: {default_ver})")
    ap.add_argument("--package", default=None, help="Path to dfu_application.zip (default: releases/v<ver>/dfu_application.zip or build/dfu_application.zip)")
    ap.add_argument("--plugin-path", default=default_plugin_path(repo), help="Path to Tempo smpmgr plugin directory (or set TEMPO_SMPMGR_PLUGINS)")
    ap.add_argument("--expected-pcb-variant", default="0x02", help="Expected PCB variant hex/int (default: 0x02)")
    ap.add_argument("--scan-seconds", type=float, default=8.0, help="Seconds per BLE scan pass (default: 8)")
    ap.add_argument("--scan-passes", type=int, default=2, help="Number of BLE scan passes (default: 2)")
    ap.add_argument("--only", default="", help="Optional comma-separated 4-char suffixes to include, e.g. 0001,0002")
    ap.add_argument("--allow-dirty", action="store_true", help="Do not upgrade a device if FW version matches even with -dirty commit")
    ap.add_argument("--dry-run", action="store_true", help="Scan and audit only; do not upload or reset any device")
    ap.add_argument("--log-file", default=None, help="Append live timestamped progress and summary output to this file")
    args = ap.parse_args()

    log_fh: Optional[TextIO] = None
    orig_stdout, orig_stderr = sys.stdout, sys.stderr
    tmpdir = None
    try:
        if args.log_file:
            log_path = Path(args.log_file)
            log_path.parent.mkdir(parents=True, exist_ok=True)
            log_fh = open(log_path, "a", encoding="utf-8")
            sys.stdout = _TeeStream(orig_stdout, log_fh)
            sys.stderr = _TeeStream(orig_stderr, log_fh)
            print(f"=== dfu-fleet-upgrade run started {datetime.now().strftime('%Y-%m-%d %H:%M:%S')} ===", flush=True)

        expected_pcb = normalize_hex_variant(args.expected_pcb_variant)
        if expected_pcb is None:
            print(f"ERROR: invalid --expected-pcb-variant: {args.expected_pcb_variant}", file=sys.stderr)
            return 2

        if args.package:
            pkg_path = Path(args.package)
        else:
            rel_pkg = repo / "releases" / f"v{args.target_version}" / "dfu_application.zip"
            pkg_path = rel_pkg if rel_pkg.exists() else (repo / "build" / "dfu_application.zip")

        if not args.dry_run and not pkg_path.exists():
            print(f"ERROR: DFU package not found: {pkg_path}", file=sys.stderr)
            return 2

        smpmgr_bin, py_bin = find_smpmgr()
        only_set = {s.strip() for s in args.only.split(",") if s.strip()}

        print(f"Target version:       {args.target_version} ({'allow-dirty' if args.allow_dirty else 'clean release required'})")
        print(f"Expected PCB variant: 0x{expected_pcb:02X}")
        print(f"DFU package:          {pkg_path}")
        print(f"Mode:                 {'DRY RUN (audit only)' if args.dry_run else 'LIVE UPGRADE'}")
        if args.log_file:
            print(f"Log file:             {args.log_file}")
        print("", flush=True)

        # Extract DFU images into temp dir when upgrading
        app_bin = net_bin = None
        if not args.dry_run:
            tmpdir = tempfile.TemporaryDirectory(prefix="tempo_fleet_dfu_")
            with zipfile.ZipFile(pkg_path, "r") as zf:
                zf.extractall(tmpdir.name)
            app_bin = Path(tmpdir.name) / "tempo-bt-v1.signed.bin"
            net_bin = Path(tmpdir.name) / "ipc_radio.bin"
            if not app_bin.exists() or not net_bin.exists():
                print(f"ERROR: {pkg_path} missing tempo-bt-v1.signed.bin or ipc_radio.bin", file=sys.stderr)
                return 2
        discovered = scan_ble_devices(py_bin, args.scan_seconds, args.scan_passes)
        if only_set:
            discovered = [
                d for d in discovered
                if any(d[0].endswith(f"-{sfx}") for sfx in only_set)
            ]

        if not discovered:
            print("No online Tempo-BT devices detected in range.")
            return 1

        print(f"\nDetected {len(discovered)} online device(s):")
        for name, addr, rssi in discovered:
            print(f"  {name:<16} {addr}  RSSI={rssi if rssi is not None else '?'} dBm")
        print("", flush=True)

        reports: List[DeviceReport] = []

        # Phase 1: Audit every discovered device before modifying any
        print("══ Phase 1: Pre-Upgrade Audit ══", flush=True)
        for name, addr, rssi in discovered:
            rep = DeviceReport(name=name, address=addr, rssi=rssi)
            if name == "Tempo-BT":
                rep.discrepancies.append("unprovisioned BLE name (missing -NNNN suffix)")

            settings = get_device_settings(smpmgr_bin, args.plugin_path, addr, retries=3)
            if settings is None:
                rep.status = "UNREACHABLE"
                rep.detail = "tempo settings-get failed"
                rep.discrepancies.append("unreachable via BLE/SMP settings-get")
                print(f"  {name:<16} ({addr}) : UNREACHABLE", flush=True)
                reports.append(rep)
                continue

            rep.ble_name_nvm = settings.get("BLE Name", "")
            rep.pre_fw = settings.get("FW Version", "<unknown>")
            rep.pre_commit = settings.get("Git Commit", "")
            rep.pcb_variant = settings.get("PCB Variant", "<unknown>")
            rep.log_backend = settings.get("Log Backend", "")
            rep.pps_enabled = settings.get("PPS Enabled", "")

            if rep.ble_name_nvm and rep.ble_name_nvm != name:
                rep.discrepancies.append(f"NVM BLE Name '{rep.ble_name_nvm}' != advertised '{name}'")

            pcb_num = normalize_hex_variant(rep.pcb_variant)
            if pcb_num is None:
                rep.discrepancies.append(f"unparseable PCB Variant '{rep.pcb_variant}'")
            elif pcb_num != expected_pcb:
                rep.discrepancies.append(f"PCB Variant {rep.pcb_variant} != expected 0x{expected_pcb:02X}")

            is_dirty = rep.pre_commit.endswith("-dirty")
            needs_upgrade = (rep.pre_fw != args.target_version) or (not args.allow_dirty and is_dirty)
            if needs_upgrade:
                rep.status = "NEEDS_UPGRADE"
                if rep.pre_fw == args.target_version and is_dirty:
                    rep.detail = f"dirty build ({rep.pre_commit})"
                else:
                    rep.detail = f"{rep.pre_fw} -> {args.target_version}"
            else:
                rep.status = "UP_TO_DATE"
                rep.post_fw = rep.pre_fw
                rep.post_commit = rep.pre_commit
                rep.detail = "already on target version"

            pcb_flag = "  [!PCB]" if pcb_num != expected_pcb else ""
            print(
                f"  {name:<16} ({addr}) : FW={rep.pre_fw:<7} ({rep.pre_commit:<13})  "
                f"PCB={rep.pcb_variant:<6}  -> {rep.status}{pcb_flag}",
                flush=True,
            )
            reports.append(rep)

        # Phase 2: Sequential DFU upgrades
        if not args.dry_run:
            to_upgrade = [r for r in reports if r.status == "NEEDS_UPGRADE"]
            print(f"\n══ Phase 2: Upgrading {len(to_upgrade)} device(s) to {args.target_version} ══", flush=True)
            for idx, rep in enumerate(to_upgrade, 1):
                print(f"\n── [{idx}/{len(to_upgrade)}] {rep.name} ({rep.address}) : {rep.pre_fw} ({rep.pre_commit}) -> {args.target_version} ──", flush=True)
                st_code, detail = dfu_upgrade_device(smpmgr_bin, rep.address, rep.name, app_bin, net_bin)
                rep.detail = detail
                if st_code == "UPGRADED":
                    post = get_device_settings(smpmgr_bin, args.plugin_path, rep.address, retries=4)
                    if post:
                        rep.post_fw = post.get("FW Version", "<unknown>")
                        rep.post_commit = post.get("Git Commit", "")
                        post_pcb = post.get("PCB Variant", rep.pcb_variant)
                        rep.pcb_variant = post_pcb
                        if rep.post_fw != args.target_version:
                            rep.status = "VERIFY_MISMATCH"
                            rep.discrepancies.append(f"post-DFU FW Version '{rep.post_fw}' != expected '{args.target_version}'")
                        else:
                            rep.status = "UPGRADED"
                            print(f"  [{rep.name}] VERIFIED: FW={rep.post_fw} ({rep.post_commit}), PCB={rep.pcb_variant}", flush=True)
                    else:
                        rep.status = "UPGRADED_NO_SETTINGS"
                        rep.discrepancies.append("post-DFU image hash verified, but settings-get timed out")
                elif st_code == "SKIPPED_SAME_HASH":
                    rep.status = "UP_TO_DATE"
                    rep.post_fw = rep.pre_fw
                    rep.post_commit = rep.pre_commit
                else:
                    rep.status = "FAILED"
                    rep.discrepancies.append(f"DFU failed: {detail}")
                    print(f"  [{rep.name}] FAILED: {detail}", flush=True)

        # Phase 3: Summary & Discrepancy Report
        print("\n═══════════════════════════════════════════════════════════════════════════════")
        print(f"FLEET SUMMARY  (target={args.target_version}, expected PCB=0x{expected_pcb:02X})")
        print("═══════════════════════════════════════════════════════════════════════════════")
        print(f"{'Device':<15} {'Address':<18} {'Before':<20} {'After':<20} {'PCB':<6} {'Status'}")
        print("-" * 96)
        for r in reports:
            before = f"{r.pre_fw} ({r.pre_commit})".strip() if r.pre_fw else "-"
            after = f"{r.post_fw} ({r.post_commit})".strip() if r.post_fw else "-"
            print(f"{r.name:<15} {r.address:<18} {before:<20} {after:<20} {r.pcb_variant:<6} {r.status}")

        disc_reports = [r for r in reports if r.discrepancies]
        print("\nDISCREPANCIES:")
        if not disc_reports:
            print("  None — all detected devices match expected PCB variant and target firmware.")
        else:
            for r in disc_reports:
                print(f"  * {r.name} ({r.address}): " + "; ".join(r.discrepancies))

        failures = [r for r in reports if r.status in ("FAILED", "UNREACHABLE", "VERIFY_MISMATCH")]
        return 1 if failures else 0
    finally:
        if tmpdir is not None:
            tmpdir.cleanup()
        if log_fh is not None:
            print(f"=== dfu-fleet-upgrade run finished {datetime.now().strftime('%Y-%m-%d %H:%M:%S')} ===\n", flush=True)
            sys.stdout = orig_stdout
            sys.stderr = orig_stderr
            log_fh.close()


if __name__ == "__main__":
    sys.exit(main())
