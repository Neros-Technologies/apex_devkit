"""Runs a profile's walk() in a background thread and reports its status.

Also discovers and loads profiles from walks/ directories.
"""

from __future__ import annotations

import ast
import dataclasses
import importlib.util
import os
import sys
import threading
import time
import traceback
import uuid
from dataclasses import dataclass
from typing import Any, List, Optional, Sequence

import apex_walk
from apex_model import Model
from apex_walk import WalkAborted, WalkError, WalkFailed


# ---------------------------------------------------------------------------
# Profiles
# ---------------------------------------------------------------------------

@dataclass
class ProfileInfo:
    path: str
    stem: str
    doc: str
    module: Any = None


def default_walks_dir() -> str:
    # abspath, not realpath: stay inside a runfiles symlink tree.
    return os.path.join(os.path.dirname(os.path.abspath(__file__)), "walks")


def profile_doc(path: str) -> str:
    """First docstring line, read without executing the file."""
    try:
        with open(path, "r", encoding="utf-8") as fh:
            doc = ast.get_docstring(ast.parse(fh.read(), filename=path)) or ""
    except (OSError, SyntaxError):
        return ""
    return doc.strip().splitlines()[0] if doc.strip() else ""


def list_profiles(dirs: Sequence[str]) -> List[ProfileInfo]:
    """`*.py` in each dir (skipping `_*`), first dir wins on duplicate stems, sorted by stem."""
    seen = {}
    for d in dirs:
        if not d or not os.path.isdir(d):
            continue
        for fn in sorted(os.listdir(d)):
            stem, ext = os.path.splitext(fn)
            if ext != ".py" or stem.startswith("_") or stem in seen:
                continue
            path = os.path.join(d, fn)
            seen[stem] = ProfileInfo(path, stem, profile_doc(path))
    return [seen[k] for k in sorted(seen)]


def load_profile(path: str) -> ProfileInfo:
    """Import the profile under a unique module name; WalkError if it has no callable walk()."""
    if not os.path.isfile(path):
        raise WalkError(f"profile not found: {path}")
    stem = os.path.splitext(os.path.basename(path))[0]
    modname = f"apex_walks.{stem}_{uuid.uuid4().hex[:8]}"
    spec = importlib.util.spec_from_file_location(modname, path)
    if spec is None or spec.loader is None:
        raise WalkError(f"cannot import {path}")
    mod = importlib.util.module_from_spec(spec)
    sys.modules[modname] = mod
    try:
        spec.loader.exec_module(mod)
    except Exception as e:  # profile top-level error
        sys.modules.pop(modname, None)
        raise WalkError(f"cannot load {path}: {type(e).__name__}: {e}") from e
    walk = getattr(mod, "walk", None)
    if not callable(walk):
        sys.modules.pop(modname, None)
        raise WalkError(f"{path}: no `def walk():`")
    doc = (mod.__doc__ or "").strip().splitlines()
    return ProfileInfo(path, stem, doc[0] if doc else "", mod)


def resolve_walk_path(arg: str, walks_dirs: Sequence[str]) -> Optional[str]:
    """Absolute path as-is; else try the caller's dir, cwd, then each walks dir; bare stems get .py."""
    cands = [arg] if arg.endswith(".py") else [arg, arg + ".py"]
    bases: List[str] = []
    if os.path.isabs(arg):
        bases.append("")
    else:
        wd = os.environ.get("BUILD_WORKING_DIRECTORY")
        if wd:
            bases.append(wd)
        bases.append(os.getcwd())
        bases.extend(walks_dirs)
    for b in bases:
        for c in cands:
            p = os.path.join(b, c) if b else c
            if os.path.isfile(p):
                return os.path.abspath(p)
    return None


# ---------------------------------------------------------------------------
# Runner
# ---------------------------------------------------------------------------

@dataclass
class WalkStatus:
    name: str = ""
    path: str = ""
    state: str = "IDLE"          # IDLE | RUNNING | PASSED | FAILED | ABORTED
    step_no: int = 0
    step_desc: str = ""
    step_started: float = 0.0
    step_remaining: Optional[float] = None
    started: float = 0.0
    ended: float = 0.0
    message: str = ""
    checks_pass: int = 0         # check()/check_until() outcomes so far
    checks_fail: int = 0         # REQUIRED failures
    checks_warn: int = 0         # RECOMMENDED failures


class WalkContext:
    """What the keywords see: model, link, stop flag, timing knobs, step/progress reporting."""

    def __init__(self, model: Model, link: Any, stop: threading.Event, status: WalkStatus,
                 lock: threading.Lock, no_mon: bool, passive: bool,
                 readback_s: float = 1.5, settle_s: float = 0.2,
                 extras: Optional[dict] = None) -> None:
        self.model, self.link, self.stop = model, link, stop
        self._status, self._lock = status, lock
        self.no_mon, self.passive = no_mon, passive
        self.readback_s, self.settle_s = readback_s, settle_s
        self.extras = extras if extras is not None else {}   # per-tool objects for keyword libraries
        self.checks: List[apex_walk.CheckResult] = []

    def emit(self, text: str) -> None:
        self.link.annotate("walk", f"[walk] {text}")

    def record_check(self, res: "apex_walk.CheckResult") -> None:
        self.checks.append(res)
        with self._lock:
            if res.ok:
                self._status.checks_pass += 1
            elif res.level is apex_walk.Level.REQUIRED:
                self._status.checks_fail += 1
            else:
                self._status.checks_warn += 1
        self.emit("CHECK " + res.line())

    def step(self, desc: str) -> None:
        with self._lock:
            self._status.step_no += 1
            self._status.step_desc = desc
            self._status.step_started = time.monotonic()
            self._status.step_remaining = None
            n = self._status.step_no
        self.emit(f"step {n}: {desc}")

    def progress(self, remaining: Optional[float]) -> None:
        with self._lock:
            self._status.step_remaining = remaining


class WalkRunner:
    def __init__(self, link: Any, model: Model, no_mon: bool = False,
                 readback_s: float = 1.5, settle_s: float = 0.2,
                 extras: Optional[dict] = None) -> None:
        self.link, self.model, self.no_mon = link, model, no_mon
        self.readback_s, self.settle_s = readback_s, settle_s
        self.extras = extras if extras is not None else {}
        self._lock = threading.Lock()
        self._status = WalkStatus()
        self._checks: List["apex_walk.CheckResult"] = []
        self._stop = threading.Event()
        self._thread: Optional[threading.Thread] = None

    @property
    def running(self) -> bool:
        return self._thread is not None and self._thread.is_alive()

    @property
    def status(self) -> WalkStatus:
        with self._lock:
            return dataclasses.replace(self._status)

    @property
    def checks(self) -> List["apex_walk.CheckResult"]:
        """The check results from the most recent walk (for the downloadable report)."""
        with self._lock:
            return list(self._checks)

    def start(self, path: str) -> ProfileInfo:
        if self.running:
            raise WalkError("a walk is already running")
        info = load_profile(path)
        self._stop = threading.Event()
        with self._lock:
            self._status = WalkStatus(name=info.stem, path=info.path, state="RUNNING",
                                      started=time.monotonic())
        self._thread = threading.Thread(target=self._run, args=(info,), name="apex-walk", daemon=True)
        self._thread.start()
        return info

    def abort(self) -> None:
        self._stop.set()

    def join(self, timeout: float) -> None:
        if self._thread is not None:
            self._thread.join(timeout)

    def _run(self, info: ProfileInfo) -> None:
        ctx = WalkContext(self.model, self.link, self._stop, self._status, self._lock,
                          self.no_mon, getattr(self.link, "passive", False),
                          self.readback_s, self.settle_s, self.extras)
        ctx.emit(f"start {info.stem}  ({info.path})")
        state, message = "PASSED", ""
        apex_walk._bind(ctx)
        try:
            info.module.walk()
        except WalkAborted:
            state = "ABORTED"
        except WalkFailed as e:
            state, message = "FAILED", str(e)
        except Exception as e:  # noqa: BLE001 - any profile bug must be reported, not raised
            state, message = "FAILED", f"profile error: {type(e).__name__}: {e}"
            for ln in traceback.format_exc().rstrip().splitlines()[-3:]:
                ctx.emit("  " + ln.strip())
        finally:
            apex_walk._unbind()
        # A completed walk FAILS when any REQUIRED check did not hold.
        req_failed = [c for c in ctx.checks if not c.ok and c.level is apex_walk.Level.REQUIRED]
        if state == "PASSED" and req_failed:
            state = "FAILED"
            message = f"{len(req_failed)} required check(s) failed: " + ", ".join(c.id for c in req_failed)
        with self._lock:
            st = self._status
            st.state, st.message, st.ended, st.step_remaining = state, message, time.monotonic(), None
            n, desc, dur = st.step_no, st.step_desc, st.ended - st.started
            self._checks = list(ctx.checks)   # expose for the downloadable report
        if ctx.checks:
            self._emit_report(ctx, info.stem)
        if state == "PASSED":
            ctx.emit(f"PASSED {info.stem}  {n} steps in {dur:.1f} s")
        elif state == "FAILED" and req_failed and not message.startswith("profile error"):
            ctx.emit(f"FAILED {info.stem}  {n} steps in {dur:.1f} s: {message}")
        elif state == "FAILED":
            ctx.emit(f"FAILED {info.stem} at step {n} ({desc}): {message}")
        else:
            ctx.emit(f"ABORTED {info.stem} at step {n} ({desc})")

    @staticmethod
    def _emit_report(ctx: WalkContext, stem: str) -> None:
        req = [c for c in ctx.checks if c.level is apex_walk.Level.REQUIRED]
        rec = [c for c in ctx.checks if c.level is not apex_walk.Level.REQUIRED]
        rp, rf = sum(c.ok for c in req), sum(not c.ok for c in req)
        cp, cw = sum(c.ok for c in rec), sum(not c.ok for c in rec)
        ctx.emit(f"REPORT {stem}: {len(ctx.checks)} checks - required {rp} pass / {rf} FAIL, "
                 f"recommended {cp} pass / {cw} warn")
        for c in ctx.checks:
            if not c.ok:
                ctx.emit("  " + c.line())


# ---------------------------------------------------------------------------
# Downloadable report
# ---------------------------------------------------------------------------

def format_report(status: WalkStatus, checks: Sequence["apex_walk.CheckResult"],
                  log_lines: Sequence[str]) -> str:
    """A self-contained, well-formed conformance report as one text blob:

    1. the overall verdict (PASSED / FAILED / ABORTED),
    2. the pass/fail counts (required and recommended), with the failing checks,
    3. the full descriptive log of the run.

    Shared by the CLI (`--report`) and the dashboard's save key so both produce
    an identical format.
    """
    req = [c for c in checks if c.level is apex_walk.Level.REQUIRED]
    rec = [c for c in checks if c.level is not apex_walk.Level.REQUIRED]
    rp, rf = sum(c.ok for c in req), sum(not c.ok for c in req)
    cp, cw = sum(c.ok for c in rec), sum(not c.ok for c in rec)
    dur = (status.ended - status.started) if status.ended and status.started else 0.0

    bar, sub = "=" * 70, "-" * 70
    out: List[str] = [
        bar,
        "APEX conformance walk report",
        bar,
        f"Walk:     {status.name or '-'}",
        f"Verdict:  {status.state}",
        f"Duration: {dur:.1f} s over {status.step_no} step(s)",
    ]
    if status.message:
        out.append(f"Reason:   {status.message}")
    out += [
        "",
        f"Checks:   {len(checks)} total",
        f"  REQUIRED:     {rp} pass / {rf} FAIL",
        f"  RECOMMENDED:  {cp} pass / {cw} warn",
    ]
    fails = [c for c in req if not c.ok]
    warns = [c for c in rec if not c.ok]
    if fails:
        out += ["", "Failed required checks:"] + ["  " + c.line() for c in fails]
    if warns:
        out += ["", "Recommended warnings:"] + ["  " + c.line() for c in warns]
    out += ["", sub, "Full run log", sub, *log_lines, ""]
    return "\n".join(out)
