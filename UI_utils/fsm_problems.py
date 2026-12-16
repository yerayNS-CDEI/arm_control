"""The FSM tab's Problems panel, minus the widgets.

Two sources:

* Failure cards: fsm_node publishes a ``retry``/``error`` event on
  ``/fsm/event`` each time a state fails, with the cause (from the state, its
  last logged error, or the exception that escaped it), its recent WARN/ERROR
  lines and any traceback. :func:`parse_failure_event` turns one into a card.
* Error watcher: every line shown in the FSM output (fsm_node, its launch,
  the [PC2] stacks) goes through :class:`ErrorWatcher`, which keeps the
  errors and warnings, one entry per distinct message with a repeat count.

No Qt here, so it can be tested without a display.
"""

import html
import re
import time
from dataclasses import dataclass, field
from typing import Any, Dict, List, Optional

ERROR, WARN = "error", "warn"

_ANSI = re.compile(r"\x1b\[[0-9;?]*[A-Za-z]")
_PC2 = re.compile(r"^\[PC2\] ?")
# ros2 launch prefixes each process's output with "[name-N] ". Exactly one
# space: the rest is the line's own indentation (traceback frames).
_LAUNCH_PROC = re.compile(r"^\[([A-Za-z_][\w.\-]*)-\d+\] ?")
# rcutils console format, with or without the timestamp (launch's own lines
# have none): "[ERROR] [1731000000.123] [robot_fsm_node]: message".
_ROS_LINE = re.compile(
    r"^\[(DEBUG|INFO|WARN|WARNING|ERROR|FATAL)\]\s*(?:\[\d+(?:\.\d+)?\]\s*)?\[([^\]]*)\]:\s?(.*)$"
)
_ROS_LEVELS = {"WARN": WARN, "WARNING": WARN, "ERROR": ERROR, "FATAL": ERROR}
# The UI's own lines when a process ends (_on_fsm_*_finished).
_EXIT = re.compile(r"^(fsm_node|Launch) exited \(code (-?\d+)\)")
# print()-style lines from code that does not use the ROS logger.
_PRINT_ERROR = re.compile(r"\b(ERROR|FATAL|CRITICAL)\b")
_PRINT_WARN = re.compile(r"\b(WARN|WARNING)\b")
_TRACEBACK = "Traceback (most recent call last):"
_TRACEBACK_GLUE = ("During handling of the above exception", "The above exception was")
# Numbers vary between repeats of one message (times, distances, PIDs).
_NUMBER = re.compile(r"[-+]?\d+(?:\.\d+)?(?:e[-+]?\d+)?")
_TRACEBACK_MAX_LINES = 400


def strip_ansi(text: str) -> str:
    return _ANSI.sub("", text)


@dataclass
class ParsedLine:
    severity: Optional[str]  # ERROR, WARN or None
    source: str
    message: str


def parse_line(plain: str) -> ParsedLine:
    """Severity, source and message of one line of FSM output."""
    line = strip_ansi(plain).rstrip()
    source_parts = []
    if _PC2.match(line):
        line = _PC2.sub("", line, count=1)
        source_parts.append("PC2")
    proc = _LAUNCH_PROC.match(line)
    if proc:
        line = line[proc.end():]
        source_parts.append(proc.group(1))

    ros = _ROS_LINE.match(line)
    if ros:
        level, logger, message = ros.groups()
        if logger and (not source_parts or source_parts[-1] != logger):
            source_parts.append(logger)
        return ParsedLine(_ROS_LEVELS.get(level), " · ".join(source_parts), message.strip())

    exited = _EXIT.match(line)
    if exited:
        code = int(exited.group(2))
        return ParsedLine(ERROR if code != 0 else None, exited.group(1), line.strip())

    source = " · ".join(source_parts)
    if _PRINT_ERROR.search(line):
        return ParsedLine(ERROR, source, line.strip())
    if _PRINT_WARN.search(line):
        return ParsedLine(WARN, source, line.strip())
    return ParsedLine(None, source, line.strip())


def _stream_key(plain: str) -> str:
    """Which process a line came from, to follow a traceback across lines."""
    line = strip_ansi(plain)
    key = ""
    if _PC2.match(line):
        line = _PC2.sub("", line, count=1)
        key = "PC2:"
    proc = _LAUNCH_PROC.match(line)
    return key + (proc.group(1) if proc else "")


def _body(plain: str) -> str:
    """A line without the [PC2] / [proc-N] prefixes."""
    line = _PC2.sub("", strip_ansi(plain), count=1)
    proc = _LAUNCH_PROC.match(line)
    return line[proc.end():] if proc else line


@dataclass
class ProblemEntry:
    severity: str
    source: str
    message: str
    state: str
    first_stamp: float
    last_stamp: float
    key: str
    count: int = 1
    ref: Any = None  # the FSM log entry of the latest occurrence
    first_ref: Any = None
    # Seen after Stop FSM: the teardown's own noise (KeyboardInterrupt,
    # "process has died ... exit code -2", TF gone), kept apart from the run.
    shutdown: bool = False


class ErrorWatcher:
    """Errors and warnings in the FSM output, one entry per distinct message."""

    def __init__(self, max_entries: int = 500):
        self.max_entries = max_entries
        self.entries: Dict[str, ProblemEntry] = {}
        # stream -> (ref, stamp, state, source, lines seen) of a traceback
        # whose exception line has not arrived yet.
        self._tracebacks: Dict[str, list] = {}
        # When Stop FSM was pressed; lines from then on are shutdown entries.
        self.shutdown_since: Optional[float] = None

    def clear(self):
        self.entries.clear()
        self._tracebacks.clear()
        self.shutdown_since = None

    def begin_shutdown(self, stamp: Optional[float] = None):
        """Stop FSM was pressed: what follows is the teardown, not the run."""
        if self.shutdown_since is None:
            self.shutdown_since = time.time() if stamp is None else stamp

    def counts(self) -> Dict[str, int]:
        """Distinct errors/warnings of the run, and of the shutdown (both kinds)."""
        out = {ERROR: 0, WARN: 0, "shutdown_" + ERROR: 0, "shutdown_" + WARN: 0}
        for entry in self.entries.values():
            out[("shutdown_" if entry.shutdown else "") + entry.severity] += 1
        return out

    def sorted_entries(self) -> List[ProblemEntry]:
        """Newest first."""
        return sorted(self.entries.values(), key=lambda e: e.last_stamp, reverse=True)

    def feed(self, plain: str, *, state: str = "", stamp: Optional[float] = None,
             ref: Any = None) -> Optional[ProblemEntry]:
        """Take one output line; return the entry it created or updated."""
        stamp = time.time() if stamp is None else stamp
        stream = _stream_key(plain)
        body = _body(plain)

        pending = self._tracebacks.get(stream)
        if pending is not None:
            if body.strip() == "" or body[:1].isspace() or body.startswith(_TRACEBACK_GLUE) \
                    or body.startswith(_TRACEBACK):
                pending[4] += 1
                if pending[4] < _TRACEBACK_MAX_LINES:
                    return None
            del self._tracebacks[stream]
            tb_ref, tb_stamp, tb_state, tb_source, _ = pending
            if pending[4] < _TRACEBACK_MAX_LINES and not _ROS_LINE.match(body):
                # The exception line closes the traceback; the entry points at
                # the "Traceback" line so the jump shows the whole of it.
                return self._add(ERROR, tb_source, f"Traceback: {body.strip()}",
                                 tb_state, tb_stamp, tb_ref)
            self._add(ERROR, tb_source, "Traceback (exception line not seen)",
                      tb_state, tb_stamp, tb_ref)
            # ...and this line is an ordinary one.

        if body.startswith(_TRACEBACK):
            source = " · ".join(p for p in ("PC2" if stream.startswith("PC2:") else "",
                                            stream.split(":")[-1]) if p)
            self._tracebacks[stream] = [ref, stamp, state, source, 0]
            return None

        parsed = parse_line(plain)
        if parsed.severity is None or not parsed.message:
            return None
        return self._add(parsed.severity, parsed.source, parsed.message, state, stamp, ref)

    def _add(self, severity, source, message, state, stamp, ref) -> ProblemEntry:
        # A traceback that began before Stop and ends after it counts as the
        # run's: its first line decides.
        shutdown = self.shutdown_since is not None and stamp >= self.shutdown_since
        key = (f"{'shutdown|' if shutdown else ''}{severity}|{source}|"
               f"{_NUMBER.sub('#', message)}")
        entry = self.entries.get(key)
        if entry is None:
            if len(self.entries) >= self.max_entries:
                oldest = min(self.entries.values(), key=lambda e: e.last_stamp)
                del self.entries[oldest.key]
            entry = ProblemEntry(severity, source, message, state or "", stamp, stamp, key,
                                 ref=ref, first_ref=ref, shutdown=shutdown)
            self.entries[key] = entry
        else:
            entry.count += 1
            entry.message = message
            entry.last_stamp = stamp
            entry.ref = ref
        return entry


# ---------------------------------------------------------------------------
# Failure cards (/fsm/event retry/error)
# ---------------------------------------------------------------------------

@dataclass
class FailureCard:
    kind: str            # "retry" or "error"
    state: str
    summary: str
    cause: str
    cause_source: str
    attempt: Optional[int]
    max_attempts: Optional[int]
    time_in_state_s: Optional[float]
    stamp: float
    recent_logs: List[Dict] = field(default_factory=list)
    traceback: str = ""


def parse_failure_event(payload: Dict) -> Optional[FailureCard]:
    """A card for a /fsm/event retry/error payload, None for other events."""
    if not isinstance(payload, dict) or payload.get("event") not in ("retry", "error"):
        return None
    details = payload.get("details") if isinstance(payload.get("details"), dict) else {}

    def number(value, kind):
        try:
            return kind(value) if value is not None and not isinstance(value, bool) else None
        except (TypeError, ValueError):
            return None

    logs = details.get("recent_logs")
    stamp = number(payload.get("stamp"), float)
    return FailureCard(
        kind=payload["event"],
        state=str(payload.get("state") or "?"),
        summary=str(payload.get("summary") or ""),
        cause=str(details.get("cause") or ""),
        cause_source=str(details.get("cause_source") or ""),
        attempt=number(details.get("attempt"), int),
        max_attempts=number(details.get("max_attempts"), int),
        time_in_state_s=number(details.get("time_in_state_s"), float),
        stamp=stamp if stamp is not None else time.time(),
        recent_logs=[l for l in logs if isinstance(l, dict)] if isinstance(logs, list) else [],
        traceback=str(details.get("traceback") or ""),
    )


_CAUSE_SOURCE_NOTE = {
    "fail": "",
    "log": "last error the state logged",
    "exception": "exception raised in the state",
}

RED, AMBER, MUTED, TEXT = "#f47067", "#e3b341", "#768390", "#adbac7"


def clock(stamp: Optional[float]) -> str:
    return time.strftime("%H:%M:%S", time.localtime(stamp)) if stamp else "--:--:--"


def card_title(card: FailureCard) -> str:
    if card.kind == "retry":
        outcome = "retrying once"
    else:
        outcome = "run stopped (Error)"
    attempt = ""
    if card.attempt and card.max_attempts:
        attempt = f" (attempt {card.attempt} of {card.max_attempts})"
    return f"{card.state} failed{attempt}: {outcome}"


def card_html(card: FailureCard, index: int, expanded: bool) -> str:
    """One card for the failures view (dark background, like the FSM output).

    ``index`` makes the "details" link (``toggle:<index>``).
    """
    colour = RED if card.kind == "error" else AMBER
    esc = html.escape
    title = f"{clock(card.stamp)}&nbsp;&nbsp;{esc(card_title(card))}"
    if card.cause:
        cause = f"<span style='color:{TEXT}; font-weight:bold;'>{esc(card.cause)}</span>"
        note = _CAUSE_SOURCE_NOTE.get(card.cause_source, "")
        if note:
            cause += f" <span style='color:{MUTED};'>({note})</span>"
    else:
        cause = (f"<span style='color:{MUTED};'>The state gave no reason and logged no error"
                 f"{'; its last warnings are below' if card.recent_logs else ''}.</span>")
    extras = []
    if card.time_in_state_s is not None:
        extras.append(f"{card.time_in_state_s:.1f} s in the state")
    has_details = bool(card.recent_logs or card.traceback)
    if has_details:
        label = "hide details" if expanded else (
            f"details ({len(card.recent_logs)} log line{'s' if len(card.recent_logs) != 1 else ''}"
            f"{', traceback' if card.traceback else ''})")
        extras.append(f"<a href='toggle:{index}' style='color:#539bf5;'>{label}</a>")
    out = [
        f"<div style='margin-bottom:6px;'>"
        f"<span style='color:{colour}; font-weight:bold;'>{title}</span><br>"
        f"&nbsp;&nbsp;{cause}"
    ]
    if extras:
        out.append(f"<br>&nbsp;&nbsp;<span style='color:{MUTED};'>{' · '.join(extras)}</span>")
    if expanded and has_details:
        rows = []
        for line in card.recent_logs:
            level = str(line.get("level", ""))
            lcolour = RED if level in ("ERROR", "FATAL") else AMBER
            rows.append(
                f"<span style='color:{MUTED};'>{clock(line.get('stamp'))}</span> "
                f"<span style='color:{lcolour};'>{esc(level):5}</span> "
                f"{esc(str(line.get('text', '')))}"
            )
        if card.traceback:
            rows.append(f"<span style='color:{RED};'>{esc(card.traceback.rstrip())}</span>")
        out.append(
            "<pre style='margin:4px 0 0 12px; white-space:pre-wrap; "
            f"color:{TEXT};'>" + "\n".join(rows) + "</pre>"
        )
    out.append("</div>")
    return "".join(out)


# ---------------------------------------------------------------------------
# Report file
# ---------------------------------------------------------------------------

def _report_entry_line(e: ProblemEntry) -> str:
    times = clock(e.first_stamp) if e.count == 1 else \
        f"{clock(e.first_stamp)}-{clock(e.last_stamp)} x{e.count}"
    where = " ".join(p for p in (f"[{e.source}]" if e.source else "",
                                 f"(state {e.state})" if e.state else "") if p)
    return f"{times}  {where}  {e.message}".replace("   ", "  ")


def report_text(cards: List[FailureCard], entries: List[ProblemEntry], *,
                current_state: str = "", include_warnings: bool = True,
                now: Optional[float] = None,
                shutdown_since: Optional[float] = None) -> str:
    now = time.time() if now is None else now
    out = [
        "FSM problem report",
        f"Saved: {time.strftime('%Y-%m-%d %H:%M:%S', time.localtime(now))}",
        f"FSM state when saved: {current_state or '-'}",
        "",
        f"== State failures ({len(cards)}) ==",
    ]
    if not cards:
        out.append("(none)")
    for card in sorted(cards, key=lambda c: c.stamp):
        out.append("")
        out.append(f"{clock(card.stamp)}  {card_title(card)}")
        note = _CAUSE_SOURCE_NOTE.get(card.cause_source, "")
        out.append(f"  Cause: {card.cause or '(none given)'}" + (f"  [{note}]" if note else ""))
        if card.time_in_state_s is not None:
            out.append(f"  Time in state: {card.time_in_state_s:.1f} s")
        if card.recent_logs:
            out.append("  Recent log lines of the state:")
            for line in card.recent_logs:
                out.append(f"    {clock(line.get('stamp'))} {str(line.get('level', '')):5} "
                           f"{line.get('text', '')}")
        if card.traceback:
            out.append("  Traceback:")
            out.extend("    " + l for l in card.traceback.rstrip().splitlines())

    run = [e for e in entries if not e.shutdown]
    for severity, title in ((ERROR, "Errors"), (WARN, "Warnings")):
        if severity == WARN and not include_warnings:
            continue
        chosen = [e for e in run if e.severity == severity]
        out.append("")
        out.append(f"== {title} in the FSM output ({len(chosen)} distinct) ==")
        if not chosen:
            out.append("(none)")
        for e in sorted(chosen, key=lambda e: e.first_stamp):
            out.append(_report_entry_line(e))

    teardown = [e for e in entries if e.shutdown
                and (include_warnings or e.severity == ERROR)]
    if shutdown_since is not None or teardown:
        kinds = "errors and warnings" if include_warnings else "errors"
        out.append("")
        out.append(f"== During shutdown, after Stop FSM at {clock(shutdown_since)} "
                   f"({len(teardown)} distinct {kinds}) ==")
        out.append("Mostly the teardown itself (KeyboardInterrupt, exit code -2, TF gone).")
        if not teardown:
            out.append("(none)")
        for e in sorted(teardown, key=lambda e: e.first_stamp):
            level = "ERROR" if e.severity == ERROR else "WARN "
            out.append(f"{level} {_report_entry_line(e)}")
    out.append("")
    return "\n".join(out)
