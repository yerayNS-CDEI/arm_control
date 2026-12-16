"""The FSM tab's Problems panel: which output lines count as problems, how
repeats collapse, and the failure cards from /fsm/event.

No Qt, no ROS. Run with:

    python3 -m pytest test/test_fsm_problems.py -v
"""

import pytest

from UI_utils.fsm_problems import (
    ERROR,
    WARN,
    ErrorWatcher,
    card_html,
    parse_failure_event,
    parse_line,
    report_text,
)


@pytest.mark.parametrize("line, severity, source, message", [
    ("[ERROR] [1731000000.123] [robot_fsm_node]: [ScanWall] Column did not move.",
     ERROR, "robot_fsm_node", "[ScanWall] Column did not move."),
    ("[WARN] [1731000000.123] [robot_fsm_node]: slow", WARN, "robot_fsm_node", "slow"),
    ("[INFO] [1731000000.123] [robot_fsm_node]: ERROR in text is not an error",
     None, "robot_fsm_node", "ERROR in text is not an error"),
    ("[PC2] [rtabmap-3] [ERROR] [1731000000.1] [rtabmap]: Lost odometry",
     ERROR, "PC2 · rtabmap", "Lost odometry"),
    ("[ERROR] [rtabmap-3]: process has died [pid 42, exit code -9, cmd 'x']",
     ERROR, "rtabmap-3", "process has died [pid 42, exit code -9, cmd 'x']"),
    ("[fsm_node-1] [FATAL] [1.0] [robot_fsm_node]: bye", ERROR, "fsm_node · robot_fsm_node", "bye"),
    ("\x1b[31m[ERROR] [1.0] [nav2]: coloured\x1b[0m", ERROR, "nav2", "coloured"),
    ("fsm_node exited (code -11)", ERROR, "fsm_node", "fsm_node exited (code -11)"),
    ("fsm_node exited (code 0)", None, "fsm_node", "fsm_node exited (code 0)"),
    ("[ComputeWallPoints] ERROR: The maximum time was exceeded.", ERROR, "",
     "[ComputeWallPoints] ERROR: The maximum time was exceeded."),
    ("▶ ros2 run task_planner_fsm fsm_node --sim false", None, "", None),
])
def test_parse_line(line, severity, source, message):
    parsed = parse_line(line)
    assert parsed.severity == severity
    if severity is not None:
        assert parsed.source == source
        assert parsed.message == message


def test_repeats_collapse_into_one_entry_with_a_count():
    w = ErrorWatcher()
    refs = [object() for _ in range(3)]
    for i, ref in enumerate(refs):
        w.feed(f"[ERROR] [{i}.0] [nav2]: TF lookup failed after {0.5 + i:.2f}s",
               state="NavigateToTarget", stamp=100.0 + i, ref=ref)
    (entry,) = w.entries.values()
    assert entry.count == 3
    assert entry.message == "TF lookup failed after 2.50s"  # the latest text
    assert entry.first_stamp == 100.0 and entry.last_stamp == 102.0
    assert entry.ref is refs[-1] and entry.first_ref is refs[0]
    assert entry.state == "NavigateToTarget"  # where it first appeared


def test_same_text_from_two_sources_or_levels_stays_apart():
    w = ErrorWatcher()
    w.feed("[ERROR] [1.0] [a]: boom")
    w.feed("[ERROR] [1.0] [b]: boom")
    w.feed("[WARN] [1.0] [a]: boom")
    assert len(w.entries) == 3
    assert w.counts() == {ERROR: 2, WARN: 1, "shutdown_error": 0, "shutdown_warn": 0}


def test_traceback_is_one_entry_named_by_its_exception_and_pointing_at_its_start():
    w = ErrorWatcher()
    start = object()
    lines = [
        "Traceback (most recent call last):",
        '  File "/x/fsm_node.py", line 10, in main',
        "    run()",
        "",
        "During handling of the above exception, another exception occurred:",
        "Traceback (most recent call last):",
        '  File "/x/fsm_node.py", line 12, in main',
        "KeyError: 'walls_data'",
    ]
    results = [w.feed(l, state="GeometryReconstruction", ref=start if i == 0 else object())
               for i, l in enumerate(lines)]
    assert results[:-1] == [None] * (len(lines) - 1)
    entry = results[-1]
    assert entry.message == "Traceback: KeyError: 'walls_data'"
    assert entry.ref is start
    assert entry.state == "GeometryReconstruction"


def test_tracebacks_from_different_processes_do_not_mix():
    w = ErrorWatcher()
    w.feed("[PC2] [nav2-1] Traceback (most recent call last):")
    w.feed("Traceback (most recent call last):")
    w.feed("[PC2] [nav2-1]   File 'x'")
    w.feed("ValueError: local")
    w.feed("[PC2] [nav2-1] RuntimeError: remote")
    messages = {(e.source, e.message) for e in w.entries.values()}
    assert messages == {("", "Traceback: ValueError: local"),
                        ("PC2 · nav2", "Traceback: RuntimeError: remote")}


def test_traceback_cut_short_by_a_log_line_keeps_both():
    w = ErrorWatcher()
    w.feed("Traceback (most recent call last):")
    w.feed("[ERROR] [1.0] [robot_fsm_node]: next")
    messages = sorted(e.message for e in w.entries.values())
    assert messages == ["Traceback (exception line not seen)", "next"]


def test_oldest_entry_goes_when_full():
    w = ErrorWatcher(max_entries=2)
    w.feed("[ERROR] [1.0] [a]: one", stamp=1.0)
    w.feed("[ERROR] [1.0] [a]: two", stamp=2.0)
    w.feed("[ERROR] [1.0] [a]: three", stamp=3.0)
    assert sorted(e.message for e in w.entries.values()) == ["three", "two"]
    assert [e.message for e in w.sorted_entries()] == ["three", "two"]


EVENT = {
    "state": "ScanWall",
    "event": "error",
    "summary": "ScanWall failed due to GPR 403 INCORRECT_SCREEN; going to Error",
    "level": "error",
    "stamp": 1763560601.0,
    "details": {
        "reason": "Error requested",
        "cause": "GPR 403 INCORRECT_SCREEN",
        "cause_source": "log",
        "attempt": 2,
        "max_attempts": 2,
        "time_in_state_s": 41.3,
        "recent_logs": [
            {"stamp": 1763560590.0, "level": "WARN", "text": "[ScanWall] GPR busy"},
            {"stamp": 1763560600.0, "level": "ERROR", "text": "[ScanWall] GPR 403 <INCORRECT_SCREEN>"},
        ],
    },
}


def test_failure_event_becomes_a_card():
    card = parse_failure_event(EVENT)
    assert card.kind == "error" and card.state == "ScanWall"
    assert card.cause == "GPR 403 INCORRECT_SCREEN"
    assert card.attempt == 2 and card.time_in_state_s == 41.3
    assert len(card.recent_logs) == 2


@pytest.mark.parametrize("payload", [
    {"event": "entered", "state": "ScanWall"},
    {"event": "transition"},
    "not a dict",
    None,
])
def test_other_events_are_not_cards(payload):
    assert parse_failure_event(payload) is None


def test_card_from_an_older_fsm_without_details():
    card = parse_failure_event({"event": "retry", "state": "ArmFolding", "summary": "s"})
    assert card.cause == "" and card.recent_logs == [] and card.attempt is None
    assert "gave no reason" in card_html(card, 0, expanded=False)


def test_card_html_escapes_and_toggles_details():
    card = parse_failure_event(EVENT)
    collapsed = card_html(card, 3, expanded=False)
    assert "toggle:3" in collapsed and "details (2 log lines)" in collapsed
    assert "&lt;INCORRECT_SCREEN&gt;" not in collapsed  # details hidden
    expanded = card_html(card, 3, expanded=True)
    assert "&lt;INCORRECT_SCREEN&gt;" in expanded
    assert "<INCORRECT_SCREEN>" not in expanded
    assert "attempt 2 of 2" in expanded and "run stopped" in expanded


def test_report_lists_failures_errors_and_optionally_warnings():
    w = ErrorWatcher()
    w.feed("[ERROR] [1.0] [nav2]: planner failed", state="NavigateToTarget", stamp=10.0)
    w.feed("[ERROR] [1.0] [nav2]: planner failed", state="NavigateToTarget", stamp=20.0)
    w.feed("[WARN] [1.0] [nav2]: slow", stamp=15.0)
    card = parse_failure_event(EVENT)
    text = report_text([card], w.sorted_entries(), current_state="Error", include_warnings=False)
    assert "Cause: GPR 403 INCORRECT_SCREEN  [last error the state logged]" in text
    assert "[ScanWall] GPR 403 <INCORRECT_SCREEN>" in text
    assert "x2  [nav2] (state NavigateToTarget)  planner failed" in text
    assert "Warnings" not in text
    assert "slow" in report_text([], w.sorted_entries(), include_warnings=True)


# ---------------------------------------------------------------------------
# After Stop FSM: the teardown's lines stay apart from the run's
# ---------------------------------------------------------------------------

def test_lines_after_stop_are_shutdown_entries_counted_apart():
    w = ErrorWatcher()
    w.feed("[ERROR] [1.0] [rtabmap]: TF of received scan cloud at time 1.0s is not set", stamp=10.0)
    w.begin_shutdown(stamp=20.0)
    w.feed("[ERROR] [1.0] [rtabmap]: TF of received scan cloud at time 2.0s is not set", stamp=21.0)
    w.feed("[ERROR] [mock_server-1]: process has died [pid 1, exit code -2, cmd 'x']", stamp=22.0)
    w.feed("[WARN] [1.0] [launch]: user interrupted with ctrl-c (SIGINT)", stamp=22.0)

    run = [e for e in w.entries.values() if not e.shutdown]
    down = [e for e in w.entries.values() if e.shutdown]
    # The same message before and after Stop is two entries, not one "x2".
    assert [(e.message, e.count) for e in run] == [
        ("TF of received scan cloud at time 1.0s is not set", 1)]
    assert len(down) == 3
    assert w.counts() == {ERROR: 1, WARN: 0, "shutdown_error": 2, "shutdown_warn": 1}


def test_begin_shutdown_keeps_the_first_stop_and_clear_forgets_it():
    w = ErrorWatcher()
    w.begin_shutdown(stamp=5.0)
    w.begin_shutdown(stamp=9.0)
    assert w.shutdown_since == 5.0
    w.clear()
    assert w.shutdown_since is None
    w.feed("[ERROR] [1.0] [a]: after a new start", stamp=12.0)
    assert not next(iter(w.entries.values())).shutdown


def test_traceback_started_before_stop_belongs_to_the_run():
    w = ErrorWatcher()
    w.feed("Traceback (most recent call last):", stamp=10.0)
    w.begin_shutdown(stamp=11.0)
    entry = w.feed("ValueError: real crash", stamp=12.0)
    assert entry.message == "Traceback: ValueError: real crash"
    assert not entry.shutdown


def test_report_puts_shutdown_lines_in_their_own_section():
    w = ErrorWatcher()
    w.feed("[ERROR] [1.0] [nav2]: planner failed", stamp=10.0)
    w.begin_shutdown(stamp=20.0)
    w.feed("[ERROR] [mock_server-1]: process has died [pid 1, exit code -2, cmd 'x']", stamp=21.0)
    w.feed("[WARN] [1.0] [launch]: user interrupted with ctrl-c (SIGINT)", stamp=21.0)
    text = report_text([], w.sorted_entries(), include_warnings=False, shutdown_since=20.0)
    run_part, down_part = text.split("== During shutdown")
    assert "planner failed" in run_part and "process has died" not in run_part
    assert "Errors in the FSM output (1 distinct)" in run_part
    assert "(1 distinct errors)" in down_part
    assert "ERROR " in down_part and "process has died" in down_part
    assert "user interrupted" not in down_part  # warnings excluded
    assert "user interrupted" in report_text([], w.sorted_entries(), shutdown_since=20.0)


def test_report_without_a_stop_has_no_shutdown_section():
    w = ErrorWatcher()
    w.feed("[ERROR] [1.0] [nav2]: planner failed", stamp=10.0)
    assert "During shutdown" not in report_text([], w.sorted_entries())
