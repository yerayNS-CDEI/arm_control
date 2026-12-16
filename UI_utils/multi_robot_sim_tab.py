#!/usr/bin/env python3
"""
Multi-Robot Sim tab: adds Pokeye and the link between the two robots to
Oliwall's simulation (multi_robot_sim's two_robot_sim.launch.py).

Oliwall's simulation runs in this UI's ROS domain, so every other tab (FSM,
Viz, Base/Full Control, joystick) keeps working on it as in a single-robot
simulation. Pokeye gets its own Gazebo, ROS domain and Gazebo partition, as on
its own Jetson; a relay carries the shared topics between the two domains, and
Pokeye appears as a ghost in Oliwall's Gazebo, so Oliwall's sensors see it.

Oliwall is either already running, started from the other tabs (the FSM, which
changes stacks between states, Localization, Mapping, Base/Full robot), or
started by this tab with Pokeye (two_robot_sim's own Oliwall). Pokeye's world
starts once Oliwall's controllers are up.

Stop sends the launch a Ctrl-C (SIGINT) and nothing more: the robot launches
need up to ~25 s to stop, and two_robot_sim's own guard (sim_cleanup) stops
whatever is left 30 s later, Pokeye's Gazebo included. Closing the window
leaves the simulation running, as every other launch of this UI.
"""

import html
import os
import signal

from PyQt5.QtCore import QProcess, QProcessEnvironment, QTimer
from PyQt5.QtWidgets import (
    QCheckBox, QComboBox, QFormLayout, QGroupBox, QHBoxLayout, QLabel, QLineEdit,
    QPushButton, QSpinBox, QTextEdit, QVBoxLayout, QWidget,
)

POKEYE_SETUP = os.path.expanduser('~/pokeye_ws/install/setup.bash')

# (label, start_oliwall, localization, tooltip)
OLIWALL_MODES = [
    ("Running already, with a map (FSM, Localization, Mapping)", 'false', 'true',
     "Oliwall was started from the other tabs and has a map. Pokeye is placed in\n"
     "Oliwall's map and localizes in its own copy of it. The FSM may restart\n"
     "Oliwall's simulation between states: Pokeye's ghost follows into each new\n"
     "Gazebo."),
    ("Running already, bare (Base/Full robot)", 'false', 'false',
     "Oliwall was started from the other tabs without a map: Pokeye stands in at its\n"
     "true pose (no Nav2) and appears in Oliwall's Gazebo and costmap, not in a map."),
    ("Start it here: localization + Nav2", 'true', 'true',
     "This tab starts Oliwall too (navi_wall move_robot.launch.py sim:=true), as\n"
     "`ros2 launch multi_robot_sim two_robot_sim.launch.py localization:=true`.\n"
     "Do not start another Oliwall simulation from the other tabs meanwhile."),
    ("Start it here: bare robot", 'true', 'false',
     "This tab starts Oliwall too (navi_wall oliwall_mobile_manipulator.launch.py\n"
     "sim:=true), without a map. Do not start another Oliwall simulation from the\n"
     "other tabs meanwhile."),
]

POKEYE_LOCALIZATION = [
    ("Auto", 'auto', "Own with a map (first two Oliwall choices with a map), else stand-in."),
    ("Own (as the real robot)", 'own',
     "Pokeye's RTAB-Map localizes in its own copy of Oliwall's database (copied again\n"
     "when Oliwall's map changed) and runs Nav2. Give it its initial pose with the\n"
     "one RViz's \"Pokeye Pose Estimate\"."),
    ("Stand-in (true pose, no Nav2)", 'stand_in',
     "Pokeye is placed in the map from its true Gazebo pose; no RTAB-Map, no Nav2."),
]

RVIZ_MODES = [
    ("One RViz (both robots)", 'one',
     "One RViz in Oliwall's domain: shared map, both robots' models, clouds, paths and\n"
     "footprints. Its Pokeye Pose Estimate / Pokeye Goal Pose tools act on Pokeye."),
    ("Each robot's own RViz", 'robots', "Oliwall's usual RViz windows plus a shared-map RViz."),
    ("None", 'none', "No RViz from this tab (the Viz tab still shows Pokeye)."),
]

STOP_KILL_AFTER_MS = 90000     # the launch's guard has long finished by then


class MultiRobotSimTab(QWidget):
    """The tab. `ui` is the main window, for its log helpers."""

    def __init__(self, ui):
        super().__init__()
        self.ui = ui
        self.process = None
        self.stopping = False
        self.status = {}
        self.oliwall_domain = os.environ.get('ROS_DOMAIN_ID', '')

        layout = QVBoxLayout(self)
        intro = QLabel(
            "Adds <b>Pokeye</b> (its own Gazebo, ROS domain and Gazebo partition, as on its "
            "own Jetson) and the link between the robots to Oliwall's simulation. Oliwall "
            f"runs in this UI's ROS domain (<b>{html.escape(self.oliwall_domain or 'unset')}"
            "</b>), so the other tabs (FSM, Viz, Base/Full Control) work on it as usual.")
        intro.setWordWrap(True)
        layout.addWidget(intro)

        options = QGroupBox("Options")
        form = QFormLayout(options)
        self.oliwall_combo = self._combo([(m[0], m[0], m[3]) for m in OLIWALL_MODES])
        self.oliwall_combo.currentIndexChanged.connect(self._update_hint)
        form.addRow("Oliwall:", self.oliwall_combo)
        self.pokeye_loc_combo = self._combo(POKEYE_LOCALIZATION)
        form.addRow("Pokeye localization:", self.pokeye_loc_combo)
        self.rviz_combo = self._combo(RVIZ_MODES)
        form.addRow("RViz:", self.rviz_combo)
        self.database_input = QLineEdit('rtabmap')
        self.database_input.setToolTip(
            "Oliwall's database (navi_wall/maps/<name>.db), copied for Pokeye's own\n"
            "localization. The FSM maps into rtabmap.")
        form.addRow("Oliwall's map database:", self.database_input)
        self.pokeye_domain_spin = QSpinBox()
        self.pokeye_domain_spin.setRange(1, 19)
        self.pokeye_domain_spin.setValue(12)
        self.pokeye_domain_spin.setToolTip(
            "Pokeye's ROS domain (navi_wall launches need 1-19). Must differ from this\n"
            "UI's. A Pokeye UI or FSM for this simulation runs in it.")
        form.addRow("Pokeye ROS domain:", self.pokeye_domain_spin)
        self.placeholder_check = QCheckBox("Placeholder box instead of robo_drill")
        self.placeholder_check.setToolTip("pokeye_stack:=placeholder: a box that only drives.")
        form.addRow("", self.placeholder_check)
        self.gui_check = QCheckBox("Show the Gazebo windows")
        self.gui_check.setToolTip(
            "headless:=false: Pokeye's Gazebo GUI (and Oliwall's, when started here).\n"
            "Off as on the real robots: RViz is what you look at.")
        form.addRow("", self.gui_check)
        layout.addWidget(options)

        controls = QHBoxLayout()
        self.start_button = QPushButton("Start Multi-Robot Sim")
        self.start_button.setMinimumWidth(200)
        self.start_button.clicked.connect(self.toggle)
        controls.addWidget(self.start_button)
        self.status_label = QLabel()
        self.status_label.setWordWrap(True)
        controls.addWidget(self.status_label, 1)
        layout.addLayout(controls)
        self.hint_label = QLabel()
        self.hint_label.setWordWrap(True)
        self.hint_label.setStyleSheet("color: #768390;")
        layout.addWidget(self.hint_label)

        log_header = QHBoxLayout()
        log_header.addWidget(QLabel("two_robot_sim output"))
        log_header.addStretch()
        log_header.addWidget(QLabel("Filter:"))
        self.filter_input = QLineEdit()
        self.filter_input.setPlaceholderText("Filter output lines...")
        self.filter_input.setMaximumWidth(200)
        log_header.addWidget(self.filter_input)
        clear_button = QPushButton("Clear")
        clear_button.setMaximumWidth(80)
        log_header.addWidget(clear_button)
        layout.addLayout(log_header)
        self.log = QTextEdit()
        self.log.setReadOnly(True)
        self.log.setAcceptRichText(True)
        self.log.setLineWrapMode(QTextEdit.WidgetWidth)
        self.log.setStyleSheet(
            "background-color: #22272e; color: #adbac7; border: 1px solid #444c56; "
            "font-family: 'Courier New', monospace; white-space: pre-wrap;")
        layout.addWidget(self.log, 1)
        ui.tab_filter_inputs[id(self.log)] = self.filter_input
        self.filter_input.textChanged.connect(lambda: ui._log_apply_filter(self.log))
        clear_button.clicked.connect(self._clear_log)

        self.kill_timer = QTimer(self)
        self.kill_timer.setSingleShot(True)
        self.kill_timer.timeout.connect(self._kill_if_still_running)
        self._update_hint()
        self._show_status()

    @staticmethod
    def _combo(items):
        combo = QComboBox()
        for i, (label, _value, tip) in enumerate(items):
            combo.addItem(label)
            combo.setItemData(i, tip, 3)   # Qt.ToolTipRole
        return combo

    def _mode(self):
        return OLIWALL_MODES[self.oliwall_combo.currentIndex()]

    def _update_hint(self):
        self.oliwall_combo.setToolTip(self._mode()[3])
        self.hint_label.setText(self._mode()[3].replace('\n', ' '))

    # ── output ──

    def _append(self, text, color=None):
        body = html.escape(text)
        self.ui._log_append(self.log, f"<span style='color: {color};'>{body}</span>" if color else body)

    def _clear_log(self):
        self.ui.tab_log_entries[id(self.log)] = []
        self.log.clear()

    def _on_output(self):
        if self.process is None:
            return
        data = self.process.readAllStandardOutput().data().decode(errors='replace')
        for line in data.split('\n'):
            if line.strip():
                self.ui._log_append(self.log, self.ui._ansi_to_html(line))
                self._track(line)

    def _track(self, line):
        """Progress for the status line, from the launch's own output."""
        if 'controllers up after' in line and 'wait_for_oliwall' in line:
            self.status['oliwall'] = ('ok', "Oliwall's controllers up")
        elif 'controllers not up after' in line:
            self.status['oliwall'] = ('warn', "Oliwall's controllers not up (Pokeye starts anyway)")
        elif '[pokeye_world-' in line and 'process started' in line and 'pokeye' not in self.status:
            self.status['pokeye'] = ('busy', 'Pokeye starting')
        elif '[pokeye_world-' in line and 'gantry_trajectory_controller: active' in line:
            self.status['pokeye'] = ('ok', 'Pokeye up')
        elif "ghost 'pokeye_ghost' spawned" in line or "Ghost 'pokeye_ghost' spawned" in line:
            self.status['ghost'] = ('ok', "Pokeye in Oliwall's Gazebo")
        elif 'oliwall_peer_link' in line and 'stopped publishing' in line:
            self.status['ghost'] = ('busy', "Oliwall's Gazebo gone; waiting for the next one")
        elif 'RuntimeError' in line or 'Caught exception' in line:
            self.status['error'] = ('error', 'launch refused to start (see the output)')
        self._show_status()

    def _show_status(self):
        colors = {'ok': '#57ab5a', 'warn': '#c69026', 'busy': '#539bf5', 'error': '#e5534b'}
        if self.process is None:
            self.status_label.setText("<span style='color: #768390;'>Not running.</span>")
            return
        if self.stopping:
            self.status_label.setText(
                "<span style='color: #c69026;'>Stopping (Ctrl-C sent; anything left is "
                "stopped 30 s later)...</span>")
            return
        parts = [f"<span style='color: {colors[kind]};'>{html.escape(text)}</span>"
                 for kind, text in (self.status[k] for k in ('error', 'oliwall', 'pokeye', 'ghost')
                                    if k in self.status)]
        self.status_label.setText(' · '.join(parts) or
                                  "<span style='color: #539bf5;'>Starting...</span>")

    # ── start / stop ──

    def toggle(self):
        if self.process is not None:
            self.stop()
        else:
            self.start()

    def _refuse(self, text):
        self._append(text, '#e5534b')
        self.status_label.setText(f"<span style='color: #e5534b;'>{html.escape(text)}</span>")

    def start(self):
        if not os.path.isfile(POKEYE_SETUP):
            self._refuse(f"Pokeye's workspace is not built ({POKEYE_SETUP} missing).")
            return
        a, b = self.oliwall_domain, str(self.pokeye_domain_spin.value())
        if not a.isdigit() or not 1 <= int(a) <= 19:
            self._refuse(f"This UI's ROS_DOMAIN_ID is {a or 'unset'}; Oliwall's simulation "
                         "needs 1-19. Start the UI from a robot shell.")
            return
        if a == b:
            self._refuse(f"Pokeye's ROS domain must differ from this UI's ({a}).")
            return
        label, start_oliwall, localization, _tip = self._mode()
        oliwall_gazebo = self.ui._this_robot_pids('ign gazebo') + self.ui._this_robot_pids('gz sim')
        if start_oliwall == 'true' and oliwall_gazebo:
            self._refuse("Oliwall's simulation is already running (started from another tab): "
                         "choose \"Running already\".")
            return
        if start_oliwall == 'false' and not oliwall_gazebo:
            self._append("No Oliwall simulation is running yet: Pokeye waits up to 120 s for "
                         "Oliwall's controllers, then starts anyway.", '#c69026')

        args = ['launch', 'multi_robot_sim', 'two_robot_sim.launch.py',
                f'start_oliwall:={start_oliwall}', f'localization:={localization}',
                f'oliwall_domain:={a}', f'pokeye_domain:={b}',
                f'pokeye_localization:={POKEYE_LOCALIZATION[self.pokeye_loc_combo.currentIndex()][1]}',
                f'rviz:={RVIZ_MODES[self.rviz_combo.currentIndex()][1]}',
                f"oliwall_database:={self.database_input.text().strip() or 'rtabmap'}",
                f"pokeye_stack:={'placeholder' if self.placeholder_check.isChecked() else 'robo_drill'}",
                f"headless:={'false' if self.gui_check.isChecked() else 'true'}"]
        self._append(f"▶ ros2 {' '.join(args)}", '#57ab5a')

        process = QProcess(self)
        process.setProcessChannelMode(QProcess.MergedChannels)
        env = QProcessEnvironment.systemEnvironment()
        env.insert('PYTHONUNBUFFERED', '1')
        env.insert('RCUTILS_LOGGING_BUFFERED_STREAM', '0')
        process.setProcessEnvironment(env)
        process.readyReadStandardOutput.connect(self._on_output)
        process.finished.connect(self._on_finished)
        self.process = process
        self.stopping = False
        self.status = {}
        process.start('ros2', args)
        self.start_button.setText("Stop Multi-Robot Sim")
        # Green = running, also for the tab bar and the close warning.
        self.start_button.setStyleSheet("background-color: #4CAF50; color: white; font-weight: bold;")
        self._set_options_enabled(False)
        self._show_status()

    def stop(self):
        if self.process is None or self.stopping:
            return
        pid = self.process.processId()
        self.stopping = True
        self.start_button.setEnabled(False)
        self.start_button.setText("Stopping...")
        self._append("⏹ Ctrl-C to two_robot_sim (its guard stops whatever is left 30 s later)",
                     '#c69026')
        try:
            # `ros2 launch` runs the launch in this process: SIGINT is its Ctrl-C.
            os.kill(pid, signal.SIGINT)
        except (ProcessLookupError, TypeError):
            pass
        self.kill_timer.start(STOP_KILL_AFTER_MS)
        self._show_status()

    def _kill_if_still_running(self):
        if self.process is not None and self.process.state() == QProcess.Running:
            self._append("two_robot_sim still running; killing it (its guard then stops "
                         "what is left)", '#e5534b')
            self.process.kill()

    def _on_finished(self, exit_code, _status):
        self.kill_timer.stop()
        self._append(f"two_robot_sim exited (code {exit_code})",
                     '#768390' if self.stopping else '#c69026')
        self.process.deleteLater()
        self.process = None
        self.stopping = False
        self.start_button.setEnabled(True)
        self.start_button.setText("Start Multi-Robot Sim")
        self.start_button.setStyleSheet("")
        self._set_options_enabled(True)
        self._show_status()

    def _set_options_enabled(self, enabled):
        for widget in (self.oliwall_combo, self.pokeye_loc_combo, self.rviz_combo,
                       self.database_input, self.pokeye_domain_spin, self.placeholder_check,
                       self.gui_check):
            widget.setEnabled(enabled)

    def detach(self):
        """Window closing: leave the simulation running (as every launch of this UI)."""
        if self.process is not None:
            self.process.setParent(None)
