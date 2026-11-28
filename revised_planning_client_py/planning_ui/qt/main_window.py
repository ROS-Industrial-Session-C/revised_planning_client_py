"""The planning UI window. Only widgets: every decision is in session.Session."""

import math
from typing import List, Optional

from python_qt_binding.QtCore import QObject, Qt, Signal
from python_qt_binding.QtWidgets import (
    QAbstractItemView, QComboBox, QDoubleSpinBox, QFormLayout, QGridLayout, QGroupBox, QHBoxLayout,
    QHeaderView, QLabel, QLineEdit, QListWidget, QMainWindow, QPushButton, QSplitter, QTableWidget,
    QTableWidgetItem, QTextBrowser, QVBoxLayout, QWidget)

from revised_planning_client_py.planning_ui import planner_help
from revised_planning_client_py.planning_ui.model import MOVE_TYPES, Pose


class Bridge(QObject):
    """Runs callables posted from the ROS thread on the Qt thread."""

    call = Signal(object)

    def __init__(self):
        super().__init__()
        self.call.connect(lambda function: function())

    def post(self, function) -> None:
        self.call.emit(function)


def _spin(minimum, maximum, decimals, step, suffix='') -> QDoubleSpinBox:
    box = QDoubleSpinBox()
    box.setRange(minimum, maximum)
    box.setDecimals(decimals)
    box.setSingleStep(step)
    box.setSuffix(suffix)
    box.setKeyboardTracking(False)
    return box


def _button(text, slot, tip='') -> QPushButton:
    button = QPushButton(text)
    button.clicked.connect(lambda _checked=False: slot())
    if tip:
        button.setToolTip(tip)
    return button


def _set_combo(combo: QComboBox, items: List[str], current: str) -> None:
    combo.blockSignals(True)
    combo.clear()
    combo.addItems(items)
    if current in items:
        combo.setCurrentIndex(items.index(current))
    combo.blockSignals(False)


def _degrees(values) -> str:
    return ' '.join(f'{math.degrees(v):+.0f}' for v in values)


class MainWindow(QMainWindow):
    def __init__(self, bridge: Bridge):
        super().__init__()
        self.setWindowTitle('Tesseract planning UI')
        self.session = None
        self.bridge = bridge
        self._build()
        self.resize(1500, 950)

    def attach(self, session) -> None:
        self.session = session
        self.refresh('status')

    # ------------------------------------------------------------------
    # Layout
    # ------------------------------------------------------------------

    def _build(self) -> None:
        root = QWidget()
        layout = QVBoxLayout(root)

        # Settings of the whole program
        settings = QGroupBox('Robot and planner (robot, joints and IK solvers come from the planning server)')
        grid = QGridLayout(settings)
        self.environment_label = QLabel('—')
        self.group_combo = QComboBox()
        self.group_combo.currentTextChanged.connect(lambda t: t and self.session.set_group(t))
        self.solver_combo = QComboBox()
        self.solver_combo.setSizeAdjustPolicy(QComboBox.AdjustToContents)
        self.solver_combo.currentTextChanged.connect(self._solver_changed)
        self.pipeline_combo = QComboBox()
        self.pipeline_combo.addItems(planner_help.PIPELINE_NAMES)
        self.pipeline_combo.currentTextChanged.connect(lambda t: t and self.session.set_setting(pipeline=t))
        self.profiles_edit = QLineEdit()
        self.profiles_edit.editingFinished.connect(
            lambda: self.session.set_setting(profiles_file=self.profiles_edit.text().strip()))
        self.program_profile_combo = QComboBox()
        self.program_profile_combo.currentTextChanged.connect(
            lambda t: t and self.session.set_setting(profile=t))
        for column, (label, widget) in enumerate((
                ('Environment', self.environment_label), ('Group', self.group_combo),
                ('IK solver', self.solver_combo), ('Pipeline', self.pipeline_combo),
                ('Profiles file', self.profiles_edit), ('Program profile', self.program_profile_combo))):
            grid.addWidget(QLabel(label), 0, column)
            grid.addWidget(widget, 1, column)
        self.pipeline_summary = QLabel()
        grid.addWidget(self.pipeline_summary, 2, 0, 1, 6)
        layout.addWidget(settings)

        # Left: the program and the selected move. Right: what happens there, the planner, the plan.
        left = QSplitter(Qt.Vertical)
        left.addWidget(self._program_panel())
        left.addWidget(self._move_panel())
        right = QSplitter(Qt.Vertical)
        right.addWidget(self._preview_panel())
        right.addWidget(self._plan_panel())
        right.setStretchFactor(0, 3)
        right.setStretchFactor(1, 2)
        columns = QSplitter(Qt.Horizontal)
        columns.addWidget(left)
        columns.addWidget(right)
        columns.setStretchFactor(0, 2)
        columns.setStretchFactor(1, 3)
        layout.addWidget(columns, 1)

        self.status_label = QLabel()
        self.status_label.setWordWrap(True)
        layout.addWidget(self.status_label)
        self.setCentralWidget(root)

    def _program_panel(self) -> QWidget:
        box = QGroupBox('Program (starts at the arm\'s current pose)')
        layout = QVBoxLayout(box)
        self.move_list = QListWidget()
        self.move_list.currentRowChanged.connect(lambda row: self.session.select(row if row >= 0 else None))
        layout.addWidget(self.move_list)
        row = QHBoxLayout()
        row.addWidget(_button('+ Tool pose', lambda: self.session.add_current_tool_pose(),
                              'Cartesian waypoint at the tool pose of the selected waypoint (or of the arm now)'))
        row.addWidget(_button('+ Joints now', lambda: self.session.add_joint_target(),
                              'Joint waypoint at the arm\'s current joints'))
        layout.addLayout(row)
        row = QHBoxLayout()
        self.named_combo = QComboBox()
        self.named_combo.setToolTip('Named poses of the group (SRDF group states)')
        row.addWidget(self.named_combo, 1)
        row.addWidget(_button('+ Named pose', lambda: self.named_combo.currentText()
                              and self.session.add_named_pose(self.named_combo.currentText())))
        layout.addLayout(row)
        row = QHBoxLayout()
        for text, slot in (('Up', lambda: self.session.move_up()), ('Down', lambda: self.session.move_down()),
                           ('Duplicate', lambda: self.session.duplicate()), ('Delete', lambda: self.session.remove())):
            row.addWidget(_button(text, slot))
        layout.addLayout(row)

        files = QGroupBox('Program files (revised_planning_client_py/programs)')
        form = QGridLayout(files)
        self.load_combo = QComboBox()
        form.addWidget(self.load_combo, 0, 0)
        form.addWidget(_button('Load', lambda: self.load_combo.currentText()
                               and self.session.load(self.load_combo.currentText()),
                               'Runs build_program() from the current pose and reads the moves back'), 0, 1)
        self.save_edit = QLineEdit()
        self.save_edit.setPlaceholderText('program name, e.g. my_pick')
        form.addWidget(self.save_edit, 1, 0)
        form.addWidget(_button('Save', lambda: self.session.save(self.save_edit.text().strip()),
                               'Writes programs/<name>.py; only files written by the UI are overwritten'), 1, 1)
        layout.addWidget(files)
        return box

    def _move_panel(self) -> QWidget:
        box = QGroupBox('Selected move')
        layout = QVBoxLayout(box)
        form = QFormLayout()
        self.name_edit = QLineEdit()
        self.name_edit.editingFinished.connect(lambda: self.session.edit(name=self.name_edit.text().strip()))
        self.type_combo = QComboBox()
        self.type_combo.addItems(MOVE_TYPES)
        self.type_combo.currentTextChanged.connect(lambda t: t and self.session.edit(move_type=t))
        self.profile_combo = QComboBox()
        self.profile_combo.currentTextChanged.connect(lambda t: t and self.session.edit(profile=t))
        self.kind_label = QLabel('—')
        self.kind_label.setWordWrap(True)
        form.addRow('Name', self.name_edit)
        form.addRow('Move type', self.type_combo)
        form.addRow('Profile', self.profile_combo)
        form.addRow('Target', self.kind_label)
        layout.addLayout(form)

        self.pose_box = QGroupBox('Tool pose in the working frame (drag the marker in RViz, or type)')
        pose_form = QFormLayout(self.pose_box)
        self.position_spins = [_spin(-5, 5, 3, 0.01, ' m') for _ in range(3)]
        self.rpy_spins = [_spin(-180, 180, 1, 5, ' °') for _ in range(3)]
        for label, spin in zip(('x', 'y', 'z', 'roll', 'pitch', 'yaw'), self.position_spins + self.rpy_spins):
            pose_form.addRow(label, spin)
        pose_form.addRow(_button('Apply pose', self._apply_pose))
        layout.addWidget(self.pose_box)

        self.joint_box = QGroupBox('Joint target (exact: every pipeline must reach it)')
        self.joint_form = QFormLayout(self.joint_box)
        self.joint_spins: List[QDoubleSpinBox] = []
        self.joint_apply = _button('Apply joints', self._apply_joints)
        self.unpin_button = _button('Unpin (back to the tool pose)', lambda: self.session.unpin())
        layout.addWidget(self.joint_box)
        layout.addStretch(1)
        return box

    def _preview_panel(self) -> QWidget:
        box = QGroupBox('What the robot does at this waypoint')
        layout = QVBoxLayout(box)
        self.preview_label = QLabel('—')
        self.preview_label.setWordWrap(True)
        self.warning_label = QLabel()
        self.warning_label.setWordWrap(True)
        self.warning_label.setStyleSheet('color: #c62828; font-weight: bold')
        layout.addWidget(self.preview_label)
        layout.addWidget(self.warning_label)
        self.solution_table = QTableWidget(0, 5)
        self.solution_table.setHorizontalHeaderLabels(
            ['#', 'Joints (°)', 'State', 'Closest contact', 'Copies free'])
        self.solution_table.horizontalHeaderItem(1).setToolTip(
            'Of each configuration, the ±2π copy nearest the previous waypoint (the likeliest at the top)')
        self.solution_table.horizontalHeader().setSectionResizeMode(3, QHeaderView.Stretch)
        self.solution_table.setSelectionBehavior(QAbstractItemView.SelectRows)
        self.solution_table.setSelectionMode(QAbstractItemView.SingleSelection)
        self.solution_table.setEditTriggers(QAbstractItemView.NoEditTriggers)
        self.solution_table.itemSelectionChanged.connect(self._show_selected_solution)
        self.solution_table.verticalHeader().setVisible(False)
        for column in (0, 1, 2, 4):
            self.solution_table.horizontalHeader().setSectionResizeMode(column, QHeaderView.ResizeToContents)
        row = QHBoxLayout()
        row.addWidget(_button('Pin this solution', self._pin_selected,
                              'Turn the waypoint into this joint target: the preview becomes exact'))
        row.addStretch(1)
        self.help_text = QTextBrowser()
        tables = QSplitter(Qt.Horizontal)
        solutions = QWidget()
        solutions_layout = QVBoxLayout(solutions)
        solutions_layout.setContentsMargins(0, 0, 0, 0)
        solutions_layout.addWidget(self.solution_table)
        solutions_layout.addLayout(row)
        tables.addWidget(solutions)
        tables.addWidget(self.help_text)
        tables.setStretchFactor(0, 3)
        tables.setStretchFactor(1, 2)
        layout.addWidget(tables, 1)
        return box

    def _plan_panel(self) -> QWidget:
        box = QGroupBox('Plan (preview in the Workbench; nothing is executed)')
        layout = QVBoxLayout(box)
        row = QHBoxLayout()
        self.plan_button = _button('Plan', lambda: self.session.plan())
        row.addWidget(self.plan_button)
        row.addWidget(_button('Cancel', lambda: self.session.cancel_plan()))
        self.plan_label = QLabel()
        self.plan_label.setWordWrap(True)
        row.addWidget(self.plan_label, 1)
        layout.addLayout(row)
        self.plan_table = QTableWidget(0, 4)
        self.plan_table.setHorizontalHeaderLabels(['Move', 'Reached joints (°)', 'Error to the target', 'Compared with the preview'])
        self.plan_table.horizontalHeader().setSectionResizeMode(1, QHeaderView.Stretch)
        for column in (0, 2, 3):
            self.plan_table.horizontalHeader().setSectionResizeMode(column, QHeaderView.ResizeToContents)
        self.plan_table.verticalHeader().setVisible(False)
        self.plan_table.setEditTriggers(QAbstractItemView.NoEditTriggers)
        self.plan_table.setSelectionBehavior(QAbstractItemView.SelectRows)
        self.plan_table.itemSelectionChanged.connect(self._plan_row_selected)
        layout.addWidget(self.plan_table)
        return box

    # ------------------------------------------------------------------
    # Session events
    # ------------------------------------------------------------------

    def refresh(self, event: str) -> None:
        if self.session is None:
            return
        if event == 'status':
            self.status_label.setText(self.session.status)
        elif event in ('environment', 'joints'):
            self._refresh_settings()
            self._refresh_program()
        elif event == 'program':
            self._refresh_settings()
            self._refresh_program()
        elif event == 'selection':
            self._refresh_move()
        elif event == 'preview':
            self._refresh_preview()
        elif event == 'plan':
            self._refresh_plan()

    def _refresh_settings(self) -> None:
        s = self.session
        env = s.environment
        self.environment_label.setText(f'{env.environment_id} (revision {env.revision})' if env else 'not connected')
        _set_combo(self.group_combo, s.ik_groups(), s.program.group)
        group = s.group
        if group is not None:
            solvers = [f'{group.default_ik_solver} (default)'] + [x for x in group.ik_solvers if x != group.default_ik_solver]
            current = s.program.ik_solver or solvers[0]
            _set_combo(self.solver_combo, solvers, current)
            _set_combo(self.named_combo, sorted(group.named_states), self.named_combo.currentText())
        _set_combo(self.pipeline_combo, list(planner_help.PIPELINE_NAMES), s.program.pipeline)
        info = planner_help.pipeline(s.program.pipeline)
        self.pipeline_summary.setText(f'{s.program.pipeline}: {info.summary}.')
        if not self.profiles_edit.hasFocus():
            self.profiles_edit.setText(s.program.profiles_file)
        names = self._profile_names()
        _set_combo(self.program_profile_combo, names, s.program.profile)
        _set_combo(self.load_combo, s.available_programs(), self.load_combo.currentText())
        if s.saved_name and not self.save_edit.hasFocus():
            self.save_edit.setText(s.saved_name)

    def _profile_names(self) -> List[str]:
        try:
            return self.session.profiles.current().names()
        except Exception as error:  # noqa: BLE001
            self.status_label.setText(f'profiles file: {error}')
            return ['DEFAULT']

    def _refresh_program(self) -> None:
        s = self.session
        self.move_list.blockSignals(True)
        self.move_list.clear()
        for index, (label, move) in enumerate(zip(s.program.labels(), s.program.moves)):
            if move.is_cartesian:
                kind = 'Cartesian'
            elif move.target.pinned_from is not None:
                kind = 'pinned'
            else:
                kind = 'joints'
            self.move_list.addItem(f'{index + 1}. {label} — {kind}, {move.move_type}, {move.profile}')
        if s.selected is not None:
            self.move_list.setCurrentRow(s.selected)
        self.move_list.blockSignals(False)
        self._refresh_move()
        self._refresh_plan()

    def _refresh_move(self) -> None:
        s = self.session
        move = s.program.moves[s.selected] if s.selected is not None and s.selected < len(s.program.moves) else None
        for widget in (self.name_edit, self.type_combo, self.profile_combo, self.pose_box, self.joint_box):
            widget.setEnabled(move is not None)
        if move is None:
            self.kind_label.setText('—')
            return
        self.name_edit.setText(move.name)
        _set_combo(self.type_combo, list(MOVE_TYPES), move.move_type)
        _set_combo(self.profile_combo, self._profile_names(), move.profile)
        self.pose_box.setVisible(move.is_cartesian)
        self.joint_box.setVisible(not move.is_cartesian)
        if move.is_cartesian:
            self.kind_label.setText('Cartesian: the planner chooses the joint pose (see the right).')
            pose = move.target.pose
            for spin, value in zip(self.position_spins, pose.position):
                spin.blockSignals(True)
                spin.setValue(value)
                spin.blockSignals(False)
            for spin, value in zip(self.rpy_spins, pose.rpy()):
                spin.blockSignals(True)
                spin.setValue(math.degrees(value))
                spin.blockSignals(False)
        else:
            pinned = move.target.pinned_from is not None
            self.kind_label.setText('Joint target, pinned from a tool pose.' if pinned else 'Joint target.')
            self._joint_fields(move.target, s.group)
            self.unpin_button.setVisible(pinned)

    def _joint_fields(self, target, group) -> None:
        while self.joint_form.rowCount():
            self.joint_form.takeRow(0)
        self.joint_spins = []
        limits = {}
        if group is not None:
            limits = {n: (lo, hi) for n, lo, hi in zip(group.joint_names, group.lower_limits, group.upper_limits)}
        for name, value in zip(target.joint_names, target.positions):
            lo, hi = limits.get(name, (-2 * math.pi, 2 * math.pi))
            spin = _spin(math.degrees(lo), math.degrees(hi), 1, 5, ' °')
            spin.setValue(math.degrees(value))
            self.joint_spins.append(spin)
            self.joint_form.addRow(name, spin)
        self.joint_apply = _button('Apply joints', self._apply_joints)
        self.unpin_button = _button('Unpin (back to the tool pose)', lambda: self.session.unpin())
        self.joint_form.addRow(self.joint_apply)
        self.joint_form.addRow(self.unpin_button)

    def _refresh_preview(self) -> None:
        s = self.session
        preview = s.preview
        info = planner_help.pipeline(s.program.pipeline)
        self.solution_table.blockSignals(True)
        self.solution_table.setRowCount(0)
        self.warning_label.setText('')
        if preview is None:
            self.preview_label.setText('Select a move.')
            self.help_text.setHtml(self._pipeline_html(info))
            self.solution_table.blockSignals(False)
            return
        if preview.error:
            self.preview_label.setText(f'No preview: {preview.error}')
        elif preview.kind == 'joint':
            pose = preview.tcp_pose
            closest = (f'closest {preview.closest.link_a} – {preview.closest.link_b} '
                       f'{preview.closest.distance * 1000:.0f} mm' if preview.closest else
                       'nothing within 5 cm')
            self.preview_label.setText(
                f'<b>Exact.</b> {planner_help.PINNED_HELP}<br>Tool at '
                f'({pose.position[0]:.3f}, {pose.position[1]:.3f}, {pose.position[2]:.3f}) m; '
                f'{"<b>in collision</b>" if preview.in_collision else "collision-free"}, {closest}. '
                'Green ghost: this pose (red if colliding).')
        else:
            free = sum(1 for c in preview.configurations if c.free_members)
            self.preview_label.setText(
                f'<b>{planner_help.GUESS_LABEL}</b><br>{len(preview.configurations)} configurations '
                f'({len(preview.solutions)} joint poses with the ±2π copies), {free} with a collision-free '
                'pose. The ghost shows the selected row; select another to look at it, pin it to make it '
                'the target. Blue ghost after planning: the pose actually reached.')
            for row, config in enumerate(preview.configurations):
                solution = preview.solutions[config.best]
                state = ', '.join(config.notes) or 'free'
                closest = (f'{config.closest.link_a} – {config.closest.link_b} {config.closest.distance * 1000:.0f} mm'
                           if config.closest else '> 5 cm')
                self.solution_table.insertRow(row)
                for column, text in enumerate((str(row + 1), _degrees(solution.positions), state, closest,
                                               f'{config.free_members}/{len(config.members)}')):
                    item = QTableWidgetItem(text)
                    item.setData(Qt.UserRole, config.best)
                    self.solution_table.setItem(row, column, item)
                if config.best == preview.shown:
                    self.solution_table.selectRow(row)
        self.warning_label.setText(' '.join(preview.warnings))
        self.help_text.setHtml(self._pipeline_html(info, preview.kind))
        self.solution_table.blockSignals(False)

    @staticmethod
    def _pipeline_html(info, kind: Optional[str] = None) -> str:
        tips = ''.join(f'<li>{tip}</li>' for tip in info.tips)
        main = planner_help.PINNED_HELP if kind == 'joint' else info.cartesian_help
        return (f'<h4>{info.name}</h4><p>{info.summary}.</p><p><b>Cartesian waypoints:</b> {info.cartesian_help}</p>'
                + (f'<p><b>This waypoint:</b> {main}</p>' if kind == 'joint' else '')
                + (f'<ul>{tips}</ul>' if tips else '')
                + '<p><i>Seed for TrajOpt Cartesian waypoints: not available yet (TODO, needs a field in '
                  'the planning interface). Pin instead.</i></p>')

    def _refresh_plan(self) -> None:
        s = self.session
        view = s.plan_view
        self.plan_table.blockSignals(True)
        self.plan_table.setRowCount(0)
        if view is None:
            self.plan_label.setText('Not planned since the last change.')
            self.plan_table.blockSignals(False)
            return
        self.plan_label.setText(('✔ ' if view.result.successful else '✘ ') + view.result.message
                                + (f' — {view.result.task_times}' if view.result.task_times else ''))
        for row, (label, move, reached) in enumerate(zip(s.program.labels(), s.program.moves, view.reached)):
            error = f'{reached.error * 1000:.1f} mm' if move.is_cartesian else f'{math.degrees(reached.error):.2f} °'
            if not move.is_cartesian:
                compare = 'exact target'
            elif not reached.previewed:
                compare = 'no preview yet (select the move)'
            elif reached.differs_from_preview:
                compare = 'another configuration than previewed'
            else:
                compare = 'as previewed'
            self.plan_table.insertRow(row)
            for column, text in enumerate((f'{row + 1}. {label}', _degrees(reached.positions), error, compare)):
                self.plan_table.setItem(row, column, QTableWidgetItem(text))
        self.plan_table.blockSignals(False)

    # ------------------------------------------------------------------
    # Widget actions
    # ------------------------------------------------------------------

    def _solver_changed(self, text: str) -> None:
        if not text or self.session is None:
            return
        solver = '' if text.endswith('(default)') else text
        if solver != self.session.program.ik_solver:
            self.session.set_setting(ik_solver=solver)

    def _apply_pose(self) -> None:
        position = [spin.value() for spin in self.position_spins]
        roll, pitch, yaw = (math.radians(spin.value()) for spin in self.rpy_spins)
        self._guarded(lambda: self.session.edit(pose=Pose.from_rpy(position, roll, pitch, yaw)))

    def _apply_joints(self) -> None:
        self._guarded(lambda: self.session.edit(positions=[math.radians(s.value()) for s in self.joint_spins]))

    def _selected_solution(self) -> Optional[int]:
        items = self.solution_table.selectedItems()
        return items[0].data(Qt.UserRole) if items else None

    def _show_selected_solution(self) -> None:
        index = self._selected_solution()
        if index is not None:
            self.session.show_solution(index)

    def _pin_selected(self) -> None:
        index = self._selected_solution()
        if index is None:
            self.status_label.setText('select a solution first')
            return
        self.session.pin(index)

    def _plan_row_selected(self) -> None:
        rows = {i.row() for i in self.plan_table.selectedItems()}
        if rows:
            self.session.select(rows.pop())
            self.move_list.blockSignals(True)
            self.move_list.setCurrentRow(self.session.selected)
            self.move_list.blockSignals(False)

    def _guarded(self, action) -> None:
        try:
            action()
        except (ValueError, IndexError) as error:
            self.status_label.setText(str(error))
