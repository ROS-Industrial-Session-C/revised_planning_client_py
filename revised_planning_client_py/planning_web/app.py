"""The browser UI around the shared planning session: the 3D view, the panel on the right and the
guide on the left.

Threads: Viser calls the widget callbacks on its own threads and ROS replies arrive on the executor
thread; both only ``post`` work. Everything that touches the session or the widgets runs in
``WebApp.run()`` (one thread), like the Qt window's event loop.
"""

import queue
import time
from typing import Callable, Dict

from revised_planning_client_py.planning_ui.model import Pose
from revised_planning_client_py.planning_ui.session import Session
from revised_planning_client_py.planning_web.guide_panel import GuidePanel
from revised_planning_client_py.planning_web.markers import ViserWaypoints
from revised_planning_client_py.planning_web.plan_panel import PlanPanel
from revised_planning_client_py.planning_web.profiles_panel import ProfilesPanel
from revised_planning_client_py.planning_web.program_tab import ProgramTab
from revised_planning_client_py.planning_web.scene import MeshLibrary, RobotLayer, ViserGhosts
from revised_planning_client_py.planning_web.scene_panel import ScenePanel
from revised_planning_client_py.planning_web.style import STYLE

SCENE_PERIOD = 0.25   # s between updates of the live robot
NOTICE_SECONDS = 8.0


class WebApp:
    def __init__(self, server, node, run: Callable, **session_args):
        self.server = server
        self._jobs: queue.Queue = queue.Queue()
        self.library = MeshLibrary()
        self.scene = RobotLayer(server, '/scene', self.library)
        self.link_poses: Dict[str, Pose] = {}
        self._scene_environment = None
        self.geometry_links: set = set()  # links with something to draw (and to collide with)
        self._scene_busy = False
        self._last_scene = 0.0
        self.ghosts = ViserGhosts(server, self.library)
        self.waypoints = None

        def markers_factory(_node, on_drag, on_select):
            self.waypoints = ViserWaypoints(server, self.link_poses.get, on_drag, on_select)
            return self.waypoints

        self.session = Session(node, self.post, lambda event: self.post(lambda: self.refresh(event)), run,
                               markers_factory=markers_factory, ghosts=self.ghosts, **session_args)
        self._build()
        server.scene.add_grid('/grid', width=4.0, height=4.0, cell_size=0.25, position=(0.0, 0.0, 0.0))
        server.on_client_connect(lambda client: self.post(lambda: self._aim(client)))

    def _build(self) -> None:
        server, gui, s = self.server, self.server.gui, self.session
        gui.configure_theme(control_width='large')
        gui.add_html(STYLE)
        self.status_md = gui.add_markdown('connecting…')
        self.camera_btn = gui.add_button('Reset camera', color='gray', hint='Turns your view back to the '
                                         'starting viewpoint. It changes nothing else.')
        self.guide = GuidePanel(server, s.program.pipeline)
        # Above the tabs: always at the same place, however long a program gets.
        with gui.add_folder('Plan and preview'):
            self.plan_panel = PlanPanel(server, s, self.post, self._guarded, self._notify, self.link_poses.get,
                                        self._why_not_plan)
        tabs = gui.add_tab_group()
        with tabs.add_tab('Program'):
            self.program_tab = ProgramTab(server, s, self.post, self._guarded, self._notify)
        with tabs.add_tab('Profiles'):
            self.profiles = ProfilesPanel(server, s, self.post, self._guarded, self._notify,
                                          lambda: self.geometry_links)
        with tabs.add_tab('Scene'):
            self.scene_panel = ScenePanel(server, s, self.post, self._guarded, self._notify, self.link_poses)
        self.waypoint_info = self.program_tab.waypoint_info

        @self.camera_btn.on_click
        def _(event):
            if event.client is not None:
                self.post(lambda: self._aim(event.client))

    def _why_not_plan(self) -> str:
        if self.profiles.has_pending():
            return 'A profile change is still being applied: press Plan again.'
        return ''

    def _aim(self, client) -> None:
        """Camera on the work area: the group's base, seen from the front and above."""
        base = self.link_poses.get(self.session.group.base_link) if self.session.group else None
        x, y, z = base.position if base else (0.0, 0.0, 0.8)
        client.camera.up_direction = (0.0, 0.0, 1.0)
        client.camera.position = (x + 1.6, y - 1.6, z + 1.1)
        client.camera.look_at = (x, y, z + 0.3)

    # ------------------------------------------------------------------
    # Loop
    # ------------------------------------------------------------------

    def post(self, function) -> None:
        self._jobs.put(function)

    def run(self, keep_running: Callable[[], bool]) -> None:
        while keep_running():
            try:
                job = self._jobs.get(timeout=0.05)
            except queue.Empty:
                job = None
            if job is not None:
                try:
                    job()
                except Exception as error:  # noqa: BLE001  keep the UI alive, say what failed
                    self._status(f'error: {error}')
            self._tick()

    def _tick(self) -> None:
        now = time.monotonic()
        if now - self._last_scene > SCENE_PERIOD and not self._scene_busy:
            self._last_scene = now
            self._update_scene()
        self.plan_panel.tick(now)
        self.profiles.tick(now)
        self.scene_panel.tick()

    # ------------------------------------------------------------------
    # Live scene: every link of the environment at the robot's current joints
    # ------------------------------------------------------------------

    def _update_scene(self) -> None:
        s = self.session
        group = s.group
        positions = s.current_positions()
        if group is None or positions is None:
            return
        env = s.environment
        # A restarted planning server can come back with the same revision and other objects.
        drawn = (env.environment_id, env.revision, s.server_ids)
        if self._scene_environment != drawn:
            self._scene_environment = drawn
            self._scene_busy = True

            def visuals(result, error):
                self._scene_busy = False
                if error:
                    self._status(f'no scene: {error}')
                    self._scene_environment = None
                    return
                self._status('drawing the 3D scene: the page answers again in a few seconds…')
                self.scene.set_visuals(result)
                self.scene.tint(o.name for o in s.scene_objects)
                self.geometry_links = {visual.link_name for visual in result}
                self._status(self.session.status)
                self.profiles.refresh()
            s.kinematics.visuals([], lambda result, error: self.post(lambda: visuals(result, error)))
            return
        self._scene_busy = True

        def poses(fk, error):
            self._scene_busy = False
            if error:
                return
            first = not self.link_poses
            self.link_poses.clear()
            self.link_poses.update(zip(fk.link_names, fk.link_poses))
            self.scene.show(fk.link_names, fk.link_poses)
            if first and self.waypoints is not None:
                self.waypoints.refresh()
        s.kinematics.fk(group.name, group.joint_names, positions, lambda fk, e: self.post(lambda: poses(fk, e)),
                        check_collision=False, link_poses=True, all_links=True)

    # ------------------------------------------------------------------
    # Session events
    # ------------------------------------------------------------------

    def refresh(self, event: str) -> None:
        tab = self.program_tab
        self.guide.show(self.session.program.pipeline)
        if event == 'status':
            self._status(self.session.status)
        elif event in ('environment', 'joints', 'program'):
            tab.refresh_settings()
            tab.refresh_list()
            tab.refresh_selected()
            self.waypoint_info.refresh_help()
            self.profiles.refresh()
            self.plan_panel.refresh()
        elif event == 'selection':
            self.plan_panel.pause()
            tab.refresh_list()
            tab.refresh_selected()
            self.profiles.refresh()
        elif event == 'profiles':
            tab.refresh_settings()
            tab.refresh_list()
            tab.refresh_selected()
            self.profiles.refresh()
        elif event == 'planning':
            self.plan_panel.refresh_planning()
        elif event == 'scene':
            self.scene.tint(o.name for o in self.session.scene_objects)
            self.scene_panel.refresh()
        elif event == 'check':
            self.plan_panel.checks.refresh()
        elif event == 'execution':
            self.plan_panel.refresh_execution()
        elif event == 'executed':
            self.plan_panel.execute.finished()
            self.plan_panel.refresh()
        elif event == 'preview':
            self.waypoint_info.refresh()
        elif event == 'plan':
            self.plan_panel.refresh()

    def _status(self, text: str) -> None:
        self.status_md.content = f'**Status:** {text}'

    def _notify(self, title: str, body: str, color: str) -> None:
        for client in self.server.get_clients().values():
            client.add_notification(title, body, color=color, auto_close_seconds=NOTICE_SECONDS)

    def _guarded(self, action) -> None:
        try:
            action()
        except (ValueError, IndexError, OSError) as error:
            self._status(str(error))
            self._notify('Not done', str(error), 'red')
