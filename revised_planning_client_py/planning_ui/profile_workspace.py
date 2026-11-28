"""The profile files of a session: loaded, edited, saved. Runs on the UI thread; no rclpy.

Edits stay with their file until it is saved or reverted, also while another file is selected.
"""

import os
from typing import Any, Callable, Dict, List, Optional, Sequence

from revised_planning_client_py.planning_ui import paths, profile_fields
from revised_planning_client_py.planning_ui.profile_editor import ProfileEditor
from revised_planning_client_py.planning_ui.profile_groups import MOVE, Group
from revised_planning_client_py.planning_ui.profile_set import ProfileSet
from revised_planning_client_py.planning_ui.program_file import check_module_name
from revised_planning_client_py.profiles import profile_dictionary

SAVE_FOLDER = 'profiles'


class ProfileWorkspace:
    def __init__(self, program: Callable, resolve_message: Callable, post: Callable,
                 changed: Callable[[], None]):
        """``program()``: the session's program. ``resolve_message(dictionary, done)``: the
        server's effective profiles (done on any thread). ``changed()``: the settings changed."""
        self._program = program
        self._resolve_message = resolve_message
        self._post = post
        self._changed = changed
        self._sets: Dict[str, ProfileSet] = {}
        self.editor = ProfileEditor(self._resolve)
        self.busy = False  # an edit is being checked

    @property
    def file(self) -> str:
        return self._program().profiles_file

    def current(self) -> ProfileSet:
        """The set of the program's profiles file; raises when the file cannot be read."""
        key = self.file
        known = self._sets.get(key)
        if known is not None and (known.dirty or not known.stale()):
            return known
        loaded = ProfileSet.load(paths.resolve_package_path(key)) if key else ProfileSet()
        self._sets[key] = loaded
        return loaded

    def dirty_files(self) -> List[str]:
        return [name or '(no file)' for name, profiles in self._sets.items() if profiles.dirty]

    def names(self) -> List[str]:
        try:
            return self.current().names()
        except (OSError, ValueError):
            return ['DEFAULT']

    def lookup_name(self, group: Group, selected: Optional[int]) -> str:
        """The name ``group`` is looked up by for the selected move."""
        program = self._program()
        if group.scope == MOVE and selected is not None and selected < len(program.moves):
            return program.moves[selected].profile
        return program.profile

    def users(self, group: Group, name: str) -> str:
        """Who is affected by settings under ``name``."""
        program = self._program()
        if group.scope != MOVE:
            return 'the whole program' if program.profile == name else 'nothing in this program'
        moves = [str(i + 1) for i, move in enumerate(program.moves) if move.profile == name]
        if not moves:
            return 'no waypoint'
        return f'waypoint{"s" if len(moves) > 1 else ""} {", ".join(moves)}'

    # ------------------------------------------------------------------

    def view(self, group: Group, name: str, done: Callable) -> None:
        self.editor.view(self.current(), group.namespace, name, group.profile_type, done)

    def apply(self, group: Group, name: str, changes: Dict, done: Callable) -> None:
        if self.busy:
            done(None, 'the previous change is still being checked')
            return
        profiles = self.current()
        self.busy = True

        def finished(report, error):
            self.busy = False
            done(report, error)
            if not error:
                self._changed()
        self.editor.apply(profiles, group.namespace, name, group.profile_type, changes, finished)

    def copy(self, group: Group, source: str, target: str) -> None:
        """A new profile name with copies of every entry of ``source``; at least one entry for
        ``group``, so that the name is defined."""
        profiles = self.current()
        profiles.copy_name(source, target)
        if not profiles.has_entry(group.namespace, target, group.profile_type):
            names = profiles.spec.setdefault(group.namespace, {})
            if names.get(target) is None:
                names[target] = {}
            names[target][group.profile_type] = {}
        self._changed()

    def revert(self) -> None:
        self.current().revert()
        self._changed()

    def save(self, name: str) -> str:
        """Save as ``profiles/<name>_profile.yaml`` in the source directory and use that file.
        Returns the path as the program refers to it."""
        name = name[:-len('_profile')] if name.endswith('_profile') else name
        check_module_name(name)
        relative = f'{SAVE_FOLDER}/{name}_profile.yaml'
        profiles = self.current()
        old = self.file
        profiles.save(os.path.join(paths.source_dir(), relative))
        self._sets.pop(old, None)
        self._sets[relative] = profiles
        self._program().profiles_file = relative
        return relative

    # ------------------------------------------------------------------

    def _resolve(self, profile_type: str, settings: Sequence[Dict[str, Any]], done: Callable) -> None:
        try:
            message = profile_dictionary(
                {'editor': {f'entry{i}': {profile_type: one} for i, one in enumerate(settings)}})
        except (ValueError, TypeError, AssertionError, OverflowError) as error:
            done(None, str(error))
            return

        def reply(effective, error):
            def deliver():
                if error:
                    done(None, error.replace('editor/entry1: ', '').replace('editor/entry0: ', ''))
                    return
                done([profile_fields.to_plain(getattr(entry.profile, profile_type)[0])
                      for entry in effective.entries], None)
            self._post(deliver)

        self._resolve_message(message, reply)
