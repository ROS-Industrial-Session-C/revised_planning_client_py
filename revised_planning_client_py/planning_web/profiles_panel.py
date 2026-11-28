"""The Profiles tab: the settings the selected waypoint is planned with, and editing them."""

from typing import Callable, List, Optional, Sequence

from revised_planning_client_py.planning_ui.profile_editor import ApplyReport, EntryView
from revised_planning_client_py.planning_ui.profile_groups import MOVE, Group, groups_for
from revised_planning_client_py.planning_ui.profile_set import dump
from revised_planning_client_py.planning_web.profile_form import ProfileForm

NONE = '—'
ASKING = '\n\n*Asking the server…*'


class ProfilesPanel:
    def __init__(self, server, session, post: Callable, guarded: Callable, notify: Callable,
                 links: Callable[[], Sequence[str]]):
        """Draws into the current GUI container."""
        self._gui = server.gui
        self._session = session
        self._post = post
        self._guarded = guarded
        self._notify = notify
        self._links = links
        self._groups: List[Group] = []
        self._group_key = None      # (task, type) chosen
        self._form: Optional[ProfileForm] = None
        self._form_folder = None
        self._shown = None          # what the form shows
        self._info = self._warning = ''
        self._request = 0
        self.loading = False        # the form waits for the server
        self.visible_revision = 0   # bumped when the settings changed: draw again
        self._build()

    # ------------------------------------------------------------------

    def _build(self) -> None:
        gui = self._gui
        self.file_md = gui.add_markdown('')
        self.move_dd = gui.add_dropdown('Waypoint', [NONE])
        self.group_dd = gui.add_dropdown('Settings', [NONE])
        self.info_md = gui.add_markdown('')
        with gui.add_folder('Own copy for this waypoint or program', expand_by_default=False):
            self.copy_md = gui.add_markdown('')
            self.copy_txt = gui.add_text('New name', '')
            self.copy_btn = gui.add_button('Copy and use it')
        self.apply_btn = gui.add_button('Apply changes', color='green')
        self.discard_btn = gui.add_button('Discard changes')
        self.result_md = gui.add_markdown('')
        self.settings_folder = gui.add_folder('Settings (● = written in the profile)')
        with gui.add_folder('This entry as YAML', expand_by_default=False):
            self.yaml_md = gui.add_markdown('')
        with gui.add_folder('Profiles file', expand_by_default=False):
            self.save_txt = gui.add_text('Save as', 'tuned', hint='profiles/<name>_profile.yaml')
            self.save_btn = gui.add_button('Save profiles')
            self.revert_btn = gui.add_button('Revert to the file', color='red')
        self._wire()

    def _wire(self) -> None:
        @self.move_dd.on_update
        def _(event):
            if event.client is not None and self.move_dd.value != NONE:
                index = int(self.move_dd.value.split('.')[0]) - 1
                self._post(lambda: self._guarded(lambda: self._session.select(index)))

        @self.group_dd.on_update
        def _(event):
            if event.client is not None:
                title = self.group_dd.value
                self._post(lambda: self._guarded(lambda: self._choose(title)))

        for button, action in ((self.apply_btn, self._apply), (self.discard_btn, self._discard),
                               (self.copy_btn, self._copy), (self.save_btn, self._save),
                               (self.revert_btn, self._revert)):
            button.on_click(lambda _event, action=action: self._post(lambda: self._guarded(action)))

    def has_pending(self) -> bool:
        return self._form is not None and self._form.has_changes()

    # ------------------------------------------------------------------

    def refresh(self) -> None:
        """After a change of program, selection or profiles."""
        s = self._session
        if s.group is None:
            return
        program = s.program
        try:
            profiles = s.profiles.current()
        except (OSError, ValueError) as error:
            self.file_md.content = f'**Cannot read the profiles file:** {error}'
            return
        state = '**unsaved changes**' if profiles.dirty else 'as in the file'
        self.file_md.content = f'`{program.profiles_file or "(no profiles file)"}`: {state}'

        labels = [f'{i + 1}. {move.name or ("Cartesian" if move.is_cartesian else "Joint")} · {move.profile}'
                  for i, move in enumerate(program.moves)]
        self._set_options(self.move_dd, labels or [NONE],
                          labels[s.selected] if s.selected is not None and s.selected < len(labels) else None)

        self._groups = list(groups_for(program.pipeline))
        titles = [self._title(g) for g in self._groups]
        chosen = self._chosen()
        self._set_options(self.group_dd, titles, self._title(chosen))
        self._show(chosen)

    @staticmethod
    def _set_options(handle, options, value) -> None:
        if tuple(handle.options) != tuple(options):
            handle.options = options
        handle.value = value if value in options else options[0]

    @staticmethod
    def _title(group: Group) -> str:
        return f'{group.title} [{"waypoint" if group.scope == MOVE else "program"}]'

    def _chosen(self) -> Group:
        for group in self._groups:
            if (group.namespace, group.profile_type) == self._group_key:
                return group
        # By default the first planner group: what decides how the move is planned.
        return next((g for g in self._groups if g.profile_type != 'min_length'), self._groups[0])

    def _choose(self, title: str) -> None:
        for group in self._groups:
            if self._title(group) == title:
                self._group_key = (group.namespace, group.profile_type)
                self._show(group)

    def _show(self, group: Group) -> None:
        s = self._session
        name = s.profiles.lookup_name(group, s.selected)
        profiles = s.profiles.current()
        by = "the selected waypoint's" if group.scope == MOVE else "the program's"
        users = s.profiles.users(group, name)
        lines = [f'*{group.about}*', '',
                 f'Looked up by {by} profile **{name}**: used by **{users}**.']
        if group.scope != MOVE:
            lines.append('A waypoint\'s own profile does not change these settings.')
        if not profiles.has_entry(group.namespace, name, group.profile_type):
            lines.append(f'\n**{name}** has no entry here, so the server uses Tesseract\'s built-in '
                         'defaults (not the DEFAULT entry). Applying a change creates the entry.')
        self.copy_md.content = (f'Settings under a name are shared. This copies everything under **{name}** to a '
                                'new name and gives it to '
                                + ('the selected waypoint.' if group.scope == MOVE else 'the program.'))
        self.copy_btn.disabled = group.scope == MOVE and s.selected is None
        shown = (s.profiles.file, group.namespace, group.profile_type, name,
                 repr(profiles.entry(group.namespace, name, group.profile_type)))
        self._info = '\n'.join(lines)
        if shown == self._shown:
            self.info_md.content = self._info + (ASKING if self.loading else self._warning)
            return
        if self.has_pending():
            self._notify('Changes discarded', 'Profile changes that were not applied are gone.', 'yellow')
        self._shown = shown
        self._clear_form()
        self._warning = ''
        self.loading = True
        self.info_md.content = self._info + ASKING
        self.result_md.content = ''
        self._request += 1
        request = self._request

        def viewed(view: Optional[EntryView], error: Optional[str]):
            if request != self._request:
                return
            self.loading = False
            if error:
                self._shown = None  # try again at the next refresh
                self.info_md.content = f'{self._info}\n\n**No settings:** {error}'
                return
            self._draw(group, name, view)
        s.profiles.view(group, name, viewed)

    def _draw(self, group: Group, name: str, view: EntryView) -> None:
        warning = ''
        if view.implicit:
            warning = ('\n\n⚠ **Changed although not written** (setting part of a block replaces it):\n'
                       + '\n'.join(f'- {line}' for line in view.implicit))
        self._warning = warning
        self.info_md.content = self._info + warning
        self._clear_form()
        with self.settings_folder:
            self._form_folder = self._gui.add_folder(f'{name}: {group.profile_type}')
        with self._form_folder:
            self._form = ProfileForm(self._gui, group.profile_type, view, self._links())
        yaml_text = dump({group.namespace: {name: {group.profile_type: view.settings}}}) if view.exists \
            else '(no entry)\n'
        self.yaml_md.content = f'```yaml\n{yaml_text}```'

    def _clear_form(self) -> None:
        self._form = None
        if self._form_folder is not None:
            self._form_folder.remove()
            self._form_folder = None

    # ------------------------------------------------------------------
    # Actions
    # ------------------------------------------------------------------

    def _apply(self) -> None:
        s = self._session
        if self._form is None:
            return
        changes = self._form.changes()
        if not changes:
            self._notify('Nothing to apply', 'No setting was changed.', 'yellow')
            return
        group = self._chosen()
        name = s.profiles.lookup_name(group, s.selected)
        self._form = None  # applied or rejected: not pending any more

        def applied(report: Optional[ApplyReport], error: Optional[str]):
            self._shown = None
            if error:
                self.refresh()
                self.result_md.content = f'✘ **Rejected, nothing changed:** {error}'
                self._notify('Settings rejected', error, 'red')
                return
            self.refresh()
            lines = [f'✔ Applied to **{name}**. Plan again to see the effect.']
            if report.kept:
                lines.append('\nAlso written, so that nothing else changes (the server would otherwise have '
                             'changed them):')
                lines += [f'- {line}' for line in report.kept]
            if report.notes:
                lines.append('\nThe server also changes:')
                lines += [f'- {line}' for line in report.notes]
            lines += [f'\n⚠ **{block}** is switched off: your change does nothing until you set its '
                      '**enabled** to true.' for block in report.inactive]
            self.result_md.content = '\n'.join(lines)
            self._notify('Settings applied', f'{group.profile_type} of {name}', 'green')
        s.profiles.apply(group, name, changes, applied)

    def _discard(self) -> None:
        self._form = None
        self._shown = None
        self.refresh()

    def _copy(self) -> None:
        s = self._session
        group = self._chosen()
        source = s.profiles.lookup_name(group, s.selected)
        target = self.copy_txt.value.strip()
        s.profiles.copy(group, source, target)
        if group.scope == MOVE:
            s.edit(profile=target)
        else:
            s.set_setting(profile=target)
        self.copy_txt.value = ''
        self._notify('Profile copied', f'{source} → {target}', 'green')

    def _save(self) -> None:
        path = self._session.profiles.save(self.save_txt.value.strip())
        self._shown = None
        self._session.set_setting(profiles_file=path)
        self._notify('Profiles saved', path, 'green')

    def _revert(self) -> None:
        self._form = None
        self._shown = None
        self._session.profiles.revert()
        self._notify('Reverted', 'The profiles are as in the file again.', 'yellow')
