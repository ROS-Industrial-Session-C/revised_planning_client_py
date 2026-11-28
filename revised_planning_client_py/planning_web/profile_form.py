"""The settings of one profile entry as Viser widgets, built from the message definition.

Nothing is sent while typing. ``changes()`` collects what differs from what was drawn.
A ● marks a setting that is written in the profile; the others show what the server uses.
"""

from typing import Any, Callable, Dict, List, Optional, Sequence

from revised_planning_client_py.planning_ui import profile_fields as fields
from revised_planning_client_py.planning_ui.profile_editor import RESET, EntryView, written
from revised_planning_client_py.planning_ui.profile_fields import format_value, parse_value
from revised_planning_client_py.planning_ui.profile_help import FIELD_HELP

NOT_SET = 'not set: '
ADD_NOTHING = '—'
PAIR_KEYS = ('first_link', 'second_link')


class ProfileForm:
    def __init__(self, gui, profile_type: str, view: EntryView, links: Sequence[str]):
        self._gui = gui
        self._links = sorted(links)
        self.message = fields.profile_class(profile_type)
        self._written = written(view.settings, self.message)
        self._collectors: List[Callable[[], Optional[tuple]]] = []
        self._block(self.message, view.effective, view.default, ())

    def changes(self) -> Dict[tuple, Any]:
        """Path -> new value or RESET. Raises ValueError for text that does not parse."""
        out = {}
        for collect in self._collectors:
            change = collect()
            if change is not None:
                out[change[0]] = change[1]
        return out

    def has_changes(self) -> bool:
        try:
            return bool(self.changes())
        except ValueError:
            return True

    # ------------------------------------------------------------------

    def _marked(self, path) -> bool:
        return any(other[:len(path)] == path for other in self._written)

    def _block(self, message, effective: Dict, default: Dict, prefix: tuple) -> None:
        for field in fields.describe(message):
            path = prefix + (field.name,)
            if field.kind == fields.BLOCK:
                marked = self._marked(path)
                with self._gui.add_folder(field.name + (' ●' if marked else ''), expand_by_default=marked):
                    self._block(field.message, effective.get(field.name) or {}, default.get(field.name) or {}, path)
                continue
            value, usual = effective.get(field.name), default.get(field.name)
            if field.kind == fields.BLOCKS:
                self._list(field, value or [], path)
            elif field.kind == fields.PLANNERS:
                self._planners(field, value or [], path)
            elif field.kind in (fields.BOOL, fields.ENUM):
                self._choice(field, value, usual, path)
            else:
                self._text(field, value, usual, path)

    def _label(self, name: str, path) -> str:
        return f'● {name}' if path in self._written else name

    @staticmethod
    def _hint(name: str, usual) -> str:
        help_text = FIELD_HELP.get(name, '')
        shown = format_value(usual) or 'not set'
        return f'{help_text} Default: {shown}.'.strip()

    def _choice(self, field, value, usual, path) -> None:
        unset = NOT_SET + (format_value(value) or '—')
        choices = list(field.choices) if field.kind == fields.ENUM else ['true', 'false']
        initial = format_value(value) if path in self._written else unset
        handle = self._gui.add_dropdown(self._label(field.name, path), [unset] + choices,
                                        initial_value=initial, hint=self._hint(field.name, usual))

        def collect():
            if handle.value == initial:
                return None
            if handle.value == unset:
                return path, RESET
            return path, parse_value(field.kind, handle.value)
        self._collectors.append(collect)

    def _text(self, field, value, usual, path) -> None:
        initial = format_value(value)
        handle = self._gui.add_text(self._label(field.name, path), initial,
                                    hint=self._hint(field.name, usual) + ' Empty the field to go back to it.')

        def collect():
            text = handle.value.strip()
            if text == initial:
                return None
            if not text:
                return path, RESET
            try:
                return path, parse_value(field.kind, text)
            except ValueError as error:
                raise ValueError(f'{field.name}: {error}') from None
        self._collectors.append(collect)

    def _list(self, field, items: List[Dict], path) -> None:
        keys = [f.name for f in fields.describe(field.message)]
        numbers = [k for k in keys if k not in PAIR_KEYS]
        pairs = tuple(keys[:2]) == PAIR_KEYS and len(numbers) == 1 and numbers[0] != 'reason'
        title = f'{self._label(field.name, path)} ({len(items)})'
        with self._gui.add_folder(title, expand_by_default=False):
            if not pairs:
                text = '\n'.join(f'- {item}' for item in items) or '*none*'
                self._gui.add_markdown(f'{text}\n\n*Edit this list in the YAML file.*')
                return
            value_key = numbers[0]
            rows = []
            for item in items:
                initial = format_value(item.get(value_key))
                handle = self._gui.add_text(f'{item.get("first_link")} – {item.get("second_link")}', initial,
                                            hint=f'{value_key}. Empty the field to remove the pair.')
                rows.append((item, handle, initial))
            self._gui.add_markdown(f'**Add a pair** (fill in the {value_key}):')
            links = self._links or [ADD_NOTHING]
            first = self._gui.add_dropdown('first link', links)
            second = self._gui.add_dropdown('second link', links)
            new_value = self._gui.add_text(value_key, '')

        def collect():
            if all(h.value.strip() == initial for _, h, initial in rows) and not new_value.value.strip():
                return None
            out = []
            for item, handle, _ in rows:
                if handle.value.strip():
                    out.append({**item, value_key: parse_value(fields.FLOAT, handle.value)})
            if new_value.value.strip():
                if first.value == second.value:
                    raise ValueError(f'{field.name}: choose two different links')
                pair = {'first_link': first.value, 'second_link': second.value}
                out = [row for row in out if {row['first_link'], row['second_link']} != set(pair.values())]
                out.append({**pair, value_key: parse_value(fields.FLOAT, new_value.value)})
            return path, out if out else RESET
        self._collectors.append(collect)

    def _planners(self, field, items: List[Dict], path) -> None:
        """OMPL runs one thread per entry of this list."""
        types = {f.name: f.message for f in fields.describe(field.message)}
        with self._gui.add_folder(f'{self._label(field.name, path)} ({len(items)}, one thread each)',
                                  expand_by_default=True):
            rows = []
            for number, item in enumerate(items, 1):
                kind, parameters = next(iter(item.items()))
                parameters = parameters or {}
                with self._gui.add_folder(f'{number}. {kind}', expand_by_default=False):
                    remove = self._gui.add_checkbox('remove', False)
                    inputs = []
                    for parameter in fields.describe(types[kind]):
                        initial = format_value(parameters.get(parameter.name))
                        inputs.append((parameter, self._gui.add_text(parameter.name, initial), initial))
                rows.append((kind, parameters, remove, inputs))
            add = self._gui.add_dropdown('Add planner', [ADD_NOTHING] + list(types))

        def collect():
            untouched = add.value == ADD_NOTHING and all(
                not remove.value and all(h.value.strip() == initial for _, h, initial in inputs)
                for _, _, remove, inputs in rows)
            if untouched:
                return None
            out = []
            for kind, parameters, remove, inputs in rows:
                if remove.value:
                    continue
                new = dict(parameters)
                for parameter, handle, initial in inputs:
                    text = handle.value.strip()
                    if text != initial:
                        if text:
                            new[parameter.name] = parse_value(parameter.kind, text)
                        else:
                            new.pop(parameter.name, None)
                out.append({kind: new})
            if add.value != ADD_NOTHING:
                out.append({add.value: {}})
            return path, out if out else RESET
        self._collectors.append(collect)
