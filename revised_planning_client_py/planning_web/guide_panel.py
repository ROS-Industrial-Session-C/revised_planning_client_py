"""The guide: a side panel on the left, next to the 3D view."""

from revised_planning_client_py.planning_web import help_text

WIDTH = 420  # pixels


def show_guide(server) -> None:
    panel = server.gui.add_panel()
    with panel.add_tab('Guide'):
        server.gui.add_markdown(help_text.INTRO)
        for title, text, expanded in help_text.SECTIONS:
            with server.gui.add_folder(title, expand_by_default=expanded):
                server.gui.add_markdown(text)
    panel.dock_left()
    panel.set_width(WIDTH)
