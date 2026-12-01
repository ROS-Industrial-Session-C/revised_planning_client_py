"""The guide: a side panel on the left, next to the 3D view."""

from revised_planning_client_py.planning_web import help_text, pipeline_guide

WIDTH = 420  # pixels
BEFORE_PIPELINES = 2  # sections of help_text shown above the pipelines


class GuidePanel:
    def __init__(self, server, pipeline: str):
        gui = server.gui
        panel = server.gui.add_panel()
        with panel.add_tab('Guide'):
            gui.add_markdown(help_text.INTRO)
            for title, text in help_text.SECTIONS[:BEFORE_PIPELINES]:
                with gui.add_folder(title, expand_by_default=False):
                    gui.add_markdown(text)
            with gui.add_folder('Which pipeline?', expand_by_default=False):
                gui.add_markdown(pipeline_guide.CHOOSE)
                with gui.add_folder('The selected pipeline', expand_by_default=False):
                    self._name_md = gui.add_markdown('')
                    self._card_md = gui.add_markdown('')
                for name in pipeline_guide.CARDS:
                    with gui.add_folder(name, expand_by_default=False):
                        gui.add_markdown(pipeline_guide.card(name))
                with gui.add_folder('The steps', expand_by_default=False):
                    gui.add_markdown(pipeline_guide.STEPS)
                with gui.add_folder('Variants', expand_by_default=False):
                    gui.add_markdown(pipeline_guide.VARIANTS)
            for title, text in help_text.SECTIONS[BEFORE_PIPELINES:]:
                with gui.add_folder(title, expand_by_default=False):
                    gui.add_markdown(text)
        panel.dock_left()
        panel.set_width(WIDTH)
        panel.minimize()
        self._shown = ''
        self.show(pipeline)

    def show(self, pipeline: str) -> None:
        if pipeline == self._shown:
            return
        self._shown = pipeline
        self._name_md.content = f'**{pipeline}**'
        self._card_md.content = pipeline_guide.selected_card(pipeline)
