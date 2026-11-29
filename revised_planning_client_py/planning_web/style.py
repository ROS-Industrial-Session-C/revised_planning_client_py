"""A small stylesheet for the page, to make the settings easier to read.

Viser has no setting for fonts, spacing or the width of the names beside controls. These rules
rely on how Viser 1.1.1 (pinned in planning_web.Dockerfile) builds its page. A rule that stops
matching after an upgrade does nothing: that part then looks as Viser draws it.
"""

STYLE = '''<style>
/* The names beside controls: normal spacing, readable colour. Viser makes their column narrower
   with each folder level; here every level has the same width. The Profiles tab, which holds the
   long names, gets a wider one inside its folders (elsewhere it would shorten the joint sliders). */
.mantine-Flex-root > div:has(> .mantine-Text-root > label) { width: 8.5em !important; }
/* Viser gives each tab its own scroll area inside the panel's: the inner one with the mark. */
.mantine-ScrollArea-root .mantine-ScrollArea-root:has(.profiles-tab) .mantine-Paper-root[data-with-border]
  .mantine-Flex-root > div:has(> .mantine-Text-root > label) { width: 12.5em !important; }
.mantine-Text-root:has(> label) { letter-spacing: normal !important; font-size: 0.82em !important;
  line-height: 1.3em !important; color: var(--mantine-color-text) !important; font-weight: 400 !important; }
/* Rows closer together. */
div:has(> .mantine-Flex-root > div > .mantine-Text-root > label) { padding-bottom: 0.25em !important; }
/* Folder titles take their own line, so that a long one cannot cover what is under it. */
.mantine-Paper-root[data-with-border] > .mantine-Paper-root:first-child { position: static !important;
  transform: none !important; padding: 0.35em 0.6em !important; display: block; }
.mantine-Paper-root[data-with-border] { margin-top: 0.4em !important; margin-bottom: 0.4em !important; }
/* Viser keeps an empty spacer in a closed folder. */
.mantine-Paper-root[data-with-border] > div:nth-child(3) { display: none !important; }
/* A folder inside a folder: a line at the left instead of a second box. */
.mantine-Paper-root[data-with-border] .mantine-Paper-root[data-with-border] {
  border-width: 0 0 0 2px !important; border-radius: 0 !important; }
/* Tables (pair_margins): compact. */
.mantine-Table-table { font-size: 0.8rem !important; margin-bottom: 0.4em; }
.mantine-Table-th, .mantine-Table-td { padding: 0.15em 0.45em !important; overflow-wrap: anywhere; }
/* A dialog with a drawing in it: wide. */
.mantine-Modal-content:has(.wide-dialog) { flex: 0 0 min(92vw, 80em) !important; }
</style>'''

PROFILES_TAB_MARK = '<span class="profiles-tab"></span>'  # draws nothing; the rules look for it
