# Sourced by entrypoint.sh, by ~/.bashrc and, through BASH_ENV, by non-interactive shells.
source /opt/revised_planning_client/install/setup.bash

# Optional: a colcon workspace mounted over the image, e.g. to run code under development.
# Its packages take precedence over the ones in the image.
if [[ -n "${WORKSPACE_SETUP:-}" && -f "${WORKSPACE_SETUP}" ]]; then
  source "${WORKSPACE_SETUP}"
fi
