#!/usr/bin/env bash
# Warn when WSLg shows every window in "COPY MODE". Prints nothing on native Linux and on a healthy WSLg; always exits 0.
#
# Cause (not this project): when WSLg starts, the shared-memory path between Linux and Windows (/mnt/shared_memory) can fail. WSLg then
# falls back to copying pixels and puts "[WARN: COPY MODE]" in the title of EVERY Linux window; windows are slower and cannot be snapped.
# The simulation itself is not affected. The signature is a line "rdp_allocate_shared_memory: Failed ..." in WSLg's compositor log.
# THIROVER_WESTON_LOG overrides the log path (tests).
log="${THIROVER_WESTON_LOG:-/mnt/wslg/weston.log}"
[[ -r "${log}" ]] && grep -q "rdp_allocate_shared_memory: Failed" "${log}" || exit 0
cat >&2 <<'MESSAGE'

WARNING: WSLg is in "COPY MODE" on this computer: windows (RViz, Gazebo, any Linux GUI app) will show "[WARN: COPY MODE]" in their title, are
slower and cannot be snapped. The shared-memory path of WSLg failed when WSL started; this is a WSL problem of the computer, not of this project,
and the simulation itself is not affected. To fix it:
  1. Close all windows. In Windows PowerShell run:  wsl --shutdown   and start WSL again.
  2. Still there? Run  wsl --update  and repeat step 1; if it persists, restart Windows.
  3. Check that C:\Users\<you>\.wslconfig has no "kernel=" line (a private kernel skips Microsoft's WSL updates).
Meanwhile you can work without windows:  ./scripts/run_training_simulation.sh --rviz false

MESSAGE
exit 0
