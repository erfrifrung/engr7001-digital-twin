# Lab PC recovery pack (11 Dec 2026)

The lab PC engr7001-MS-7C96 was corrupted on 11 Dec 2026. This folder is the recovery copy.

- REBUILD_RUNBOOK_11DEC.md: step-by-step rebuild of the lab PC (OS, ROS, xArm, ROCm, clones, builds, calibrations).
- LOST_AND_RECOVERABLE_11DEC.md: what survived where, and what is lost.
- drive_only/: files that existed only on Google Drive (copied here so GitHub has them too)
  - wp3_v3.4-overnight-11dec_patches/: 0001-0004 (`git am` on engr7001-perception 9fa5f16). 0003 tick_profile and 0004 WP3_ASYNC_TICK were lab-PC only.
    Also pushed as engr7001-perception branch claude/project-thread-rbpp9b.
  - live_twin_4dec_snapshot/: live ~/digital_twin_v5 etee_hold.py (Etee mirror), twin.sh, CLAUDE.md as of 4 Dec ~18:15. Arm motion code: reference only.
  - calibration_4dec_STALE/, calibration_2dec_wrist/: old calibration for comparison only.
- project_files/: reports, figures, patches and handoff notes from the Claude project (the 16 MB tour video stays on Drive/project files).
- git_bundles/ (Drive copy only): full git bundles of all three repos, every branch and tag. Restore: `git clone <name>.bundle`.
