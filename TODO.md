# TODO

Open work on `libsurvive_ros2`. Findings come from runs with 14 trackers and 3 base stations on 2026-12-14 and 2026-12-15.

- [ ] **Reference base station check:** it only tests that the ID is in `config.json`, not that the base station is on or visible, and it runs only once, 15 s after start. In the runs of 2026-12-14 and 2026-12-15, `Using LH … as reference lighthouse` appeared 2–4 times per run even with the global scene solver off, always for `12028cd5`. What triggers it is unknown.
- [ ] **Pose pauses of ~0.32 s** on almost all trackers while IMU data keeps arriving. Candidate cause: the worker thread publishes `/tf` itself, and libsurvive keeps only the newest pose per tracker, so poses are lost while a publish blocks. Fix: a separate publishing thread.
- [ ] **Crash when a dongle disconnects:** libsurvive aborts (`usbi_mutex_lock` assertion) and all trackers go down. The crash is in libsurvive, possibly an upstream fix.
- [ ] **Node keeps running without data** when libsurvive stops on its own. Log why the worker loop ends, and exit non-zero (low priority, not observed).
- [ ] **Commit the timestamp patch** (`patches/0001-…`, `CMakeLists.txt`) and the node-side clamp (`component.cpp`, `component.hpp`). Both are built and working, but uncommitted.
