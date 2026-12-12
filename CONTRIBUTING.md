# Contributing

A useful first change is a reproducible driving failure. Open an issue with the traffic seed, ordered stops, model, assistance setting, weather, drill and simulated time. Include the actual and expected behavior. Report collisions, lane exits, red lights and timeouts, even if the car recovers.

For a code change, create a branch and keep the pull request focused on one behavior. Run `python3 tools/check-release.py` with Python 3 and Node.js installed. Rebuild the offline file with `bash tools/build-studio-web.sh` when changing browser code, physics, weights or rendering. For a native change also run the CMake checks from the README. Give the Unity version and Play mode result for scene changes.

## Good experiments

* Test a new route in normal traffic, then repeat with frequent mistakes. Distinguish timeouts from collisions.
* Compare a camera-model change on the same starting conditions with and without assistance.
* Run the Unity smoke test and report vehicle motion, camera output and first incident.

Keep training seeds separate from evaluation seeds. Preserve the original test conditions for comparisons and disclose any supervisor changes. Keep local recordings, credentials, Unity caches and full training logs out of commits. Include permission and attribution for outside assets.
