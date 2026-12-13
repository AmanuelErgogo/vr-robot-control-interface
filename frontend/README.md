# Quest frontend recovery

Original [Frontend_unity.rar](https://drive.google.com/file/d/1gZa7_dySmAk8ESBnknzpR6EvUyLL3YCg/view?usp=sharing), 3,553,922,935 bytes, is linked from the original README. It has not been extracted or audited. No APK was found in the inspected Git repositories.

Recover locally, identify Unity version from ProjectSettings/ProjectVersion.txt and dependencies from Packages/manifest.json and packages-lock.json. Preserve Assets and .meta files, Packages and ProjectSettings; exclude Library, Temp, Logs, Obj and builds. Review proprietary SDKs, robot assets, institutional rights and secrets before copying into frontend/unity.

Verify Android/Quest 2 builds, both interaction modes, controller mappings and feedback topics. Configure the ROS TCP endpoint on a trusted isolated network. A reviewed APK can be distributed as a release asset after licensing clearance.
