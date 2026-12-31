#!/bin/sh
# Load the img_diff design, then run the img-diff display app.
# Extra arguments go to img-diff-drm (e.g. --no-diff, --exposure N).
/home/root/apply_camera_overlay.sh img_diff || exit 1
exec img-diff-drm "$@"
