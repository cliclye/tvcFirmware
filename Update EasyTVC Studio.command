#!/bin/bash
# Double-click this after the code in this folder has changed: it rebuilds EasyTVC Studio,
# runs all the tests, and opens the app. It does not touch the flight computer.
set -uo pipefail
cd "$(dirname "$0")" || exit 1
export PATH="/opt/homebrew/bin:/usr/local/bin:/usr/bin:/bin:$PATH"
if pgrep -x EasyTVCStudio >/dev/null; then
    echo "EasyTVC Studio is still open. Quit it (Cmd-Q), then double-click this file again."
    exit 1
fi
if ./scripts/build-studio.sh; then
    echo
    echo "DONE. All tests passed and EasyTVC Studio is up to date. You can close this window."
    open "EasyTVC Studio.app"
else
    echo
    echo "IT DID NOT WORK. Copy the text above and send it to Claude."
    exit 1
fi
