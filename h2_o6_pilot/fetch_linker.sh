#!/bin/bash
set -euo pipefail
repo="$HOME/linker-lerobot"
url=https://github.com/linkerbot-org/linker-lerobot.git
if [[ ! -e "$repo" ]]; then
    git clone "$url" "$repo"
fi
cd "$repo"
[[ "$(git rev-parse --show-toplevel)" == "$repo" ]]
git remote get-url origin
git log -1 --format='%h %cs %s'
for f in install_host_dependencies install activate_linker run_mock_workbench; do
    test -f "scripts/$f.sh" || { echo "Missing scripts/$f.sh"; exit 1; }
done
git submodule status
git grep -n -i -E 'mock_right_o6|unitree|\bh2_edu\b' -- README.md src/linker_lerobot/'*.py' || true
