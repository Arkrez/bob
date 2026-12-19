#!/usr/bin/env bash
# Copy Bob's robot-side code to the Pi 5 and build the bob-robot image there.
#   scripts/pi_setup.sh            # sync + build
#   scripts/pi_setup.sh --sync     # sync only
# PI defaults to dev@10.0.0.97; override with PI=user@host.
set -euo pipefail
PI=${PI:-dev@10.0.0.97}
cd "$(dirname "$0")/.."

ssh "$PI" 'mkdir -p ~/bob/rl/policies ~/bob/docker ~/bob/scripts'
rsync -az --delete rl/*.py "$PI:bob/rl/"
rsync -az --delete --include='*.npz' --exclude='*' rl/policies/ "$PI:bob/rl/policies/"
rsync -az docker/Dockerfile.robot "$PI:bob/docker/"
rsync -az scripts/pi_run.sh "$PI:bob/scripts/"

[[ "${1:-}" == "--sync" ]] && exit 0
ssh "$PI" 'cd ~/bob && docker build -f docker/Dockerfile.robot -t bob-robot .'
