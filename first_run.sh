#!/usr/bin/env bash
# Runs once on the target machine when the module is first deployed.
# The module binary dynamically links libnlopt (used by the boat base's
# power optimizer), so the runtime shared library must be present.
set -euo pipefail

apt-get update
apt-get install -y libnlopt-dev
