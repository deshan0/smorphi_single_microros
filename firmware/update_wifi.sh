#!/usr/bin/env bash
# Builds the firmware and sends it over Wi-Fi to each robot in turn (robots need "ota <password>" set, see
# docs/multi_robot.md). Usage: update_wifi.sh <ip> [<ip> ...]
# The password is asked for, or taken from SMORPHI_OTA_PASSWORD.
set -u
if [ $# -eq 0 ] || [[ $1 == -* ]]; then
  echo "usage: $0 <robot ip> [<robot ip> ...]" >&2
  exit 2
fi

password=${SMORPHI_OTA_PASSWORD-}
unset SMORPHI_OTA_PASSWORD
project=$(cd "$(dirname "$0")/smorphi_microros" && pwd) || exit 1
core=${PLATFORMIO_CORE_DIR:-$HOME/.platformio}
pio=$(command -v pio || echo "$core/penv/bin/pio")

"$pio" run -d "$project" || { echo "Build failed, nothing uploaded" >&2; exit 1; }
image=$project/.pio/build/smorphi_v2_8/firmware.bin

# espota.py must come from the Arduino core 2.x the robots run: the 3.x one logs in differently.
espota=
for dir in "$core"/packages/framework-arduinoespressif32*; do
  grep -q '"version": *"3\.200' "$dir/package.json" 2>/dev/null && espota=$dir/tools/espota.py
done
[ -f "$espota" ] || { echo "espota.py of the Arduino core 2.x not found in $core/packages" >&2; exit 1; }

if [ -z "$password" ]; then
  IFS= read -rsp "Update password: " password
  echo
fi
[ -n "$password" ] || { echo "No password given" >&2; exit 2; }

# The password goes to espota.py through the environment, so it doesn't show in the process list.
run_espota='import os, runpy, sys
sys.argv = sys.argv[1:] + ["-a", os.environ.pop("OTA_PASSWORD")]
runpy.run_path(sys.argv[0], run_name="__main__")'

failed=0
results=()
for ip in "$@"; do
  echo "--- $ip"
  if OTA_PASSWORD=$password python3 -c "$run_espota" "$espota" -i "$ip" -f "$image" -r; then
    results+=("$ip  updated")
  else
    results+=("$ip  FAILED")
    failed=1
  fi
done

echo "--- result"
printf '%s\n' "${results[@]}"
exit $failed
