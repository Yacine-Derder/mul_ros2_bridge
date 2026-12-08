# Six-robot P0 capture with one ALR control terminal

Use the December 8 six-robot plan `CD303F83` revision 1 and the intended antenna settings. The procedure assumes the P0 firmware diagnostic pages and saved ALR verbosity `normal`. Prepare the stationary layout and keep the laptop and four ALR host clocks synchronized. Start the acquisition terminals before activating ALR RF. The serial bridge remains the only owner of each ALR tty from before the first diagnostic through the final RF-off checkpoint.

## Terminal A — laptop setup and ALR bridge launch

Run from a laptop shell. This prepares a private new directory on the laptop and on each ALR host. It builds the same tested revision in separate remote overlays. The existing host workspaces supply the matching ROS messages.

```bash
set -eo pipefail
export REPO="$HOME/Documents/localization_ws/src/mul_ros2_bridge"
git -C "$REPO" fetch origin main
export BRIDGE_REV="$(git -C "$REPO" rev-parse origin/main)"
test "$(git -C "$REPO" rev-parse HEAD)" = "$BRIDGE_REV"
export CAPTURE_ID="uwb-p0-$(date -u +%Y%m%dT%H%M%SZ)"
export RUN="$HOME/Documents/uwb-captures/$CAPTURE_ID"
mkdir -m 700 "$RUN"
cp "$HOME/Documents/uwb-captures/uwb-p0-20261208T144919Z/capture.yaml" "$RUN/capture.yaml"
printf '%s\n' "$BRIDGE_REV" > "$RUN/bridge-revision"
cat > "$RUN/env.sh" <<ENV
export RUN='$RUN' CAPTURE_ID='$CAPTURE_ID' REPO='$REPO'
source /opt/ros/jazzy/setup.bash
source "$HOME/Documents/localization_ws/install/setup.bash"
source "$REPO/install/local_setup.bash"
export ROS_DOMAIN_ID=42 RMW_IMPLEMENTATION=rmw_cyclonedds_cpp
export ROS_AUTOMATIC_DISCOVERY_RANGE=SUBNET
unset ROS_LOCALHOST_ONLY ROS_STATIC_PEERS
ENV
printf 'For terminals B/C/D: source %q\n' "$RUN/env.sh"
# Build the checked-out revision on the laptop if its install is missing or stale.
(cd "$REPO" && ./scripts/build_and_test.sh)
source "$RUN/env.sh"

for id in 132 133 134 135; do
  ssh -T "waverover@192.168.1.$id" bash -se -- "$id" "$CAPTURE_ID" "$BRIDGE_REV" <<'REMOTE'
id=$1 capture=$2 revision=$3
run="$HOME/uwb-captures/$capture"
ws="$HOME/mul_ros2_ws"
umask 077
mkdir -p "$HOME/uwb-captures"
mkdir "$run"
git -C "$ws" fetch origin main
git -C "$ws" worktree add --detach "$run/source" "$revision"
source /opt/ros/jazzy/setup.bash
source "$ws/install/setup.bash"
colcon --log-base "$run/build-log" build --base-paths "$run/source/src" \
  --packages-select mul_lps_bridge --build-base "$run/build" \
  --install-base "$run/install" --allow-overriding mul_lps_bridge \
  > "$run/build.log" 2>&1 || { tail -60 "$run/build.log"; exit 1; }
REMOTE
done

# Stop only an existing managed bridge for this ID. Note which starts to restore.
for id in 132 133 134 135; do
  unit="mul-lps-bridge@$id.service"
  if ssh -T "waverover@192.168.1.$id" systemctl is-active --quiet "$unit"; then
    ssh -t "waverover@192.168.1.$id" sudo systemctl stop "$unit"
    printf '%s\n' "$id" >> "$RUN/managed-before"
  fi
done

for id in 132 133 134 135; do
  ssh -T "waverover@192.168.1.$id" bash -se -- "$id" "$CAPTURE_ID" <<'REMOTE'
id=$1
run="$HOME/uwb-captures/$2"
tty=(/dev/serial/by-id/*Bitcraze*)
if [[ ${#tty[@]} -ne 1 || ! -e ${tty[0]} ]]; then
  echo "Expected exactly one stable Bitcraze serial device" >&2
  exit 1
fi
if fuser -s "$(readlink -e "${tty[0]}")"; then
  echo "Serial device is already owned" >&2
  exit 1
fi
source /opt/ros/jazzy/setup.bash
source "$HOME/mul_ros2_ws/install/setup.bash"
source "$run/install/local_setup.bash"
test "$(ros2 pkg prefix mul_lps_bridge)" = "$run/install/mul_lps_bridge"
export ROS_DOMAIN_ID=42 RMW_IMPLEMENTATION=rmw_cyclonedds_cpp
export ROS_AUTOMATIC_DISCOVERY_RANGE=SUBNET
unset ROS_LOCALHOST_ONLY ROS_STATIC_PEERS
lock=()
if test -d /run/mul-lps-bridge; then
  lock=(flock --nonblock --no-fork /run/mul-lps-bridge/serial.lock)
fi
nohup "${lock[@]}" ros2 launch mul_lps_bridge bridge.launch.py \
  alr_id:="$id" serial_device:="${tty[0]}" baud_rate:=115200 \
  raw_log:="$run/ALR-$id.serial.jsonl" raw_log_bytes:=0 control_socket:="$run/ctl" \
  > "$run/bridge.log" 2>&1 </dev/null &
echo $! > "$run/bridge.pid"
for attempt in {1..30}; do
  if grep -q 'raw_log_bytes=0' "$run/bridge.log" && test -S "$run/ctl"; then exit 0; fi
  kill -0 "$(cat "$run/bridge.pid")" || { cat "$run/bridge.log"; exit 1; }
  sleep .2
done
cat "$run/bridge.log" >&2
exit 1
REMOTE
done

# The firmware command string is one allowlisted argument, encoded for SSH.
alr() {
  local id="$1" command="$2" remote
  printf -v remote 'bash -s -- %q %q' "$CAPTURE_ID" "$command"
  ssh -T "waverover@192.168.1.$id" "$remote" <<'REMOTE'
set -eo pipefail
run="$HOME/uwb-captures/$1"
source /opt/ros/jazzy/setup.bash
source "$HOME/mul_ros2_ws/install/setup.bash"
source "$run/install/local_setup.bash"
exec "$run/install/mul_lps_bridge/lib/mul_lps_bridge/console" "$run/ctl" "$2"
REMOTE
}

for id in 132 133 134 135; do
  alr "$id" ':status' | tee "$RUN/ALR-$id.before.status"
  grep -q '^RF requested=0 running=0' "$RUN/ALR-$id.before.status"
  alr "$id" ':cfg show' | tee "$RUN/ALR-$id.before.cfg"
  printf -v address '0x%02X' "$id"
  grep -q "^SAVED addr=$address " "$RUN/ALR-$id.before.cfg"
  grep -qx 'verbosity=normal saved=normal pending=0' "$RUN/ALR-$id.before.cfg"
  alr "$id" ':diag' > "$RUN/ALR-$id.before.diag"
  grep -qx 'LOG mr1_used=0' "$RUN/ALR-$id.before.diag"
  grep -qx 'LOG diag_used=0' "$RUN/ALR-$id.before.diag"
done
```

If a firmware acknowledgement times out, read `:status` and the captured lines before retrying a state-changing command. Console writes default to disabled and the socket is only reachable by the ALR host user. The bridge never discards incoming bytes to make room for a command reply.

## Terminal B — RLR bridge

Use the `source .../env.sh` line printed in Terminal A. Stop any previous RLR TCP owner under its normal supervisor first. With the two wired STM32 USB devices available to the laptop, the existing lab helper sets RF on and checks that the motors are disarmed. Use the same lab control host and existing helper if wired USB is attached there instead.

```bash
set -eo pipefail
for id in 141 142; do
  /usr/bin/python3 "$HOME/Documents/uwb-rlr-rf.py" "$id" on | tee "$RUN/RLR-$id.on.txt"
done
ros2 launch mul_rlr_localization bridge.launch.py config:="$RUN/capture.yaml" \
  rlrs:='[141,142]' mode:=tcp allow_live:=true legacy_heartbeat:=false \
  raw_jsonl:="$RUN/rlr-{id}.jsonl"
```

## Terminal C — ROS bag

Source the same environment. Keep the bag recording through the last ALR diagnostic. Confirm discovery and subscription output before starting the ALRs. The regex also captures existing geometry and localization publishers when those are separately running.

```bash
ros2 bag record -s mcap -o "$RUN/bag" -e '^(/uwb/(alr_(132|133|134|135)|rlr_(141|142))/.*|/mul_.*|/frame_timing)$'
```

## Terminal D — optional passive TCP capture

Source the same environment and start before the measured window.

```bash
sudo tcpdump -i any -s 0 -w "$RUN/rlr-tcp.pcap" \
  'tcp port 3333 and (host 192.168.1.141 or host 192.168.1.142)'
```

## Terminal A — activate, settle, measure, stop

Followers start first and the reference last. Apply debug only after confirming RF is running. After the window, restore normal before RF off. Keep capture open while reading the final drained diagnostics.

```bash
set -eo pipefail
wait_rf() {
  local id="$1" value="$2" reply
  for attempt in {1..12}; do
    reply=$(alr "$id" ':status') || return 1
    if grep -q "^RF requested=$value running=$value" <<< "$reply"; then
      printf '%s\n' "$reply"
      return 0
    fi
    sleep .25
  done
  printf '%s\n' "$reply" >&2
  return 1
}
for id in 133 134 135 132; do
  alr "$id" ':on'
  wait_rf "$id" 1 > "$RUN/ALR-$id.on.status"
  alr "$id" ':cfg set verbosity debug'
  alr "$id" ':cfg show' > "$RUN/ALR-$id.on.cfg"
  grep -qx 'verbosity=debug saved=normal pending=1' "$RUN/ALR-$id.on.cfg"
done
sleep 10
for id in 132 133 134 135; do
  ros2 topic echo --once --timeout 8 --qos-durability transient_local \
    "/uwb/alr_$id/connection" > "$RUN/ALR-$id.settled.connection"
  grep -qx 'connected: true' "$RUN/ALR-$id.settled.connection"
  grep -qx 'stale: false' "$RUN/ALR-$id.settled.connection"
  grep -qx 'raw_log_errors: 0' "$RUN/ALR-$id.settled.connection"
  grep -qx 'queue_dropped: 0' "$RUN/ALR-$id.settled.connection"
  grep -qx 'reporter_mismatches: 0' "$RUN/ALR-$id.settled.connection"
done
for id in 141 142; do
  ros2 topic echo --once --timeout 8 "/uwb/rlr_$id/tdoa_vector" \
    > "$RUN/RLR-$id.settled.vector"
done
/usr/bin/python3 - "$RUN" <<'PY'
import pathlib, sys, time
run = pathlib.Path(sys.argv[1])
start = time.time_ns()
(run/'window-start-ns').write_text(f'{start}\n')
time.sleep(120)
end = time.time_ns()
(run/'window-end-ns').write_text(f'{end}\n')
assert end - start >= 120_000_000_000, 'wall clock moved during measurement'
PY
```

Run this block after the marker or if the experiment is interrupted. If activation failed partway, inspect affected nodes with `alr "$id" ':status'` first. The block also works for nodes that remain off with saved normal.

```bash
for id in 132 135 134 133; do
  alr "$id" ':cfg set verbosity normal'
  alr "$id" ':off'
  wait_rf "$id" 0 > "$RUN/ALR-$id.after.status"
done

for id in 132 133 134 135; do
  for attempt in {1..10}; do
    alr "$id" ':diag' > "$RUN/ALR-$id.after.diag"
    if grep -qx 'LOG mr1_used=0' "$RUN/ALR-$id.after.diag" &&
       grep -qx 'LOG diag_used=0' "$RUN/ALR-$id.after.diag"; then break; fi
    sleep .25
  done
  grep -qx 'LOG mr1_used=0' "$RUN/ALR-$id.after.diag"
  grep -qx 'LOG diag_used=0' "$RUN/ALR-$id.after.diag"
done

for id in 132 133 134 135; do
  ssh -T "waverover@192.168.1.$id" bash -se -- "$id" "$CAPTURE_ID" <<'REMOTE'
id=$1
cd "$HOME/uwb-captures/$2"
pid=$(cat bridge.pid)
tr '\0' '\n' < "/proc/$pid/cmdline" | grep -Fxq "control_socket:=$PWD/ctl"
kill -INT "$pid"
for attempt in {1..60}; do
  if ! kill -0 "$pid" 2>/dev/null && test -s "ALR-$id.serial.jsonl.final.json"; then break; fi
  sleep .25
done
test -s "ALR-$id.serial.jsonl.final.json"
test ! -S ctl
if compgen -G "ALR-$id.serial.jsonl.[0-9]*" >/dev/null; then
  echo "Unexpected rotation. Preserve every segment." >&2
  exit 1
fi
sha256sum "ALR-$id.serial.jsonl" "ALR-$id.serial.jsonl.final.json" bridge.log > SHA256SUMS
REMOTE
  dest="$RUN/alr-$id"
  mkdir "$dest"
  remote="waverover@192.168.1.$id:uwb-captures/$CAPTURE_ID"
  scp -p "$remote/ALR-$id.serial.jsonl" "$remote/ALR-$id.serial.jsonl.final.json" \
    "$remote/bridge.log" "$remote/SHA256SUMS" "$dest/"
  (cd "$dest" && sha256sum -c SHA256SUMS)
done
```

Stop Terminals B/C/D with Ctrl-C after capture shutdown. Use the existing RLR helper with `off` if the experiment owns that RF state. Restore only the original ALR services listed in `$RUN/managed-before`.

```bash
test ! -f "$RUN/managed-before" || while read -r id; do
  ssh -t "waverover@192.168.1.$id" sudo systemctl start "mul-lps-bridge@$id.service"
done < "$RUN/managed-before"

source "$RUN/env.sh"
for id in 132 133 134 135; do
  /usr/bin/python3 "$REPO/scripts/verify_raw_capture.py" "$RUN/alr-$id/ALR-$id.serial.jsonl" \
    --bag "$RUN/bag" --window-ns "$(cat "$RUN/window-start-ns")" "$(cat "$RUN/window-end-ns")" \
    --diagnostics "$RUN/ALR-$id.before.diag" "$RUN/ALR-$id.after.diag"
done
```

The verifier compares each detected MR1 with its ROS session, serial generation, sequence, receive time and original text. It checks the entire file against the bridge's final byte, read and parsed counts, and the entire RF bracket against the firmware's emitted delta. The firmware delta measures USB CDC acceptance. Only the raw capture verifies laptop-retrievable host bytes. Treat a missing manifest, a failed check, or a reconnect as an incomplete recording and preserve the evidence.

The [P1 link-reliability runbook](P1_LINK_RELIABILITY.md) uses the same bridge for optional USB traces and starts with a passive capture on the normal permanent services.
