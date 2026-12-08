# P1 ALR link reliability

The first P1 capture uses the permanent e772057 bridges, their existing systemd units, RF already ON, and the stationary codec-6 plan CD303F83 revision 1. ALR132 is the reference. ALR133–135 are followers. **The first experiment needs no deployment, firmware change, service change, or RF toggle.** The laptop needs the ROS 2 Jazzy workspace, PyYAML, NumPy, Matplotlib and this repository's offline scripts. The live commands below are for the next laboratory session.

## What the existing data establishes

Four historical windows were reprocessed from the preserved inputs. The numbers below are successful exchanges per verified scheduled opportunity, from MR1 or a firmware SL1 completion. The early P0 analysis includes the two recovered rotation segments. The final run has independently verified final USB manifests and the user-validated P0 firmware bracket of 1,364 emitted and captured MR1s, 899 settled raw/ROS matches, and zero new MR1 drops, formatting errors or retries.

| Initiator → responder | Original | Repositioned | Recovered early P0 | Final P0 | Final P0 timeout / other failure / skip / unknown |
|---|---:|---:|---:|---:|---:|
| 132→133 | 73/85 | 73/85 | 79/85 | 77/86 | 6 / 0 / 0 / 3 |
| 132→134 | 84/85 | 85/85 | 84/85 | 70/86 | 0 / 0 / 0 / 16 |
| 132→135 | 75/85 | 82/85 | 78/85 | 71/86 | 7 / 0 / 8 / 0 |
| 133→134 | 70/86 | 77/85 | 81/86 | 53/86 | 33 / 0 / 0 / 0 |
| 133→135 | 83/86 | 81/86 | 84/86 | 83/86 | 2 / 0 / 0 / 1 |
| 134→135 | 70/86 | 82/86 | 75/86 | 59/86 | 9 / 0 / 1 / 17 |

The final 134→135 run contains two distinct symptoms.

- **No observed POLL on 17 unknown opportunities.** All 17 also lack an ALR134 broadcast TX trace and its 5 ms slot-preparation trace, and both RLR vectors omit ALR134 while retaining the reference and the other followers. Both RLR clock snapshots are valid for all 17. The same paired RLR absence occurs on all 16 unknown 132→134 opportunities and on 25 of 33 133→134 timeouts. A transmitter-side or reference-admission issue at ALR134 is plausible. These signals remain compatible with a locally rejected reference or independently missed/degraded ALR134 beacons. Final P0 dropped 310 SL1 records at ALR134 across the command bracket, so absence of its local trace alone is weak. These opportunities remain **unknown**.
- **POLL TX confirmed on all nine typed timeouts.** ALR134 waited for RESPONSE on eight and REPORT on one. ALR135 has a retained POLL audit and a FINAL wait on one of the timeout exchanges. ALR134's beacon was present at both RLRs on all nine. The retained successful ALR135 POLL samples had median raw first-path amplitude1 of 1,605, compared with 1,518 on the sole retained timeout POLL sample. That single sample cannot establish a received-power difference. This identifies failures after starting an exchange. It cannot distinguish loss of POLL vs RESPONSE, RF decoding, local responder-window gating, or rearm/IRQ service without matching evidence at both endpoints.
- **One preparation rejection.** Cycle 243 has both ALR beacons and an initiator SL1 e5/w1 before any recorded POLL. The firmware uses this code for mapping, plan binding or geometry context rejection. The recorded event cannot select one of those subcauses.
- **Bursts and range.** Four consecutive typed timeouts occurred on cycles 1293–1335. The longest successful cycle-to-cycle gap was 8.4 s. The 59 retained successful ranges had median 1,562 mm, sample SD 25.9 mm, MAD 14 mm and one Tukey outlier. Weak range availability and retained-range dispersion answer different questions. ALR134's other FF link, 133→134, was worse by confirmed timeouts in the final run. Confirmed failures co-occurred with 134→135 in four of 69 comparable rotations for 133→134 (phi about 0.06). One operation is scheduled per cycle, so this is proximity within a rotation, not simultaneous failure.
- **Passive workflow demonstrated offline.** Reanalysis of the final P0 bag alone gives 1,200 independently witnessed reference cycles and the same 59 successes and nine typed timeouts for 134→135. The one e5 rejection becomes unknown without SL1, as expected.

Ranked hypotheses for the next run:

1. **Intermittent ALR134 beacon/reference-admission availability** best explains the cluster of no-terminal opportunities shared by links involving ALR134. It could involve the local ALR134 reference receive/service path or its outward broadcast path. Check recurrence across roles and the two independent receivers.
2. **RF path quality or receive admission on 134↔135** can explain the sent-POLL group. After repeated stationary baselines, change orientation and line of sight separately. Watch the rate conditional on a sent POLL, with 133→134 and 132→134 as controls.
3. **Follower reservation mapping or local turnaround timing** remains a candidate. One preparation rejection is proven and other retained arm samples do not cover the no-trace cases. Compare e5/e6/e7 and endpoint RX stages in a debug capture. The two RLR clock fits are observers and cannot validate ALR134's local map.
4. **Loss in the measurement logging/publication path** was a real historical problem. It is poorly supported as an explanation of the final P0 pattern given the drained counters, byte manifests, exact USB/ROS join, and two independent beacon observers.

The original and repositioned layouts differed and were unsurveyed. The early-to-final P0 differences also lack an experimental control for interference and time since startup. The records support localization to stages and associations. They do not identify the physical cause of a missed frame.

## Evidence and interpretation

| Layer | Direct evidence used | Limitation |
|---|---|---|
| Opportunity | ALR132 reference TX SL1 e2/w0 with DW1000 cadence, or union of same-plan RLR vectors whose reference seen bit is set | Internal reference holes and off-axis records are counted separately. No denominator is constructed from MR1 successes alone. |
| Direction and schedule | Fixed codec-6 rotation and matching `CD303F83` MR1/ROS plan fields. Cycle modulo 14 gives rotation position. Slot order 132,134,133,135 is 0/5/10/15 ms. | All AA/FF opportunities have one scheduled direction. Reciprocal directions are unavailable. All use the same nominal 33.1 ms POLL offset, so pair and rotation position are confounded. |
| RF outcome | Valid MR1 or SL1 e4/w0 completion. Typed MR1 timeout, other MR1 failure, or e4/w2 cancellation confirms a terminal failure. e4/w3 guard rejection and e5/w1 or w2 mapping/admission rejection verify a skip where retained. | A cancellation without typed MR1 stays an untyped failure. A timeout has no physical root-cause label. At least one success takes precedence while each endpoint's failure remains visible. |
| Timing | SL1 e1 prepared lead, e2 broadcast TX, e4/w3 phase, e5 mapping, e6 arm lead and e7 actual TX stage. e4/w2 retains stage and raw IRQ state. | Retained traces favor events reached. Missing SL1 supplies no measured deadline or absence proof. DW1000 marks from different nodes require a clock-domain mapping. |
| Clock and RF diagnostics | RLR reference seen mask, per-anchor seen/valid flags and clock status joined by `reference_sequence`. Audited e4/w4 RX includes radio IRQ, first-path index, first-path amplitude1 and LDE flags. | RLR seen/valid describes admitted observations at the monitors. First-path/IRQ records are receiver/frame-specific and are retained only where built and captured. No calibrated RSSI, noise floor, or counterpart RX quality is inferred. |
| Delivery | Final USB manifests, optional firmware counters, exact USB/ROS receipt join, ROS sequence gaps and bridge health snapshots. | Firmware emitted means CDC accepted. Passive ROS alone cannot measure USB or firmware logger loss. SL1 drop counters are bracket-level and do not allocate missing events by cycle. |

Use the reference-verified rows for rates, nominal cycle-index intervals and correlation. The index limits are proven successes / verified opportunities and (successes + unknowns) / verified opportunities. They are bounds on observed evidence, without a sampling-confidence model. Each distance contributes one exchange, with initiator MR1 preferred, then responder MR1, then SL1 ToF. Conflicting distances are flagged and excluded from distributions. MAD is unscaled. Tukey outlier counts require a nonzero IQR. Failure runs count consecutive explicit timeout/failure opportunities 14 cycles apart. A skip, unknown or missing reference breaks a run. Conditional failure clusters use one rotation of near-time outcomes and exclude unknowns from pairwise phi. Do not use them as proof of common interference.

### Analyzer

```bash
source /opt/ros/jazzy/setup.bash
source ~/Documents/localization_ws/install/setup.bash
REPO="$HOME/Documents/localization_ws/src/mul_ros2_bridge"
SL1="$HOME/Documents/lps-node-firmware/tools/analyze_mul_timing.py"
RESULTS="$HOME/Documents/uwb-p1-results"
mkdir -p "$RESULTS"
cap="$HOME/Documents/uwb-captures/uwb-p0-20261208T154008Z"
"$REPO/scripts/analyze_p1.py" "$cap" --sl1-decoder "$SL1" --output "$RESULTS/final-p0-repeat"
"$REPO/scripts/analyze_p1.py" "$cap" --ros-only --output "$RESULTS/final-p0-ros-only-repeat"
```

Use `--raw 133=/path/ALR-133.serial.jsonl.1 --raw 133=/path/ALR-133.serial.jsonl` to supply legacy segments oldest to newest. The script prefers finalized P0 directories and uses the existing P0 decoder/verifier, MR1 parser, and local firmware SL1 decoder. The output includes `REPORT.md`, directed link/matrix results, outcome bounds and coverage in `summary.json`, cycle and burst/gap CSVs, diagnostic correlations, 30-second time blocks, per-stage RX quality, and plots. It rejects known plan mismatches and observed session/epoch changes in a window. Split at an actual restart and measure each epoch independently.

## Next laboratory session

### 1. Non-invasive sanity checks

**Hypothesis.** The permanent configuration and stationary plan already supply the evidence needed for a passive baseline. **Configuration.** All four permanent publishers stay up, RF stays ON, no robot moves, use existing RLR TCP owner with both receivers if present. Set the laptop DDS as below. **Duration.** One live sample per ALR and one vector per available RLR. **Output.** Topic readiness, fresh ranging, plan and roster. **Interpretation.** If any ALR is missing or disconnected, or both RLRs are absent, stop before claiming a rate. Restore the usual RLR bridge from its owner if needed. **Restoration.** No configuration change.

```bash
source /opt/ros/jazzy/setup.bash
source ~/Documents/localization_ws/install/setup.bash
export ROS_DOMAIN_ID=42 RMW_IMPLEMENTATION=rmw_cyclonedds_cpp
export ROS_AUTOMATIC_DISCOVERY_RANGE=SUBNET
unset ROS_LOCALHOST_ONLY ROS_STATIC_PEERS
export REPO="$HOME/Documents/localization_ws/src/mul_ros2_bridge"
export RESULTS="$HOME/Documents/uwb-p1-results"
export SL1="$HOME/Documents/lps-node-firmware/tools/analyze_mul_timing.py"
export RUNSET="$HOME/Documents/uwb-captures/uwb-p1-$(date -u +%Y%m%dT%H%M%SZ)"
mkdir -p "$RUNSET" "$RESULTS"
"$REPO/scripts/capture_p1.py" --check
for id in 132 133 134 135; do
  ros2 topic echo --once --timeout 8 --qos-durability transient_local \
    "/uwb/alr_$id/connection" > "$RUNSET/ALR-$id.sanity.yaml" || break
  grep -qx 'connected: true' "$RUNSET/ALR-$id.sanity.yaml" || break
  grep -qx 'stale: false' "$RUNSET/ALR-$id.sanity.yaml" || break
  ros2 topic echo --once --timeout 8 "/uwb/alr_$id/ranges" > "$RUNSET/ALR-$id.range.yaml" || break
  grep -qx 'plan_fingerprint: 3442491267' "$RUNSET/ALR-$id.range.yaml" || break
done
# Require all four validated snapshots before continuing.
for id in 132 133 134 135; do
  grep -qx 'plan_fingerprint: 3442491267' "$RUNSET/ALR-$id.range.yaml" || exit 1
done
```

If the RLR owner is absent and both receivers are already RF-on, start the normal RLR bridge in another laptop terminal after sourcing the same Jazzy/workspace/DDS settings. Confirm there is no other TCP owner first. Use the existing configuration and do not run RF commands.

```bash
SITE="$HOME/Documents/uwb-captures/uwb-p0-20261208T154008Z/capture.yaml"
ros2 launch mul_rlr_localization bridge.launch.py config:="$SITE" \
  rlrs:='[141,142]' mode:=tcp allow_live:=true legacy_heartbeat:=false \
  raw_jsonl:="$RUNSET/rlr-{id}.jsonl"
```

### 2. Baseline and reproducibility

**Hypothesis.** The two 134→135 symptoms recur at fixed geometry. **Configuration.** Keep original locations, headings, spacing, cables, power, RF and schedule. Mark antenna positions and orientations and note room occupancy. **Duration.** Three 120-second windows. **Outputs.** Three MCAPs with subscription evidence, precise windows, link matrices, RLR seen masks, clock status, and timeout bursts. **Interpretation.** Require recurrence across windows before assigning priority. Compare 134→135 with 132→134 and 133→134 if ALR134 beacons are absent. **Restoration.** None, except closing an RLR bridge started for the experiment when finished.

```bash
p1() {
  local name="$1" seconds="${2:-120}"
  "$REPO/scripts/capture_p1.py" --output "$RUNSET/$name" --seconds "$seconds" &&
  "$REPO/scripts/analyze_p1.py" "$RUNSET/$name" --ros-only --output "$RESULTS/${RUNSET##*/}-$name"
}
for trial in 1 2 3; do p1 "baseline-$trial" || break; done
```

### 3. Controlled isolation with existing configuration

- **Orientation / physical RF hypothesis.** Mark initial pose A. Keep antenna center and all other robots fixed. Rotate ALR135 180° for pose B, then restore A. Use a clear stationary floor position and allow handling to finish before each cut. Capture 120 s per pose. Changes concentrated on 135 links and sent-POLL timeout cases support orientation/path dependence. Changes shared by all 134 edges with 134 beacon absence support the broader ALR134 availability hypothesis. The two A windows quantify drift. Restore ALR135 to its marked A pose.
- **Time dependence / common source hypothesis.** With pose A restored, use a 300-second window. Keep all RF and roles unchanged. Compare time blocks and link rotations, ALR134 beacon visibility at both RLRs, observed clock state and diagnostics. For a no-reposition control, keep people and nearby transmitters constant. Temporal clustering around ALR134 visibility is stronger evidence for a shared dependency than a single poor link total. This run cannot independently vary slot order, role or the clock map. Keep the deployed plan unchanged and treat a role-rotation experiment as a separately approved future study. No configuration restoration is needed.

```bash
p1 orient-A1 120
# After physically marking A and rotating ALR135 to B
p1 orient-B 120
# After returning ALR135 to recorded pose A
p1 orient-A2 120
p1 stationary-long 300
```

### 4. Targeted diagnostics only if the passive results need them

**Hypothesis.** ALR134 lost reference admission, the beacon, or the TWR preparation gate before POLL, or a sent POLL did not reach a usable responder state. **Configuration.** Fixed pose A and the same firmware and plan. Use e772057's optional one-owner console and unrotated USB logger via the initial Terminal A setup in [P0_CAPTURE.md](P0_CAPTURE.md). Stop before the P0 `before.status` loop and skip all P0 RF-off/on steps. The capture bridges temporarily own the ports. The permanent unit files and saved RF ON stay as they are. Keep RLR acquisition as above. Verify saved verbosity normal with RF running, apply debug temporarily, capture 120 s and restore normal before stopping the capture bridge. **Outputs.** Joined USB/ROS/SL1 evidence and firmware diagnostics. **Interpretation.** Use traces only when present and look for repeatable endpoint-stage and timing evidence. **Restoration.** Restore normal via the same console. Verify pending=0 and RF running, finalize/retrieve using the P0 shutdown/retrieval block starting at the PID validation, then restart only the previously running services.

In the P0 Terminal A shell, the existing `alr` function sends commands through the single owner. `$RUN` here is the P0-style private capture directory and `$SL1` is the local decoder path above.

```bash
for id in 132 133 134 135; do
  alr "$id" ':status' | tee "$RUN/ALR-$id.before.status"
  grep -q '^RF requested=1 running=1' "$RUN/ALR-$id.before.status" || exit 1
  alr "$id" ':cfg show' | tee "$RUN/ALR-$id.before.cfg"
  grep -qx 'verbosity=normal saved=normal pending=0' "$RUN/ALR-$id.before.cfg" || exit 1
done
for id in 132 133 134 135; do
  alr "$id" ':diag' > "$RUN/ALR-$id.before.diag"
  alr "$id" ':cfg set verbosity debug'
  alr "$id" ':cfg show' | grep -qx 'verbosity=debug saved=normal pending=1' || break
done
"$REPO/scripts/capture_p1.py" --output "$RUN/p1-window" --seconds 120
# Run the following restoration loop also after an interrupted capture.
for id in 132 133 134 135; do
  alr "$id" ':cfg set verbosity normal'
  alr "$id" ':cfg show' | grep -qx 'verbosity=normal saved=normal pending=0' || break
  alr "$id" ':status' | grep -q '^RF requested=1 running=1' || break
  alr "$id" ':diag' > "$RUN/ALR-$id.after.diag"
done
# After finalizing and retrieving USB files via the P0 PID/retrieval block
usb=()
for id in 132 133 134 135; do
  usb+=(--raw "$id=$RUN/alr-$id/ALR-$id.serial.jsonl")
  cp "$RUN/ALR-$id.before.diag" "$RUN/ALR-$id.after.diag" "$RUN/p1-window/"
done
"$REPO/scripts/analyze_p1.py" "$RUN/p1-window" --sl1-decoder "$SL1" \
  --output "$RESULTS/${RUN##*/}-debug" "${usb[@]}"
```

The `:diag`s in this continuously running phase are snapshots, not drained P0 checkpoints. Keep them for timing/drop context. Do not use them as a lossless MR1 emission audit. If evidence remains insufficient, see the [instrumentation proposal](P1_INSTRUMENTATION.md).
