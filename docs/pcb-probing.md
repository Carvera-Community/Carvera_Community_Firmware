# PCB height maps on the original Carvera

Experimental. Use a calibrated wireless T0 Z probe on a homed C1 in milling mode. Check the setup on the machine before using a production board. Leave Q off G31, G32 and M495 for normal leveling. G29, G33 and work Z zeroing are separate operations.

## Scanning

In the matching Community Controller, open **Config and Run**, enable **Auto Leveling**, configure the area, points and clearance, then select **PCB probe and review**. Start at the beginning of the file. Verify that the preview clears holes, clamps and other obstacles. Check the entire travel path, including the return to the first point. The work origin and work Z still need to be correct.

For a probe-only test, use the usual rectangular G31 or G32 with Q1 added. Verify support first with `M377 Q1` and require `PCB READY 1`. Older firmware may ignore an unfamiliar parameter. Use the validated starting position, area, clearance and probe setup for your machine. Each axis needs at least three points and must fit its configured grid. A standalone scan enables compensation after validation. Inspect it with M375.1 and clear with M370. Never put a standalone probe-only test in a cutting program.

The fast surface find is separate. Each slow contact returns to clearance and checks release. In Adaptive mode, the first valid touch at a new grid point is enough when it agrees with the median offset of at least three measured neighbors within pcb_max_spread. Otherwise the firmware takes three touches. References, retried points and spatial rechecks always use three. Turn Adaptive off for three touches throughout. Slow travel is limited to the lesser of the configured maximum and the scan clearance plus 1 mm. The starting point is measured independently as the reference, as grid point zero and again at the end. A missed fast find or reference, an interrupted or unverified stroke, and a failed release stop the scan. Inspect the machine after any halt. The probe may still be down.

Two optional SD settings are in mm. Both are trial values.

| Setting | Default | Purpose |
| --- | ---: | --- |
| `leveling-strategy.rectangular-grid.pcb_max_spread` | 0.020 | Maximum range within three touches and maximum disagreement at the same reference location |
| `leveling-strategy.rectangular-grid.pcb_max_residual` | 0.150 | Maximum absolute departure from a local plane at a grid point |

A wide spread discards all three contacts and allows one fresh set. Only the median of a passing set enters the grid. Each fit uses the other eight points in a 3×3 window, weighted by inverse squared distance in mm. The window shifts inward at edges. The largest departure gets a new measurement first. The firmware checks the whole grid after each change. A drifting or suspect reference always stops the job. It logs machine XY, raw heights relative to the fast find, median, spread, retry and result. The printed grid contains offsets from the slow reference.

A smooth but wrong surface can still pass. Review the map and the workholding. A repeatable hole, a moving board or real curvature can cause rejection. Inspect the location before rescanning.

## Missed touches on a C1 with R2

For a non-reference grid miss, the machine can retrace a completed downward stroke vertically to the saved clearance. It checks the commanded position, all three step counters, probe release and the stored reference. A failed check halts the job. These checks cannot detect physical slippage. The operator must supervise probing. The first verified miss holds playback at clearance and sends PCB MISS with the job, index, revision, machine XY and traversal count. Estimation is disabled. Retry checks the original reference and resumes in serpentine order at the missed point. The remaining points and the final reference must pass before review.

**Charge 1 min + resume** and **Charge 5 min + resume** authorize automatic pickup and motion. Keep the path clear and stay with the machine. The dock timer starts on the first valid probe voltage report after docking. Pickup needs a fresh report of at least 3.70 V after the interval. The firmware checks voltage freshness again before the tool change. A timer alone cannot establish charge or trigger reliability. If the automatic window expires, wait for a valid reading and confirm pickup. Abort to cancel. Never use an estimate for a missed trigger.

## Recovering a suspect point

The matching Controller holds the job before milling if a non-reference point still has a wide spread after both sets, a spatial recheck still disagrees, or the scan has exhausted its three automatic spatial rechecks. The probe must have released and the original reference must still pass. The grid stays in RAM with compensation disabled.

* **Use estimate** applies the displayed offset only at the flagged XY. The first slow reference is zero. The estimate uses the median of the adjacent offsets, excluding the suspect point and gaps. Within the same-point tolerance of zero it uses the first reference height directly. Fewer than three available neighbors or an unchanged estimate disables the button. No Z entry is needed. Inspect for holes, real board features and movement before accepting an estimate.
* **Retry Point** checks the original reference, remeasures the flagged point and other gaps, refits the surface and checks the reference again. It can recheck up to three additional outliers. Persistent problems return to the operator.
* **Park to charge** returns T0 through the C1 tool changer. Keep the machine powered, the work clamped and the travel path clear. The next valid voltage report below the configured cutoff requests charging. The usual upper cutoff remains active. Check the probe's yellow indicator as described in [Makera's probe instructions](https://wiki.makera.com/en/carvera/manual/tool-kit). The displayed voltage is the last report and may be stale. **Pick up probe and retry** retrieves T0, recalibrates its length and runs the selective retry. Manual parking never starts a retry automatically.
* **Abort job** discards the held grid. An unsafe miss, stuck probe, failed tool change or invalid reference requires a fresh scan. Unlocking after a halt cannot recover a discarded grid.

Each recovery command carries the job ID, point index and current revision. Every correction goes through whole-grid validation and a separate final map review. Estimated points are listed with one-based column and row numbers from the front left. An estimate can hide a real depression. Abort if the setup has moved or the surface is uncertain.

## Inspecting and editing the map

The heatmap shows the back of the board at the top. Select a point to see its machine XY and original Z offset. **Show original** compares the proposed map with the readings. **Set point** changes one offset. **Cap above** lowers all non-reference offsets above the selected value. Lowering an offset cuts deeper. The reference is locked and each change must stay within ±0.1000 mm of the original reading. Use **Undo** or **Reset all** before sending.

**Send edits** writes a CSV backup under the Controller data directory in `pcb-maps` and locks the edits. The Controller sends one ordered batch using M377.6. The firmware checks each point, verifies the complete surface at the end and returns the accepted offsets. Missing or mismatched replies prevent approval. Inspect the final map before choosing **Approve & start milling**.

## Controller and playback

The Controller requests recovery support with M377 Q followed by a per-run ID and `R2 W1`. W1 confirms that the setup queue accepts standalone work coordinate selections (G54 through G59 and G59.1 through G59.3). Older Controllers can still request R2 alone. After a matching reply it buffers setup, including M495 with that Q value and U2 (three touches) or U3 (adaptive), then starts `play` with the matching `-Q` option. The file player clears the old grid and allows setup only. The scan sends one indexed `PCB POINT` per location and a `PCB REVIEW` summary. The Controller checks the ID, dimensions and completeness of the map. Confirm sends M377.1 with the same ID, enabling compensation and releasing playback. Cancel aborts. Loss of the Controller during review leaves the file held. Abort and start a fresh scan after reconnecting.

Standalone scans and older controllers without U1 retain the halt on unresolved readings. U1 retains spread recovery only. A rejected scan raises a probe halt. The halt handlers discard motion, automation scripts and file playback. After a failed PCB scan, saved grid loading is blocked until an explicit grid clear or a successful scan. A PCB job cannot use the last-job shortcut. Always scan again after moving or flipping stock.

After a manual halt with a completed PCB map and no job running, M375.1 shows the retained heights for inspection. Compensation stays off after unlock. The retained map cannot be saved, edited or enabled. M370 clears it. Sleep, faults and job aborts discard the PCB map.

## Validation

Run the host tests from the repository root.

```sh
c++ -std=c++17 -Isrc -Wall -Wextra -Werror tests/pcb/probe.cpp -o /tmp/pcb-probe-test
/tmp/pcb-probe-test
python tests/pcb/replay.py /tmp/pcb-replay
./build/build.sh --clean
```

The replay compiles the C1 scan and recovery methods with simulated motors, probe input, rack and voltage reports. On Windows use a Visual Studio developer shell and pass an output path ending in .exe. To run the controller round trips, set PCB_REPLAY to the absolute path of this executable and run `python -m pytest tests/integration/test_pcb_review.py` in the matching controller checkout. The replay does not exercise physical motion, the USB transport, the probe electronics or real charging.

Before installation, record versions, preserve the full SD contents and calibration data, and verify recovery with the matching stock files. See [firmware installation and recovery](../DEVELOPER.md#flashing-the-firmware). Run two or three identical probe-only scans on unchanged uncut stock first. Compare matching XY points across runs and compare the reference independently. Repeat on a rigid flat surface if spikes move.

On the test build, repeat the baseline and verify that default scans still use a single slow touch per grid point. With a supervised non-cutting test file, check that a failed scan, cancellation, lost approval or stale ID cannot advance to a queued tool change or the first file line. Verify that no old grid returns on unlock. Verify successful review and compensation separately. Use a sacrificial cut before production.
