# PCB height maps on the original Carvera

Experimental. Use a calibrated wireless T0 Z probe on a homed C1 in milling mode. Check the setup on the machine before using a production board. Leave Q off G31, G32 and M495 for normal leveling. G29, G33 and work Z zeroing are separate operations.

## Scanning

In the matching Community Controller, open **Config and Run**, enable **Auto Leveling**, configure the area, points and clearance, then select **PCB probe and review**. Start at the beginning of the file. Verify that the preview clears holes, clamps and other obstacles. Check the entire travel path, including the return to the first point. The work origin and work Z still need to be correct.

For a probe-only test, use the usual rectangular G31 or G32 with Q1 added. Verify support first with `M376 Q1` and require `PCB READY 1`. Older firmware may ignore an unfamiliar parameter. Use the validated starting position, area, clearance and probe setup for your machine. Each axis needs at least three points and must fit its configured grid. A standalone scan enables compensation after validation. Inspect it with M375.1 and clear with M370. Never put a standalone probe-only test in a cutting program.

The fast surface find is separate. Each slow measurement consists of three contacts and returns to clearance, with release checks between contacts. Slow travel is limited to the lesser of the configured maximum and the scan clearance plus 1 mm. The starting point is measured independently as the reference, as grid point zero and again at the end. A missed trigger or stuck probe ends the scan. Inspect the machine before recovery, as the probe may still be down.

Two optional SD settings are in mm. Both are trial values.

| Setting | Default | Purpose |
| --- | ---: | --- |
| `leveling-strategy.rectangular-grid.pcb_max_spread` | 0.020 | Maximum range within three touches and maximum disagreement at the same reference location |
| `leveling-strategy.rectangular-grid.pcb_max_residual` | 0.150 | Maximum absolute departure from a local plane at a grid point |

A wide spread discards all three contacts and allows one fresh set. Only the median of a passing set enters the grid. Each fit uses the other eight points in a 3×3 window, weighted by inverse squared distance in mm. The window shifts inward at edges. The largest departure gets a new measurement first. Only an actual passing measurement can replace it. The firmware checks the whole grid again after each such change. It rejects persistent deviations, more than three spatial rechecks, or a drifting reference. It logs machine XY, raw heights relative to the fast find, median, spread, retry and result. The printed grid contains offsets from the slow reference.

A smooth but wrong surface can still pass. Review the map and the workholding. A repeatable hole, a moving board or real curvature can cause rejection. Inspect the location before rescanning.

## Controller and playback

The Controller checks support with M376 Q followed by a per-run ID. After a matching reply it buffers setup, including M495 with that Q value, then starts `play` with the matching `-Q` option. The file player clears the old grid and allows setup only. The scan sends one indexed `PCB POINT` per location and a `PCB REVIEW` summary. The Controller checks the ID, dimensions and completeness of the map. Confirm sends M376.1 with the same ID, enabling compensation and releasing playback. Cancel aborts. Loss of the Controller during review leaves the file held. Abort and start a fresh scan after reconnecting.

A rejected scan raises a probe halt. The halt handlers discard motion, automation scripts and file playback. After a failed PCB scan, saved grid loading is blocked until an explicit grid clear or a successful scan. A PCB job cannot use the last-job shortcut. Always scan again after moving or flipping stock.

## Validation

Run the host tests from the repository root.

```sh
c++ -std=c++17 -Isrc -Wall -Wextra -Werror tests/pcb/probe.cpp -o /tmp/pcb-probe-test
/tmp/pcb-probe-test
./build/build.sh --clean VERSION=2.3.1c-pcb
```

Before installation, record versions, preserve the full SD contents and calibration data, and verify recovery with the matching stock files. See [firmware installation and recovery](../DEVELOPER.md#flashing-the-firmware). Run two or three identical probe-only scans on unchanged uncut stock first. Compare matching XY points across runs and compare the reference independently. Repeat on a rigid flat surface if spikes move.

On the test build, repeat the baseline and verify that default scans still use a single slow touch per grid point. With a supervised non-cutting test file, check that a failed scan, cancellation, lost approval or stale ID cannot advance to a queued tool change or the first file line. Verify that no old grid returns on unlock. Verify successful review and compensation separately. Use a sacrificial cut before production.
