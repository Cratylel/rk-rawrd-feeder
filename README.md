# rk-rawrd-feeder

A small replacement for `rkaiq_3A_server` on Rockchip RK3566/RK3568 (ISP_V21). It hands raw camera frames to the
ISP's readback input (`rkisp_rawrd2`), gives the ISP its parameters, and keeps cameras alive through MIPI glitches
that otherwise stall the ISP. Applications open the ISP's mainpath/selfpath nodes as usual.

```
sensor -> CSI -> raw frame in DDR -> [feeder] -> rkisp_rawrd2 -> ISP -> mainpath/selfpath -> your app
```

Frames are never copied. By default there is no statistics readout, AE or AWB: exposure, gain and frame rate stay
where you put them.

Developed on a Radxa CM3 (RK3566) with two OV9281 and the vendor kernel 6.1.84 (rkisp driver 2.6.1). Other sensors,
colour formats and online mode are implemented but have not run on hardware.

## Build

`./build.sh` cross-compiles `rk-rawrd-feeder` and the test client `camtest`; set `CC` for another arm64 compiler, or
`CC=gcc ./build.sh` on the board. Only libc is needed. `tests/run_host.sh` runs the feeder against a simulated kernel
on the development machine.

## Use

```
sudo ./rk-rawrd-feeder --list                                  # which cameras, which nodes
sudo ./rk-rawrd-feeder --fps 60 --exposure 850 --gain 128      # start before the app, keeps running across app restarts
sudo ./rk-rawrd-feeder --fps 60 --ae --sync-exposure --ctrl    # auto exposure, both cameras alike, control socket
```

Stop `rkaiq_3A_server` first; the two can't run together. `--help` lists all options. The less obvious ones:

| Option | |
|---|---|
| `--cam 0,1` / `--cams MASK` | Cameras by number (N of `rkisp-virN`). Default: all with a sensor linked |
| `--width --height --format` | Sensor mode, if the sensor driver offers it. Default: the mode the sensor is in. NV12 etc. is chosen by the app on the mainpath |
| `--mode online` | The kernel moves the frames, the feeder only supplies parameters. Only for a single camera wired straight to the ISP; no AE, no overrun protection. Untested |
| `--ae --ae-target N` | Auto exposure to a mean output level of N (0..255, default 110) |
| `--ae-max-exposure --ae-max-gain` | Bound AE, e.g. to limit motion blur |
| `--awb` | Grey-world white balance, colour sensors only. Untested |
| `--sync-exposure` | Same exposure and gain on every camera, also against changes made with `v4l2-ctl` |
| `--iq FILE` | ISP parameters, see below. `--dump-params` prints the result and exits |
| `--trigger external` | Needs a sensor driver with a "Trigger Mode" control, see below |
| `--log json`, `--verbose` | One JSON object per line; debug messages |
| `--watchdog SEC` | Exit with code 70 if a thread hangs that long (default 10) |
| `--dummy-mb N` | Size of the driver's dummy buffer. Default: computed from the frame rate |

Exit codes: 0 stopped, 1 setup failed, 2 usage, 70 watchdog, 75 ISP still wedged after five re-initializations.

### Auto exposure

Ten times a second the feeder samples about 6000 pixels of a raw frame the ISP is done with. Each step covers 60 % of
the error, at most a factor of 2, and the next measurement waits until the step is visible. Within 12 % of the target
nothing moves. Exposure time is used first, gain only when it runs out. The ISP's own statistics nodes are not used:
sampling needs no extra buffers or measurement blocks and costs nothing while AE is off.

### ISP parameters

`--iq` reads two kinds of file:

* **rkaiq IQ files** (`/etc/iqfiles/*.json`, scene `isp21`): black level, output gamma, CCM, lens shading and
  brightness/contrast. Everything else is ignored; sharpening and noise reduction would need rkaiq's algorithms.
  Modules the file marks as disabled stay off (`--iq-force` ignores that). For CCM the matrix of the
  file's default illuminant at saturation 100 is taken, the black level fits the `--gain` given.
* **its own format**, see `config/`. Keys: `blc`, `gamma` (45 points or `false`), `gamma_power`, `ccm`, `awb_gain`,
  `cproc`. Keys that are missing keep their default.

Grey sensors never get CCM, AWB or debayering. `--blc` and `--no-gamma` win over the file.

## Control socket

`--ctrl [PATH]` opens a Unix socket (default `/run/rk-rawrd-feeder/ctrl.sock`, group `video`). Send one command per
line; the reply is data lines and then a line `OK` or `ERR reason`. From the shell:

```
rk-rawrd-feeder ctl health            # exit code 1 if failed
rk-rawrd-feeder ctl stats json
rk-rawrd-feeder ctl set exposure 400 0
rk-rawrd-feeder ctl -s /other.sock pairs 5
```

| Command | |
|---|---|
| `health` | `ok`, `idle` (no app streams), `degraded` or `failed`, with the reason |
| `stats [json]` | per camera: state, fps, frames, gaps, drops, overruns, stalls, resets, I2C errors, ISP latency p50/p95/p99/max (last 256 frames), newest frame id and timestamp, exposure, gain |
| `get [NAME] [CAM]`, `set NAME VALUE [CAM]` | `exposure gain vblank fps blc gamma ae ae_target ae_max_exposure ae_max_gain awb sync_exposure trigger` |
| `frames [N] [CAM]` | newest frames: id, sensor sequence, timestamp, session |
| `pairs [N]` | frames of the first two cameras matched by timestamp, with the difference in µs |
| `subscribe` | from now on one `frame ...` line per frame |
| `params`, `reload` | parameters in effect; read the `--iq` file again |
| `reset capture\|readback [CAM]`, `cams`, `ping`, `help` | |
| `test stall-readback\|hang MS [CAM]` | fault injection, only with `--test-hooks` |

**Pairing frames.** `id` is the frame id given to the ISP and `ts_ns` the capture time (CLOCK_MONOTONIC), which the app
sees as buffer timestamp. Match on the timestamp. Ids keep rising through resets within one session and start over
when the app restarts its stream (`session` tells). Free-running sensors are up to half a frame apart.

## Install as a service

```
sudo install -m 755 rk-rawrd-feeder /usr/local/bin/
sudo install -m 644 udev/60-rk-rawrd-feeder.rules /etc/udev/rules.d/
sudo udevadm control --reload && sudo udevadm trigger
sudo install -m 644 systemd/rk-rawrd-feeder.service /etc/systemd/system/
echo 'FEEDER_OPTS="--fps 60 --exposure 850 --gain 128"' | sudo tee /etc/default/rk-rawrd-feeder
sudo systemctl daemon-reload
sudo systemctl disable --now rkaiq_3A.service
sudo systemctl enable --now rk-rawrd-feeder
```

The service runs without root as a member of group `video`, with `CAP_SYS_NICE` for realtime priority. By hand,
any member of `video` can start the feeder (`--no-rt` avoids the message about priority); `sudo` works too.
If the feeder restarts while an app is streaming, the app has to restart its stream: the driver announces a stream only once.

## What happens when things break

| Fault | Reaction |
|---|---|
| Raw frame overruns its buffer | Absorbed by padding, frame dropped, `overruns` counts |
| Raw writer never stops | Detected within 3.5 frames, writer reset; 128 MB of harmless mappings catch the data |
| No frames | Capture reset; on rkcif cameras this also power-cycles the sensor |
| Still no frames | Sensor probed over I2C (`i2c_errors`); on direct cameras its stream is toggled if the driver can |
| ISP doesn't return frames | Readback reset every 2 s. After three in a row: `failed`, the app must restart its stream |
| ISP wedged and streams stopped | Feeder re-executes itself. That closes all nodes, which powers the ISP down and resets it. Waits 5 s, or 1 s if an app restart did not help |
| ioctl sleeps longer than 3 s | Interrupted, fails with a timeout, `ioctl_timeouts` counts |
| Thread hangs | Process exits with code 70, systemd restarts it |

## Limits

* **The kernel warning "stop_streaming operation is leaving buf ... in active state"** can still appear when an rkcif
  camera is reset after its DMA wedged. The feeder now takes back all finished buffers before stopping, but the ones
  named here were lost by the rkcif driver; userspace can't return them, and `close()` runs the same check.
  The kernel reclaims them, so it is noise. A real fix belongs in rkcif's stop path.
* **An ioctl in an uninterruptible kernel sleep** can't be cancelled by anyone. The watchdog then ends the process,
  which only disappears once the kernel wait does.
* **No sysfs unbind/bind of the ISP.** `rkisp` never releases a virtual ISP's slot (`dev_num` only grows), so after a
  rebind `rkisp-vir0` is a different device and the old slot is a NULL pointer several driver loops dereference.
* **External trigger.** The OV9281 can do it, but the driver has to program it at stream start. The kernel used in development
  has no such control, so `--trigger external` refuses to start there. Writing the registers over I2C behind
  the driver's back would race with it and be undone at every start, and the sensor's FSIN pin must be wired.
* The conversion of CCM and brightness values was written from knowledge of rkaiq, not checked against its source or output.

## Tests

* `tests/run_host.sh`: no hardware. The whole feeder against a simulated kernel: sessions, IPC, recovery, watchdog, AE, IQ files.
* `sudo tests/soak.sh [TEST...]`: on the board. Injects MIPI errors, sensor stalls, readback stalls, a wedge and a hang,
  checks the counters and ends with `RESULT: PASS` or `FAIL`. `-a "CMD"` uses your app instead of `camtest`.
  It takes a few minutes; `sudo tests/soak.sh -d 1800 soak` is a plain endurance run.
* `tests/inject.py`: disturbs an OV9281's MIPI output through I2C registers.
* `tests/glitch_test.sh`, `stability.sh`, `wifi_scan_test.sh`, `run_test.sh`: the project-specific scripts behind the results in
  `logs/`; they expect this board's paths and test app.

## Source

`src/feeder.c` pipeline, recovery, watchdog, main · `topo.c` media graph · `iq.c` ISP parameters · `ae.c` AE/AWB ·
`ctrl.c` socket and client · `uapi/` Rockchip kernel headers.
`logs/fix_2026-12-30/feeder_hardened_5da86f93.c` is the last single-file version.
