---
title: FPV Video and IMU Dataset Capture
description: Capture FPV video and IMU datasets with GStreamer, test SD-card write speed, and validate frame timing and sensor alignment.
tags:
    - guide
    - fpv
    - dataset
    - video
    - camerain
    - sdcard
---

Capture FPV video and IMU datasets with GStreamer, test SD-card write speed, and validate frame timing and sensor alignment.

## Problem and target

An FPV training dataset pairs each video frame with the motion measured by an inertial measurement unit (IMU) and other sensors.  

The capture system must keep up with the:
- selected resolution
- frame rate
- preserve the required image quality
- retain enough timing information to align the two streams.

!!! warning 

    Independent camera and IMU clocks can start at different times and drift apart over a session.

### Project targets

- **Define the capture profile.** Specify resolution, frame rate, pixel format, image quality, and recording duration for the training task.
- **Qualify storage on the target recorder.** Derive the raw data rate, use SD speed classes to shortlist cards, and run a five-minute frame-paced `fio` test to measure throughput and stalls.
- **Verify the complete recording path.** Record and play a lossless clip. During a full intended session with IMU logging active, check the actual capture span, delivered frame count, largest timestamp gap, capture warnings, and file finalization.
- **Validate video–IMU alignment.** Retain the original logs, estimate clock offset and drift from shared events, and measure the residual timing error on a separate event. Define acceptable frame gaps and timing error from the needs of the training task.

### System block diagram

```mermaid
flowchart LR
    camera["Digital FPV camera"] -->|"Frames and capture timing"| recorder["Video capture, buffer, and encoder"]
    recorder -->|"Video file and available frame metadata"| storage["Recording storage"]
    imu["IMU"] -->|"Timestamped motion samples"| logger["IMU logger"]
    logger -->|"IMU log"| alignment["Frame timing checks and clock alignment"]
    storage -->|"Video and frame timing"| alignment
    events["Shared events or a common clock"] -.-> alignment
    alignment --> dataset["Aligned video and IMU dataset"]
```

The IMU log can be collected on the recorder or a separate controller. The alignment step uses the video timestamps and IMU timestamps together, with **shared events** or a **known common timebase** to establish their relationship. 
A playback timestamp identifies where a frame belongs in the clip. For exposure-level alignment, preserve the camera's capture timestamp and its clock information when the capture interface exposes them.

### Contents

- [Problem and target](#problem-and-target)
  - [Project targets](#project-targets)
  - [System block diagram](#system-block-diagram)
  - [Contents](#contents)
- [Install the tools](#install-the-tools)
- [Video recording formats](#video-recording-formats)
  - [Frame size and write bandwidth at 30 fps](#frame-size-and-write-bandwidth-at-30-fps)
- [SD card markings](#sd-card-markings)
- [Five-minute SD-card stress test](#five-minute-sd-card-stress-test)
  - [How this differs from SD Video Speed Class compliance](#how-this-differs-from-sd-video-speed-class-compliance)
- [Selected recording format](#selected-recording-format)
- [Camera focus and how to check it](#camera-focus-and-how-to-check-it)
  - [Preview and adjust focus](#preview-and-adjust-focus)
  - [Tip: List, read, and set camera properties](#tip-list-read-and-set-camera-properties)
  - [Tip: Set camera properties in GStreamer](#tip-set-camera-properties-in-gstreamer)
  - [Live focus meter on Linux](#live-focus-meter-on-linux)
  - [Optional sharpness score](#optional-sharpness-score)
- [Capture 60 seconds with GStreamer](#capture-60-seconds-with-gstreamer)
- [Play the recording](#play-the-recording)
- [Extract frame timestamps and align them with the FPV IMU](#extract-frame-timestamps-and-align-them-with-the-fpv-imu)
- [Summary](#summary)
  - [Before recording](#before-recording)
  - [Verify the result](#verify-the-result)


---

## Install the tools

On Debian or Ubuntu, install the utilities for SD-card benchmarking, camera controls, FFV1/MKV capture, playback, and timestamp export:

```bash
sudo apt update
sudo apt install fio v4l-utils gstreamer1.0-tools \
  gstreamer1.0-plugins-base gstreamer1.0-plugins-good \
  gstreamer1.0-libav ffmpeg python3
```

Check that GStreamer exposes the camera source, FFV1 encoder, and MKV muxer:

```bash
for element in v4l2src avenc_ffv1 matroskamux; do
  gst-inspect-1.0 "$element" >/dev/null || break
done
```

The timestamp CSV example uses Python's standard library. For the optional sharpness score, install OpenCV with `sudo apt install python3-opencv`, or use pip in a virtual environment:

```bash
sudo apt install python3-venv
python3 -m venv .venv-focus
. .venv-focus/bin/activate
python -m pip install opencv-python-headless
```

For the optional **uscope-linux** desktop preview, install its GTK and Python dependencies through APT and run it with the system Python. [uscope-linux installation instructions](https://github.com/DrKropp/uscope-linux/#installation)

```bash
sudo apt install git python3-gi python3-gi-cairo gir1.2-gtk-3.0 libv4l-0 \
  python3-numpy python3-scipy python3-opencv python3-pyudev
```

## Video recording formats

These three options cover the main trade-offs for dataset capture. Raw YUYV preserves the camera bytes with minimal processing. FFV1 preserves pixel values while reducing storage use. Camera-native MJPEG reduces storage and host CPU load while keeping each frame independently decodable. MP4 with H.264 or H.265 is useful when smaller files or distribution matter. Typical H.264 and H.265 recordings use lossy compression and often depend on neighboring frames, which can alter fine detail and require decoding other frames to extract one image. MP4 is the container. The codec and encoder settings determine fidelity and frame dependencies. This guide prefers FFV1 in MKV when the recorder can sustain the target rate.

| Recording format | Pixel fidelity | CPU and storage | Timing and validation | Choose it when |
| --- | --- | --- | --- | --- |
| Raw YUYV + CSV | Original camera bytes | No encoding. At 640×480 and 30 fps, video alone needs **18.432 MB/s** or **66.4 GB/hour**. | Save each frame's capture timestamp and sequence number in the CSV. | You need exact capture bytes and per-frame metadata, CPU is limited, and storage has verified write headroom. |
| Lossless FFV1 in MKV | Identical pixel values after decoding | Software encoding uses CPU. Storage savings vary by scene. | MKV stores presentation timestamps. Verify encoding keeps up, and log capture timestamps if needed for IMU alignment. | You need exact pixel values in a playable file and the recorder sustains lossless encoding at the target rate. This is the preferred workflow in this guide. |
| Camera-native MJPEG in MKV | Lossy JPEG. Each frame decodes independently. | Saves camera-encoded frames without re-encoding. Storage use varies by scene. | Verify the camera supports the target mode. Measure the bitrate and check whether compression affects training. | Your training task tolerates JPEG compression and the camera offers native MJPEG at the target mode. Choose it when recorder CPU or storage is limited. |

---

### Frame size and write bandwidth at 30 fps

For tightly packed uncompressed frames, multiply **width × height × bytes per pixel** to get the frame size. Multiply by **30** to get bytes per second. The resolution columns below show **MB/s** (1 MB = 1,000,000 bytes).

| Pixel format | Pixel layout | Pixel size (bytes/pixel) | Frame size at 640×480 (bytes/frame) | 640×360 (MB/s) | 640×480 (MB/s) | 1280×720 (MB/s) | 1920×1080 (MB/s) |
| --- | --- | ---: | ---: | ---: | ---: | ---: | ---: |
| GREY / Gray8 | 8-bit grayscale | 1 | 307,200 | 6.912 | 9.216 | 27.648 | 62.208 |
| NV12 / I420 | 8-bit YUV 4:2:0 | 1.5 | 460,800 | 10.368 | 13.824 | 41.472 | 93.312 |
| YUYV / UYVY | 8-bit YUV 4:2:2 | 2 | 614,400 | 13.824 | 18.432 | 55.296 | 124.416 |
| RGB24 / BGR24 | 8 bits per color channel | 3 | 921,600 | 20.736 | 27.648 | 82.944 | 186.624 |
| RGBA32 / BGRA32 | 8 bits per channel, including alpha | 4 | 1,228,800 | 27.648 | 36.864 | 110.592 | 248.832 |

NV12 stores one full-resolution luma plane and one interleaved chroma plane at half width and half height. I420 stores the chroma samples in two separate planes. Both average **1.5 bytes per pixel**. If the driver adds row padding or extra plane storage, use its actual payload size for bandwidth calculations. Compressed formats such as MJPEG, H.264, and FFV1 have variable frame sizes, so measure their bitrate on representative recordings.

The table estimates storage requirements across capture modes. This C920 advertises YUYV at **640×480 at 30 fps**, **1280×720 at 10 fps**, and **1920×1080 at 5 fps**. The higher-resolution 30 fps values illustrate the bandwidth another camera or capture mode would need.

---

## SD card markings

![SD card and camera markings for C10, U3, V90, and E300](images/sd-card-speed-class-markings.png)

The circled symbols show four speed-class families. E300 is an SD Express speed-class marking. [SD Association speed classes](https://www.sdcard.org/developers/sd-standard-overview/speed-class/)

![SD speed-class chart comparing C, U, V, and SD Express E ratings from 2 to 600 MB/s](images/sd-card-speed-class-chart.png)

The chart compares minimum write rates across speed-class families. Its video examples are illustrative. For raw capture, compare the card's write rate with the calculated stream rate of **18.432 MB/s**. [SD Association speed classes](https://www.sdcard.org/developers/sd-standard-overview/speed-class/)

| Marking | What it tells you |
|---|---|
| SDHC or SDXC | Capacity family |
| Roman numeral I or II | UHS bus generation |
| C2, C4, C6, C10 | Minimum sequential write speed of 2, 4, 6, or 10 MB/s |
| U1, U3 | Minimum sequential write speed of 10 or 30 MB/s |
| V6, V10, V30, V60, V90 | Minimum sequential write speed of 6, 10, 30, 60, or 90 MB/s |

A Transcend card marked **SDHC I** identifies the capacity family and UHS-I bus. Look for a separate **1 inside a U** to identify U1. For an 18.432 MB/s raw stream, **U3 or V30** is the first rating in its respective family above the required write rate. Speed-class ratings apply under the SD standard's test conditions with a compatible host. Benchmark the card in the Radxa, since the reader, filesystem, and card condition affect the result. [SD Association speed classes](https://www.sdcard.org/developers/sd-standard-overview/speed-class/?utm_source=chatgpt.com)

---

## Five-minute SD-card stress test

The camera produces a frame about every **33 ms**. A quick sequential copy with `dd` gives average write throughput. This `fio` workload also models the frame size and arrival rate, counts writes, and reports completion latency. The earlier **304 ms** stall lasted about nine frame intervals. A recorder needs buffering to absorb such stalls and spare throughput to drain the queue afterward.

Run this command on the target recorder. Confirm that `$HOME` is on the SD card and has **at least 7 GB free**. The test file is removed at exit and the bandwidth log is retained.

```bash
findmnt -T "$HOME"
df -h "$HOME"

(
  set -e
  testfile=$(mktemp "$HOME/fio-camera-test.XXXXXX")
  trap 'rm -- "$testfile"' EXIT

  fio_bin=fio
  if ! command -v fio >/dev/null; then
    root="$HOME/.local/opt/fio-bookworm"
    lib="$root/usr/lib/aarch64-linux-gnu"
    export LD_LIBRARY_PATH="$lib:$lib/ceph${LD_LIBRARY_PATH:+:$LD_LIBRARY_PATH}"
    fio_bin="$root/usr/bin/fio"
  fi

  logdir=$(mktemp -d "$HOME/c920-stress.XXXXXX")
  printf 'Bandwidth logs: %s\n' "$logdir"

  "$fio_bin" --name=c920-yuyv-5min --filename="$testfile" \
    --rw=write --bs=614400 --ioengine=psync --iodepth=1 --direct=1 \
    --size=6G --fallocate=none --create_on_open=1 \
    --rate_iops=30 --time_based --runtime=300 --end_fsync=1 \
    --write_bw_log="$logdir/c920" --log_avg_msec=1000 \
    --group_reporting --eta=never
)
```

| Argument | What it does in this test |
|---|---|
| `"$fio_bin"` | Runs the system `fio` or the copy installed in the Radxa user's home directory. |
| `--name=c920-yuyv-5min` | Labels the job in the results. |
| `--filename="$testfile"` | Writes to the temporary file on the mounted SD card. |
| `--rw=write` | Writes sequentially, simulating frames appended to a recording. |
| `--bs=614400` | Uses one 614,400-byte write per simulated 640×480 YUYV frame. |
| `--ioengine=psync` | Uses blocking positioned writes (`pwrite`). |
| `--iodepth=1` | Keeps at most one I/O in flight. |
| `--direct=1` | Bypasses the Linux page cache so RAM buffering does not mask storage speed. |
| `--size=6G` | Sets a 6 GiB write region. It fits the 5.53 GB five-minute workload without wrapping. |
| `--fallocate=none` | Skips reserving disk space upfront, so filesystem allocation can happen as the file grows. |
| `--create_on_open=1` | Defers fio's file preparation until the job opens the file. The shell already provides an empty file via `mktemp`. |
| `--rate_iops=30` | Caps the job at 30 write operations per second, equivalent to 18.432 MB/s. The achieved rate can be lower. |
| `--time_based` | Runs for the configured duration, repeating the workload if the write region is exhausted. |
| `--runtime=300` | Sets the timed I/O phase to five minutes. |
| `--end_fsync=1` | Requests a final flush after the write phase. |
| `--write_bw_log="$logdir/c920"` | Saves the bandwidth samples under a unique log directory. |
| `--log_avg_msec=1000` | Averages bandwidth samples over one-second windows. |
| `--group_reporting` | Reports aggregate statistics per job group. This test has one job. |
| `--eta=never` | Suppresses the live ETA display and keeps the final report. |

[fio option reference](https://fio.readthedocs.io/en/latest/fio_doc.html)

At full rate, expect **about 9,000 writes**, **5.53 GB** transferred, and **18.432 MB/s**. Check the write count in `issued rwts`, the average bandwidth, and the one-second log for dips. Inspect completion latency for individual stalls. A pass shows the card sustained the simulated stream during this run. The rate cap leaves peak throughput unmeasured.

Then run the actual recording pipeline for the intended session length, with representative scenes and IMU logging active. Verify frame count, timestamp gaps, and file finalization.

### How this differs from SD Video Speed Class compliance

Video recording needs a <u>**sustained**</u> write rate because the camera keeps producing frames while the card is busy. Video Speed Class defines minimum sequential write performance under a specified card and host protocol. A rating such as V30 gives a common basis for choosing cards, even when advertised peak speeds differ. [SD Association Video Speed Class overview](https://www.sdcard.org/developers/sd-standard-overview/speed-class/)

---

## Selected recording format

The preferred recording workflow is **GStreamer with lossless FFV1 in MKV**. Use **640×480 YUYV 4:2:2 at 30 fps** as the camera input and **lossless FFV1 in Matroska (MKV)** as the saved format. GStreamer rearranges the packed YUYV samples into planar Y42B for FFV1 encoding. The original pixel values are preserved after decoding, and MKV stores presentation timestamps so we can inspect frame cadence and align the clip with IMU events.

Raw YUYV needs **18.432 MB/s**, slightly above the **18.0 MB/s** measured on the reference SD card in the 60-second test. FFV1 reduces the volume written without the pixel changes introduced by MJPEG. The trade-off is encoding CPU time and a bitrate that varies by scene. The GStreamer test below checks whether the recorder can sustain the target frame rate with this format.



| Choice | Pros | Cons |
| --- | --- | --- |
| 640×480 YUYV at 30 fps | Preserves the camera's uncompressed 4:2:2 samples and provides a nominal frame interval of 33.3 ms. | Raw capture requires 18.432 MB/s. The actual frame cadence still depends on the camera and exposure settings. |
| FFV1 lossless encoding | Preserves pixel values and reduces the amount of data written to storage. | Uses CPU during capture. File size varies with the scene, and sustained 30 fps on the Radxa still needs verification. |
| MKV container | Keeps video and presentation timestamps together for playback and frame-timing checks. | Presentation timestamps alone do not align the video with the IMU clock. Keep a capture-timestamp log if the application needs it. |

---

## Camera focus and how to check it

Focus determines which distance appears sharp. **Depth of field** is the range of distances that appear acceptably sharp. For an FPV dataset, choose focus so the features the model needs remain clear across the intended working range.

1. Mount the camera as it will be used. Place a well-lit, stationary target with fine detail, such as printed text or a focus chart, at a representative distance.
2. Inspect a frame at native size. Check the center and the areas the model uses. Repeat at the nearest and farthest distances you expect to record.
3. Compare the stationary result with a moving capture. If the stationary target is sharp and motion introduces blur, check exposure time and mount vibration. Repeat the check with the final recording settings.

### Preview and adjust focus

Use `v4l2-ctl` to discover camera controls. Set `camera` to the correct capture node. On a machine with a display, preview with `ffplay` as shown below. On a headless Radxa, use the [GStreamer recorder](radxa_lossless_recorder.sh) to save a short clip, then copy it to a machine with a display and inspect a frame after focus settles. Close the preview before starting another capture.

```bash
camera=/dev/video0  # Replace with the camera capture node.
v4l2-ctl -d "$camera" --list-ctrls
ffplay -f v4l2 -input_format yuyv422 -video_size 640x480 -framerate 30 "$camera"
```

For the C920, note the current autofocus mode and manual focus value before changing them. Disable continuous autofocus and try several nearby manual values, comparing the same target after each adjustment. The observed range is 0–250 in steps of 5. The value below is an example. On a mechanically adjustable camera, turn the lens in small increments and inspect the same target at each setting.

```bash
v4l2-ctl -d "$camera" --get-ctrl=focus_automatic_continuous,focus_absolute
v4l2-ctl -d "$camera" --set-ctrl=focus_automatic_continuous=0
v4l2-ctl -d "$camera" --set-ctrl=focus_absolute=50
# Restore continuous autofocus if it was originally enabled.
v4l2-ctl -d "$camera" --set-ctrl=focus_automatic_continuous=1
```

If the camera was originally in manual mode, restore the saved manual value instead. If you keep the new manual setting for recording, include it in the session notes.

### Tip: List, read, and set camera properties

Use the capture device you identified above. The controls and accepted values depend on the camera and driver.

| Action | Command |
| --- | --- |
| Find camera devices | `v4l2-ctl --list-devices` |
| List controls, ranges, current values, and menu choices | `v4l2-ctl -d "$camera" --list-ctrls-menus` |
| Read a control | `v4l2-ctl -d "$camera" --get-ctrl=brightness` |
| Set a control | `v4l2-ctl -d "$camera" --set-ctrl=brightness=128` |
| List supported formats, resolutions, and frame rates | `v4l2-ctl -d "$camera" --list-formats-ext` |
| Read the current format and frame rate | `v4l2-ctl -d "$camera" --get-fmt-video --get-parm` |

Read the original value before changing it. Here, `brightness=128` is an example. Use a control name and value supported by your camera, then read it back to confirm the change. If a manual control is marked `inactive`, check whether its automatic mode is enabled.

### Tip: Set camera properties in GStreamer

Use `gst-inspect-1.0 v4l2src` to list GStreamer element properties and `v4l2-ctl -d "$camera" --list-ctrls-menus` to find the controls and ranges supported by the camera. Set camera controls at startup using the `extra-controls` property on `v4l2src`. The quoted value is a GStreamer structure. Use the control names reported by `v4l2-ctl` and values supported by the device.

```bash
# Example preview. Replace the brightness value with one supported by your camera.
gst-launch-1.0 v4l2src device="$camera" \
  extra-controls="controls,brightness=(int)128" ! \
  videoconvert ! autovideosink
```

For recording, add the same `extra-controls` property to the capture pipeline's `v4l2src`. Separate multiple settings with commas inside the quoted structure. For manual focus or exposure, disable the corresponding automatic mode if it makes the manual control inactive. Check the result while the pipeline runs with `v4l2-ctl -d "$camera" --get-ctrl=brightness`. Record the original settings first and restore them as needed after testing.

Use a caps filter such as `video/x-raw,format=YUY2,width=640,height=480,framerate=30/1` to select a supported capture mode. Use `extra-controls` for settings such as brightness, gain, or focus.

### Live focus meter on Linux

[uscope-linux](https://github.com/DrKropp/uscope-linux/) is a standalone GTK app for UVC cameras. It displays a live sharpness score and offers a **Focus peaking** overlay. Follow the project's dependency instructions, then run from a checkout on a Linux desktop:

```bash
git clone https://github.com/DrKropp/uscope-linux.git
cd uscope-linux
python3 uscope.py --list
python3 uscope.py --device /dev/video4  # Replace with your camera's listed device.
```

Keep a detailed target still at the intended working distance. Turn on **Focus peaking** and adjust focus slowly past the peak, then return to the highest stable score. The app displays the current score, so note the lens position or control value yourself. Close the preview before starting the recorder.

Revision `6436609` opened the C920 on the reference laptop, displayed a live focus score at about 25 fps, and continued updating with peaking enabled. This checked the live preview and readout. Lens calibration and Radxa compatibility were not tested.

### Optional sharpness score

With Python OpenCV installed, compare saved PNG crops of the **same part of the target**. Keep the camera position, lighting, exposure, gain, and crop size fixed. A higher variance of the Laplacian usually indicates sharper edges under those conditions. Noise can also raise the score, so confirm the ranking visually.

```bash
python3 -c '
import sys
import cv2

for path in sys.argv[1:]:
    gray = cv2.imread(path, cv2.IMREAD_GRAYSCALE)
    if gray is None:
        raise SystemExit(f"Could not read {path}")
    print(f"{path}: {cv2.Laplacian(gray, cv2.CV_64F).var():.1f}")
' focus-*.png
```

---

## Capture 60 seconds with GStreamer

After [installing the tools](#install-the-tools), identify the camera and select a supported YUYV mode. Use the same camera device in the capture block.

```bash
v4l2-ctl --list-devices
camera=/dev/video0  # Replace with the camera's capture node or stable by-id symlink.
v4l2-ctl -d "$camera" --list-formats-ext
```

!!! warning "Logitech C920 dynamic frame rate"
    The C920 can reduce delivered fps under automatic exposure. For a fixed-rate test, read its current setting and disable dynamic frame rate before recording. Run the restore command after capture in the same shell.

    ```bash
    old_rate=$(v4l2-ctl -d "$camera" --get-ctrl=exposure_dynamic_framerate | awk '{print $2}')
    v4l2-ctl -d "$camera" --set-ctrl=exposure_dynamic_framerate=0
    # After capture:
    v4l2-ctl -d "$camera" --set-ctrl="exposure_dynamic_framerate=$old_rate"
    ```

Copy the full block into a Bash shell from the directory where you want to save the clip. Edit the camera and capture settings at the top. The 60-second limit includes startup, and GStreamer finalizes the MKV when the timer expires.

```bash
(
  set -e
  camera=/dev/video0
  width=640
  height=480
  fps=30/1
  duration=60s

  clip=$(mktemp --suffix=.mkv ./video-capture-XXXXXX)
  printf 'Recording to %s\n' "$clip"

  timeout --preserve-status --signal=INT --kill-after=15s "$duration" \
    gst-launch-1.0 -e \
      v4l2src device="$camera" io-mode=mmap ! \
      "video/x-raw,format=YUY2,width=$width,height=$height,framerate=$fps" ! \
      queue max-size-buffers=0 max-size-bytes=0 max-size-time=2000000000 ! \
      videoconvert ! 'video/x-raw,format=Y42B' ! \
      avenc_ffv1 ! matroskamux ! filesink location="$clip" sync=false
)
```

!!! tip "Choose the camera I/O mode"
    `io-mode=mmap` lets GStreamer read from camera-driver buffers mapped into its address space. It applies to frame capture. Color conversion, FFV1 encoding, and file writes are separate steps.

    If the camera driver rejects `mmap`, try `io-mode=auto` so GStreamer can select a supported mode. `io-mode=dmabuf` can help share buffers with compatible downstream elements. This software encoding pipeline can still require copies, and DMA-BUF does not increase the SD card's sustained write speed.

    Run `gst-inspect-1.0 v4l2src` to see the modes exposed by your GStreamer version. Verify the mode on the actual camera by checking capture warnings, frame count, and timestamp gaps.

GStreamer calls packed YUYV **YUY2**. The conversion to planar **Y42B** rearranges the same 4:2:2 samples for FFV1. Keep the timestamp cadence from capture. A fixed output frame-rate conversion could hide capture timing gaps. The [companion recorder script](radxa_lossless_recorder.sh) uses the same pipeline and can also stop after a requested number of frames. [GStreamer FFV1 encoder](https://gstreamer.freedesktop.org/documentation/libav/avenc_ffv1.html)

Set `clip` to the file printed above and check the saved result. At the example rate of 30 fps, expect close to **1,800 frames in about 60 seconds**, with frame timestamps spaced near **33.33 ms**. For another rate, calculate the expected count from the capture duration and the selected fps. Check GStreamer's warnings, then use the frame timestamp export below to check cadence and gaps. Before collecting a full dataset, repeat for the intended session length with representative lighting, motion, and IMU logging.

```bash
clip="./video-capture-XXXXXX.mkv"  # Replace with the saved path.
ffprobe -v error -select_streams v:0 -count_frames \
  -show_entries stream=codec_name,pix_fmt,width,height,nb_read_frames:format=duration,size \
  -of default=nw=1 "$clip"
```

## Play the recording

```bash
# GStreamer
gst-launch-1.0 filesrc location="$clip" ! matroskademux ! \
  avdec_ffv1 ! videoconvert ! autovideosink

# FFmpeg's player
ffplay "$clip"
```

---

## Extract frame timestamps and align them with the FPV IMU

Export one MKV presentation timestamp per decoded video frame. The CSV uses zero-based indices. Timestamp differences show delivered frame cadence, including gaps. Inspect the largest consecutive gap and report missing or non-increasing timestamps. These are playback timestamps. The current pipeline does not export camera sequence numbers or original driver capture timestamps.

```bash
set -o pipefail
ffprobe -v error -select_streams v:0 -show_frames \
  -show_entries frame=best_effort_timestamp_time -of json "$clip" |
python3 -c '
import csv
import json
import sys

writer = csv.writer(sys.stdout)
writer.writerow(["frame_index", "video_pts_s"])
for index, frame in enumerate(json.load(sys.stdin)["frames"]):
    writer.writerow([index, frame.get("best_effort_timestamp_time", "")])
' > frames.csv
```

For PNG frames numbered to match that CSV, write one image per decoded frame without frame-rate conversion. The original FFV1 clip remains the source for the exact YUV samples.

```bash
mkdir -p frames
ffmpeg -i "$clip" -map 0:v:0 -fps_mode passthrough \
  -start_number 0 'frames/frame_%06d.png'
```

MKV timestamps are on the **video timeline**. The FPV IMU log may use a separate clock, different units, and a different time origin. Use the following workflow to put them on one timeline.

1. **Keep both original logs.** Save the MKV, frame CSV, and IMU log with each session. Record the IMU timestamp units, sensor or controller clock, and any known resets or counter wrap.
2. **Establish a common event.** Ideally record an electrical trigger in the IMU log that also drives an LED visible to the C920. Without a trigger, rigidly mount the camera and IMU together and make several distinct rotations visible against a stationary scene. Match peaks in visual rotation speed to peaks in gyro magnitude. Place events near the beginning and end to measure drift.
3. **Map clocks.** Convert both timestamp columns to seconds. From two matched events, calculate `scale = (imu_end - imu_start) / (video_end - video_start)` and `offset = imu_start - scale * video_start`. Then map each frame with `imu_time = scale * video_pts_s + offset`. Use more matched events to fit and check the mapping when possible. Fit clips separately if their timestamp origins reset.
4. **Join and validate.** Interpolate gyro and accelerometer samples between their bracketing timestamps, or match the nearest sample and retain the time error. For visual-inertial methods, also keep all IMU samples between consecutive frames. Check the mapping on a separate event, flag missing timestamps and suspect frame gaps, and save the fitted scale, offset, and residual timing error with the dataset.

At 30 fps the image period is about 33 ms, so a visible trigger detected only by frame index gives a frame-scale timing measurement. If training needs finer alignment, characterize the event detection and exposure timestamp offset with multiple trials.

---

## Summary

Use GStreamer to save lossless FFV1 in MKV when the dataset needs to preserve camera pixel values and the recorder can encode at the required rate. Treat camera timing, storage throughput, and IMU alignment as separate checks.

### Before recording

- [ ] Confirm the camera supports the required resolution, pixel format, and frame rate together. Check focus over the intended working distances and verify exposure settings under representative lighting.
- [ ] Confirm the output path is on the intended storage and check free space for the full session.
- [ ] Run the [five-minute SD-card stress test](#five-minute-sd-card-stress-test) on the target card and recorder. Match the write size and rate to the intended workload. Check that the completed write count and sustained bandwidth meet the target, and that write stalls fit within the recorder's buffer with enough throughput to drain it.
- [ ] Confirm IMU logging is active. Record timestamp units and clock sources, and arrange a shared event or timebase for alignment.

### Verify the result

- [ ] Confirm the saved MKV opens and decodes. Check the codec, dimensions, frame count, and duration against the capture profile.
- [ ] Use frame timestamps to calculate the delivered frame rate and largest gap. Check for missing or non-increasing timestamps and review capture warnings. Compare against the dataset's timing requirements.
- [ ] Align the video and IMU clocks and measure the timing error against a separate shared event. Keep the original clip, IMU log, frame timestamp export, and clock mapping together.
- [ ] Repeat for the full intended session with representative lighting, motion, and concurrent logging before collecting the dataset.
