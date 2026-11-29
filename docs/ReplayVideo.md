# ReplayVideo

`dai::node::ReplayVideo` reads a video file, a directory of frames, or an archive and sends `ImgFrame` messages. On RVC4 it runs on the device unless `setRunOnHost(true)` is set. On RVC2, and in a pipeline with no device, it runs on the host. `setRunOnHost(false)` on RVC2 or with no device fails when the pipeline starts.

`ReplayMetadataOnly` (also called `ReplayMessage`) replays one `.mcap` file with the stored messages. It follows the same host and device rule.

Setters record the configuration. The pipeline checks it at start.

## Sources

`setReplayVideoFile(path)` is a host path. `setSource(path, DEVICE)` is an absolute path that is already on the device. A relative device path fails at start.

The host path may be:

- an `.mp4` file with H.264, H.265, or MJPEG
- an `.avi` file with FFV1 or MJPEG
- a directory of `<stream>_<number>.dai`, `.jpg`, or `.png` files
- a `.tar`, `.tar.gz`, or `.tar.xz` archive of one of those

Video must be 8-bit 4:2:0. VP8 and VP9 are not accepted. A `.dai` file that holds an H.264 or H.265 `EncodedFrame` fails at start. `BITSTREAM` fails at start.

`setArchiveEntry(name)` selects one stream inside an archive or a holistic directory. The entry is the record name, for example `CameraCAM_A`. It can name a directory, `<name>.mp4`, `<name>.avi`, or `<name>.mcap`.

`setReplayMetadataFile` attaches an `ImgFrame` `.mcap` sidecar. For a directory, `<stream>.mcap` is used when it is present. A `.dai` stream ignores that sidecar and logs one warning. A sidecar with fewer messages than frames fails at start. Extra messages are not a mismatch when they contain each frame's sequence number: the frame is paired by that number, and that paired frame's size must match. A directory whose filename sequences are missing from the sidecar fails at start.

## Output

The default output type is `YUV420p`. `setOutFrameType` accepts `NV12`, `YUV420p`, `GRAY8`, `RGB888i`, `BGR888i`, `RGB888p`, `BGR888p`, and `RAW8`. An unset `.dai` stream keeps the type stored in the files, including a type outside that set such as `RAW16`. Setting a type or a size on a `RAW16` stream fails at start.

`setSize` resizes. Both sides must be positive and even. The check runs at start. A size equal to the source is not resized, and the bytes stay equal. The frame transformation is scaled by the same ratio. There is no half-pixel shift.

`getOutFrameType()` returns the configured type. Until `setOutFrameType` is called, that value stays `YUV420p` even when a `.dai` stream is sent in its stored type.

YUV420p, NV12, and gray share one luma plane: replay copies that plane and only rearranges chroma. Conversion between those formats and RGB uses one OpenCV BT.601 transform, including JPEG and MJPEG. PNG color type 3 and 16-bit PNG fail at start.

## Rate, loop, and timestamps

`setFps` sets the send rate. `0` is the same as not set. Negative or non-finite values fail at start. A positive fps sets an interval of `1/fps`, including a 1 ms interval for `1000`. The first frame is sent immediately, and that send is time zero. Frame n is due at n intervals on that grid: one frame in each window, for example `[0, 4)`, `[4, 8)`, `[8, 12)` ms at 250 fps. Decoding happens before the wait. The wait is a normal sleep, so it may wake a little late inside the window. The next due time stays on the original grid, and a late wake does not stretch the following intervals. A frame that is already due is sent immediately, including a backlog after a slow decode or a blocked send. Every frame is still sent. Host and device replay use the same timing policy.

Without fps, the node uses the original recorded device-timestamp gaps, including timestamps stored in `.dai` frames. A raw gap greater than twice the nominal period is paced as one nominal period; the frame timestamp still keeps that recorded gap. A gap that is not positive becomes 1/30 s. The gap between passes is one nominal period. With no timestamps at all, the rate is 30 fps, independent of the video's container frame rate.

Recorded sequence numbers and timestamps are kept while the shared loop index is 0. That index is the steady time since the first prepared `ReplayVideo` or `ReplayMetadataOnly` in the pipeline entered `run`, divided by the longest prepared span, and it never moves past the pass that node is sending. A late decode or a blocked consumer does not advance it. It is 0 when that span is 0. A node that has sent every frame of the current pass does not send again until that span has elapsed. A shorter stream stays quiet for the rest of the loop, and a fast loop waits the same way, so the next frame is stamped with the new index instead of repeating the recorded numbers. Every such node adds the index times that span to the timestamps and the index times the longest sequence stride to the sequence. A node's span is the recorded device-timestamp range plus one nominal interval, or just the nominal interval when it has fewer than two frames. The nominal interval is `1/fps` when fps is set and is not exactly 1000. When fps is unset or exactly 1000, it is the mean of the recorded device timestamps, or 1/30 s for a single frame.

`ts`, `tsDevice`, and `tsSystem` move by the same amount. A stream with no metadata uses the actual send start time for `ts` and `tsDevice`, so a catch-up burst keeps those timestamps close together. It leaves `tsSystem` unset and numbers sequences from 0.

`setLoop(true)` is the default. The node returns to the first frame after the last one. `setStopPipelineAtEnd` has no effect while looping. With loop off, the node logs `Replay finished` and, by default, stops the pipeline. `setStopPipelineAtEnd(false)` ends the node thread and leaves the pipeline running. When several `ReplayVideo` or `ReplayMetadataOnly` nodes in the same pipeline are set to stop, the pipeline stops only after every one of them has finished.

When RVC4 replay stops its device pipeline, the host observes that state and completes normal pipeline shutdown without requiring application polling or a disconnect. `wait()` and `run()` return after that shutdown.

Automatic pipeline stop can discard frames still queued for consumers. To drain every frame, use `setStopPipelineAtEnd(false)` and stop the pipeline after the consumer has received the expected count.

## Cache

Host files are read in place. An archive is extracted into the host cache. A source that is sent to an RVC4 device is uploaded once, in 1 MiB chunks, under its SHA-256. Unpacked frame directories are uploaded directly; they do not need an archive. Their hash includes each direct, non-hidden regular filename and its contents in filename order. Nested directories are ignored. The device verifies the hash before publishing the cache entry. A later run with the same source logs `Replay cache hit <hash>` and does not upload again.

The default limit is 32 GiB. `ReplayVideo::setReplayCacheLimit` changes it and does not delete anything by itself. Entries that are not in use are removed when a new entry would pass the limit or the free space. The oldest entry goes first. An entry larger than the limit fails before anything is removed.

`setPersistentUpload(true)` keeps the entries created by that start after the pipeline stops. The default keeps them. Calling `setPersistentUpload(false)` before starting removes them. An entry shared with another node that requests persistence remains persistent. `DEPTHAI_REPLAY_CACHE` selects the host cache directory. `DEPTHAI_REPLAY_PERSISTENT_UPLOAD=1` and `DEPTHAI_REPLAY_DECODE_MODE=PRE_DECODE` apply when the setters were not called.

`ReplayVideo::getReplayCacheInfo` and `clearReplayCache` read and clean the host cache. The same methods on `Device`, along with `Device::setReplayCacheLimit`, talk to the RVC4 cache. The device limit persists across reconnects, and changing it does not immediately remove entries. Sources prepared for a starting pipeline remain in use until that pipeline releases them. The device methods throw on any other platform and need firmware that implements the cache RPC. This repository does not contain that firmware.

`PRE_DECODE` decodes every frame before the pipeline starts and reuses that set on the next run. `STREAM` is the default. It checks the source at start, decodes the first frame, and decodes the rest during the run. A frame that changes or fails during the run stops the pipeline.

## Camera and models

`Camera::setMockIsp` and `Camera::build` link the replay output to `mockIsp`. They set the output type to `NV12` on RVC4 and to `YUV420p` on RVC2, and they copy the size and fps onto the mock ISP. A device path with no `setSize` asks the device for the size. An archive with no `setSize` fails in `setMockIsp` because the size is not known until the recording is opened by holistic replay.

`NeuralNetwork::build(ReplayVideo, model, fps)` sets the type, size, and fps from the model. A model type outside the accepted output types fails and the error names the type.

## Holistic replay

`Pipeline::enableHolisticReplay(path)` still builds the replay nodes. The optional `onEnd` argument is `HolisticReplayOnEnd::LOOP` (play again), `STOP` (play once and stop the pipeline after every stream has finished), or `NOTHING` (play once and leave the pipeline running). Omitting it uses `replayOnEnd` in the recording's `record_config.json` (`"loop"`, `"stop"`, or `"nothing"`). When that field is absent the nodes loop. `DEPTHAI_REPLAY_ON_END` sets the same three values when replay is enabled with `DEPTHAI_REPLAY`, and it overrides the JSON field. The `enableHolisticReplay` argument overrides both. On RVC2 it extracts the recording on the host, as before. On RVC4 it does not extract the recording for the run. Each camera gets one `ReplayVideo`, and each other source, including the IMU, gets one `ReplayMetadataOnly`. Every node uses the recording path and `setArchiveEntry`. The entry is the record name, or `<folder>/<name>` when the files sit in one enclosing folder. The nodes leave fps unset and use `NV12` unless the legacy flag asks for `YUV420p`. `STOP` does not stop the pipeline when the shortest stream finishes. It stops after every replay node created for the recording has sent its last message.

The whole recording is one cache entry. A directory is packed into one tar so it can be uploaded as that entry. The pack is not the size probe. The probe reads the video, the first and last `.dai` frame, the first image of a frame folder, or the `.mcap` so the camera mock ISP size is known before start. Each call uses its own temporary directory and deletes only that call's probe folder.

A camera stream is a video (`.mp4`, or `.avi` when there is no `.mp4`), with or without metadata, or a directory of `.dai`, `.jpg`, or `.png` frames, or a `.mcap` of full frames. When both `.mp4` and `.avi` exist, `.mp4` is used. The metadata count must match the frame count when metadata is present. A recording that breaks that rule fails at start.

## What this repository does not do

RVC4 firmware is not in this repository. The host sends the node properties and the cache RPC. The hardware decoder, the on-device replay thread, and the camera mock-ISP checks (a frame whose size is not the mock ISP size, and a separate frame object per camera output) run in firmware.

There is no GStreamer path. When libav is available it is used for video. Otherwise OpenCV decodes through its video reader and the color conversion is lossy.

A crashed process can leave a cache entry marked in use. Nothing reaps it. `clearReplayCache` skips entries that are in use.
