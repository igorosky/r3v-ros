# Voxel stream

[Back to README](../README.md)

The voxelizer publishes the map on `voxel_stream.topic` (`/r3v/voxels`) as
[r3v_interfaces/msg/VoxelMapUpdate](../r3v_interfaces/msg/VoxelMapUpdate.msg), reliable and in
order (keep last `voxel_stream.depth`, volatile). Changes and the whole map go
on the same topic, so a renderer never has to line the two up.

A second stream on `voxel_stream.downsampled_topic` carries a coarser copy of
the map, see [Downsampled stream](#downsampled-stream), and a third one on
`voxel_stream.throttled_topic` the same coarse copy at a rate clients can
lower, see [Throttled stream](#throttled-stream). A fourth one on
`voxel_stream.recording_topic` carries the full resolution map for the
recorder, see [Recording stream](#recording-stream). All work the same way.

## Messages

Every message carries:

- the voxelizer's `session` (random per start, below 2^53 so that
  JavaScript numbers, e.g. through rosbridge, hold it exactly and can send it
  back),
- a `sequence` growing by one per message,
- the voxel `resolution`,
- the fixed frame in `header.frame_id`. Renderers ignore a stream in a frame
  other than their `fixed_frame`.

There are two kinds:

| Kind | Content | When |
|---|---|---|
| `DELTA` | The 4x4x2 voxel blocks (r3v-voxelizer `PointI`, 16 bytes) changed since the previous message. Every block carries its whole occupancy mask. | At most `voxel_stream.rate` messages a second |
| `FULL` | The whole map as 64x64x64 voxel groups (r3v-voxelizer `VoxelGroup`, 32784 bytes), as `get_all_points_compressed` returns them and the tesselator's `replace_input_geometry` takes them. Replaces whatever a renderer holds. | After the map was cleared (also by a change of the resolution, a threshold or `max_value`: an empty map at the new resolution), when the stream gets a subscriber while it had none, and when a renderer asks for one |

`data` is little endian and compressed as the message's `compression` field
says. The voxelizer sets it from `voxel_stream.compression` (zstd at level
`voxel_stream.compression_level` by default; none within the combined launch
file), and on the downsampled stream from `voxel_stream.downsampled_compression`
and `voxel_stream.downsampled_compression_level`, which default to the two
before (the combined launch file sets zstd, whoever follows the downsampled
stream is usually elsewhere, e.g. a browser). Zero runs make up most of a FULL message, so it compresses to about the
size of its occupied pages.

After `voxel_stream.heartbeat_period` without a message an empty DELTA goes
out, so renderers notice a voxelizer restart and always have a sequence to
ask from. Without subscribers nothing is published.

## Synchronization

A renderer follows the messages of one session in a row, from some sequence
`since` on (the first message it got, or the first after a gap or a new
session):

1. Until a FULL message comes, it drops deltas and asks for one on
   `voxel_stream.request_topic` with a
   [r3v_interfaces/msg/FullSyncRequest](../r3v_interfaces/msg/FullSyncRequest.msg) (`session`,
   `since`). It asks again every `voxel_stream.sync_retry` seconds.
2. The voxelizer sends a FULL message, unless it already sent one at or after
   `since`. That one is on its way, in order, so renderers asking together get
   a single FULL message.
3. After the FULL message the renderer applies every DELTA in order.
4. A lost message shows up as a gap in the sequence and starts this over.

Rules for subscribers:

- A voxel stream subscriber has to be reliable.
- A stream topic takes one voxelizer. Renderers take every other session for
  a restart and would synchronize again and again between two.

## Downsampled stream

The voxelizer also publishes the map downsampled (r3v-voxelizer's
[downsampling](https://github.com/igorosky/r3v-voxelizer/blob/master/docs/parameters.md#downsampling))
on `voxel_stream.downsampled_topic` (`/r3v/voxels_downsampled`). One
downsampled voxel stands for a cube of `downsampling.voxel_size`^3 voxels and
is there while at least `downsampling.threshold` of them are.

- Same messages and synchronization as above, with its own `sequence` and
  request topic (`~/downsampled/request_full_sync`). Both streams share the
  session.
- Coordinates are in downsampled voxels and `resolution` is the edge of a
  downsampled voxel (`voxelizer.resolution * downsampling.voxel_size`), so a
  renderer draws it like any map.
- DELTA blocks come from `get_downsampled`, FULL groups from
  `get_all_downsampled`.
- The voxelizer only does the downsampling work while the stream has
  subscribers.
- A change of the downsampling settings sends a FULL message on this stream
  only. Disabled, it carries an empty map.

A client can follow either stream or both.

## Throttled stream

`voxel_stream.throttled_topic` (`/r3v/voxels_downsampled_throttled`) carries
the downsampled map again, for clients on a slow link (the web app's Rover
Visualization Lite follows it). One throttle, shared by every client, sets how
often its blocks go out:

- Off (`throttle.enabled: false`), it carries the same messages as the
  downsampled stream, tick by tick.
- On (the default), a DELTA with blocks goes out at most `throttle.rate`
  times a second (default 1 Hz, rounded to the ticks of `voxel_stream.rate`,
  which also caps it). The blocks changed meanwhile wait and go out together;
  a block changed several times goes once, with its last mask. FULL messages
  are never held back: a client asking for the map gets it at the next tick.
  Heartbeats keep their period, so a client that just subscribed learns a
  sequence to ask from within `voxel_stream.heartbeat_period`; while blocks
  wait, one goes out only when the throttle period is longer than that (below
  1 Hz by default), otherwise the DELTA with the blocks comes first.

Same messages and synchronization as above, with its own `sequence` and
request topic (`~/throttled/request_full_sync`), the session of the other two,
and the downsampled stream's compression. Every reset of the downsampled
stream (clear, voxelizer or downsampling settings) resets it too. The
downsampled state is worked out while either downsampled stream has
subscribers.

`~/throttle/set_enabled` (`std_msgs/Bool`) and `~/throttle/set_rate`
(`std_msgs/Float64`, Hz, positive) change the throttle at runtime, the latched
`~/throttle/get_enabled` and `~/throttle/get_rate` hold the current one. The
parameters give it at startup; changes are not kept over a restart.

## Recording stream

`voxel_stream.recording_topic` (`/r3v/voxels_recording`) carries the full
resolution map for the rover's recorder, which saves it so that the Rover Data
Explorer can replay the 3D map. An empty `voxel_stream.recording_topic` turns
the stream off: no publisher, no request topic. It must differ from the other
stream topics.

- The same blocks, FULL groups and `resolution` as `voxel_stream.topic`
  (`voxelizer.resolution`, 0.02 m on the rover), a FULL message holds the whole
  map.
- Always zstd, at `voxel_stream.recording_compression_level` (default 3),
  whatever `voxel_stream.compression` says (the combined launch file sets
  `none` there).
- Its own `sequence`, starting at 0 and growing by one per message of this
  stream, the `session` of the other streams. Same synchronization as above,
  request topic `~/recording/request_full_sync`
  (`/r3v_voxelizer/recording/request_full_sync`).
- Published only while it has subscribers, like the downsampled stream. The
  first subscriber gets a FULL message unasked, never a stale DELTA.
- A clear, a change of the resolution, a threshold or `max_value` sends a FULL
  message, as on the full stream, so a recording follows a change of the
  resolution in the middle of a session by the `resolution` of its FULL
  messages.
- A DELTA with blocks goes out at most `voxel_stream.recording_rate` times a
  second (default 5 Hz, rounded to the ticks of `voxel_stream.rate`, which also
  caps it), as on the throttled stream while it is on: the blocks changed
  meanwhile go out together and a block changed several times goes once, with
  its last mask. FULL messages are never held back, heartbeats keep their
  period (while blocks wait, one goes out only when `1 / recording_rate` is
  longer than `voxel_stream.heartbeat_period`).

It differs from the throttled stream in the map it carries (full resolution,
not the downsampled one), in being always zstd, in its own rate, which no
runtime topic changes (`voxel_stream.recording_rate` is fixed at start), and
in being worked out from the voxel map alone: the downsampled state is not
needed for it.
