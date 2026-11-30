<img src="assets/icon-256.png" width="128" height="128" alt="">

# TeslaCam viewer

Plays TeslaCam clips with all cameras in sync and draws the telemetry the car stores in them: speed, gear, blinkers,
accelerator and brake, steering wheel angle, Autopilot state, g-force, heading and the route driven.

Open it at **https://teslacam.martinstockzell.se/** and drop a folder from SavedClips or SentryClips onto the page, or the
whole TeslaCam folder and pick an event from the list. It works offline as well: download `index.html` and open it.

Nothing gets uploaded. The page is a single HTML file without dependencies, it reads the clips through the browser's file
APIs, and its Content-Security-Policy does not allow it to make any network requests at all.

## Which clips have telemetry

Tesla writes the data into the video as SEI messages since firmware 2025.44.25, on HW3 and newer. It is only recorded while
driving, so Sentry clips from a parked car usually have none. Those still play, just with an empty dashboard.

## Getting the clips off the car

[teslausb-lite](https://github.com/mews-se/teslausb-lite) turns a Raspberry Pi into the car's USB drives and uploads Sentry and
dashcam clips with rclone once the car is home. The clips arrive unchanged, telemetry included, so an uploaded event folder can be
dropped straight onto this page.

## How it reads the data

Every video frame carries a user data SEI message with a small protobuf record. The page walks the MP4 sample tables, takes
the SEI out of each frame of the front camera and matches it to playback by the frame's timestamp. Field numbers follow the
schema Tesla published in [teslamotors/dashcam](https://github.com/teslamotors/dashcam); the parser here is written from scratch.

A few things the schema doesn't say, checked against real drives: a positive steering wheel angle means turning right, the
accelerometer's x axis points to the right and its y axis backwards, and the accelerator pedal position is in percent.

## Keys

Space plays and pauses, ← and → jump 5 seconds (30 with Shift), comma and period step one frame and Esc leaves an enlarged
camera. Click a camera to enlarge it, click the speed to switch between km/h and mph.

## Test clips

`tools/make-test-clips.py` builds two synthetic events with ffmpeg (libx264), one SavedClips event with six cameras and
telemetry in every frame and one Sentry event without, so the page can be worked on without your own footage:

```
python3 tools/make-test-clips.py /tmp/teslacam
```

## License

MIT. Not affiliated with Tesla, Inc.
