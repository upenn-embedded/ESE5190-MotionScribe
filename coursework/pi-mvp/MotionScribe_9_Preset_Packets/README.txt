MotionScribe · MVP preset authoring record

These nine CSV and SVG pairs capture the Pi previews on a 752 × 130 pixel canvas.
Each CSV contains 1,000 interpolated points grouped by stroke_id. These are canvas
coordinates, not touch samples, joint commands or the final STM32 typography.

The original UI used generate_preset() and write_preset_capture(). For the final
paths see software/path-processing/Core/Src/preset_data.inc. The Pi sends IDs.
The redundant C exports remain in the tagged course snapshot at
https://github.com/upenn-embedded/ESE5190-MotionScribe/tree/v1.0.0/coursework/pi-mvp/MotionScribe_9_Preset_Packets
