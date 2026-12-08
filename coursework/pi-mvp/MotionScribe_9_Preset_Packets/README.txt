MotionScribe — 9 preset stroke packets exported from motionscribe_integrated_ui.py

Actual generator: generate_preset(category, value, canvas=(752,130)) then write_preset_capture().
The nine selectable patterns are Happy, Angry, Thinking; ESE 5360, ESE 5190, MEAM 6200; UPenn, Yale, MIT.

Every *1000.c / *1000.csv / *1000.svg group contains exactly 1000 INTERPOLATED points,
independently segmented by stroke_id; these are not 1000 hardware touch samples.
All 9 output files were generated from the same existing UI preset code, with no redrawing or changed algorithms.

Individual .c files define drawing_points_1000 and drawing_stroke_count with the same global names.
Use only ONE individual .c at a time, or use the combined pair below to compile/link all nine.

  motionscribe_9_presets.h
  motionscribe_9_presets.c

The combined pair provides one array of 9 MotionScribePreset descriptors indexed 0..8.
Example integration:
    const MotionScribePreset *p = &ms_presets[0]; /* Happy */
    for (size_t i = 0; i < p->count; ++i) {
        const MotionScribePoint *pt = &p->points[i];
        /* Map pt->x and pt->y to a calibrated physical workspace;
           lift the pen before each new stroke_id (i > 0). */
    }

Canvas: 752 x 130 pixels corresponds to the UI drawing panel at 800 x 480.
Coordinates are UI/canvas pixels, NOT millimeters, joint angles, or PWM values.
Before executing on robot: validate workspace limits, calibrate coordinates,
plan safe pen-up movements, run IK, test servo power, and implement motion timing.

The files are static snapshots. Editing the UI's preset shape definitions later
will not automatically update these saved packets; regenerate them if the code changes.
