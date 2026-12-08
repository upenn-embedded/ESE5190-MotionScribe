#ifndef MOTIONSCRIBE_WIRE_TASK_DATA_H
#define MOTIONSCRIBE_WIRE_TASK_DATA_H

// Foreground caller must hold the IRQ mask. Discard input and preview metadata.
void wire_discard_task_data(void);

#endif
