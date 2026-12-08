#ifndef MOTIONSCRIBE_HOST_IRQ_STUB_H
#define MOTIONSCRIBE_HOST_IRQ_STUB_H

#define __DMB() ((void)0)
#define __disable_irq() ((void)0)
#define __get_PRIMASK() 0U
#define __set_PRIMASK(mask) ((void)(mask))

#endif
