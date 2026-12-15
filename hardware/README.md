# Hardware and Mechanical Design

[Project home](../README.md) · [Engineering guide](../docs/engineering.md) · [Motion control](../software/motion-control/README.md)

The reference assembly uses a Raspberry Pi 4B, 7-inch touchscreen, NUCLEO-F411RE, Adeept ADA031 V4.0 arm, four PWM servos and a passive compliant pen holder. Haoyu Shi and Ray Lin designed the holder. Fangdong Yuan and Ray Lin led robot bring-up and integration. [Team contributions](../CONTRIBUTORS.md)

## Wiring

| Signal | Connection |
| --- | --- |
| I²C1 | Pi bus 1 to Nucleo D14/PB9 SDA and D15/PB8 SCL. Use 3.3 V pull-ups and a common logic ground. Seven-bit address is `0x42`. |
| S1 yaw | D9 · PC7 · TIM3_CH2 |
| S2 shoulder | D6 · PB10 · TIM2_CH3 |
| S3 elbow | D5 · PB4 · TIM3_CH1 |
| S4 wrist roll | D3 · PB3 · TIM2_CH2 |
| Physical control | Nucleo B1 · PC13 |
| Power | Use a separate servo supply and join its ground with the Pi and Nucleo. Check the installed servos' supply requirements. |

## Geometry, calibration and fabrication

- [V4 arm model](arm-model.md) and [linkage diagram](arm-geometry.svg) document the coordinate frame, dimensions and calibration reference. The runtime source is the [firmware calibration header](../software/motion-control/app/v4_calibration_config.h). Check the actual assembly, paper height and pen clearance during bring-up.
- [Pen-holder drawing](../coursework/assets/figures/figure-3-compliant-pen-mount.svg), [printing and assembly evidence](../coursework/pi-sprint2/) and [final assembly photo](evidence/prototype.jpg) show how the mechanism was built. The checked repository history contains no editable CAD or printable mesh for the fitted holder.
- [Touchscreen and drawing](../docs/assets/touch-to-ink.webp) · [Arm and holder](../docs/assets/arm-portrait.webp) · [Ink detail](evidence/paper-detail.jpg) · [Original team record](../coursework/MotionScribe_README_Final_Demo.md)
- The [course BOM](../coursework/Proposal.md#7-bill-of-materials-bom) records planned sourcing, including the proposed V5.0 kit. The final assembly used V4.0, as documented in the [final report](../coursework/MotionScribe_README_Final_Demo.md).
- See [bring-up and troubleshooting](../docs/engineering.md#hardware-and-bring-up) for commissioning and the safe first-Home sequence.
