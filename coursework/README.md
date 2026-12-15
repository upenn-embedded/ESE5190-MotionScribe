# Course archive

[Project home](../README.md) · [Engineering guide](../docs/engineering.md)

MotionScribe was built for ESE 5190 Smart Devices at the University of Pennsylvania in Fall 2026. The proposal records planned requirements. The reports preserve what the team tested and observed at each stage. Find current build instructions and verification in the engineering guide.

| Stage | Submitted material and evidence |
| --- | --- |
| Proposal | [Proposal, requirements and BOM](Proposal.md) |
| Sprint 1 | [Markdown](Sprint1_Final.md) · [PDF](../docs/documents/Sprint1_Final.pdf) |
| Sprint 2 | [Markdown](Sprint2_Final.md) · [PDF](../docs/documents/Sprint2_Final.pdf) · [Pi/UI and print evidence](pi-sprint2/) |
| MVP | [Markdown](MotionScribe_README_MVP_Final.md) · [PDF](../docs/documents/MotionScribe_README_MVP_Final.pdf) · [STM32 pre-IK captures](MVP_Demo/) · [Pi prototype evidence and preset authoring records](pi-mvp/) |
| Final demo | [Final report and requirement validation](MotionScribe_README_Final_Demo.md) · [PDF](../docs/documents/MotionScribe_Final_Demo.pdf) · [Demo video](https://drive.google.com/file/d/1pr331Fegfl4WxxYpgO53VG3bhnjaFLOQ/view) |
| Early motion | [Simulation source and recorded outputs](early-motion-simulation/) from the early model, retained with its provenance |

The four original PDFs live in [the Pages document directory](../docs/documents/). The Sprint 2 Markdown navigation is repaired. Its technical text and the submitted PDF are unchanged. The [early model](early-motion-simulation/) uses hypothetical 100 mm links. Its script writes to the saved results directory, so use the [current host tests](../docs/engineering.md#host-tests) for V4 validation.

[Tagged archive](https://github.com/upenn-embedded/ESE5190-MotionScribe/tree/v1.0.0/coursework) includes proposal drafts, the working Sprint 2 note, older touchscreen exporters, bench scripts, generated preset C arrays and an unrelated circle configuration. The retained task monitor is a historical diagnostic for an existing transaction. Use the [current Pi launcher](../software/user-interface/README.md) for the product.

The [former repository index](https://github.com/upenn-embedded/ESE5190-MotionScribe/blob/bd889d74aa998811b6b969a7b0febaa90857edc9/README.md) preserves the original submission timeline. Superseded bench firmware, standby UI prototypes and duplicate proposal assets remain available in that Git history. For production commands and current test evidence, use the [engineering guide](../docs/engineering.md).
