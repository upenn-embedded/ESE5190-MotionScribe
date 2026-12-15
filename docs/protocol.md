# MotionScribe I²C contract

[Project home](../README.md) · [Engineering guide](engineering.md) · [Pi interface](../software/user-interface/README.md)

Use I²C bus 1 and seven-bit address `0x42`. The Pi writes one 64-byte request and reads one 64-byte response. The authoritative implementations are [Ray command declarations](../software/path-processing/Core/Inc/i2c_protocol.h), [Ray frame parser](../software/path-processing/Core/Src/i2c_protocol.c), [Motion-control task adapter](../software/motion-control/protocol/wire_task_data.c), and [Pi transport](../software/user-interface/motionscribe_point_transport.py). ARM and Host both use the same checked-in path-processing sources.

## Packet layout

| Bytes | Field |
| --- | --- |
| 0–1 | Version `1`, command ID |
| 2–3 | Sequence, little-endian uint16 |
| 4–5 | Offset, little-endian uint16, counting records for chunk and trace commands |
| 6–7 | Payload length 0–54, then status. Requests set status to zero. |
| 8–61 | Payload and padding |
| 62–63 | Little-endian CRC-16/CCITT-FALSE over bytes 0–61 |

## Commands

| IDs | Use |
| --- | --- |
| 1, 2, 3 | PING, GET_VERSION, GET_STATUS |
| 4, 5, 6 | START_HANDWRITING, WRITE_CHUNK, COMMIT_HANDWRITING |
| 7 | SELECT_FLASH with one byte of preset ID |
| 8, 9, 10 | GET_RESULT_INFO, READ_ORIGINAL, READ_PREIK |
| 11, 12 | ACK_RESULT, CANCEL |

Send PING to establish sequence. A handwriting START carries a little-endian uint16 point count (1–384). Each uploaded record is signed little-endian int16 X, int16 Y, and uint8 stroke ID. At most 64 strokes fit ([STROKE_LIMIT](../software/path-processing/Core/Inc/motion.h)). Start at ID 0, keep the same ID within a stroke and increment by one at boundaries, including across chunks. A chunk carries at most ten points. The Pi validates the entire job before opening the bus. An incomplete upload expires after 5,000 ms without a successful START or chunk. The record limit does not guarantee that the planned path fits 5,000 frames. WRITE_CHUNK advances by records received. COMMIT requires the declared and received counts to match. The request cache returns the last response for an exact retry without applying the command twice. CANCEL on the wire cancels receipt. Use B1 to cancel active motion and request on-demand return.

## Presets

Preset IDs are HAPPY 1, ANGRY 2, THINKING 3, ESE 5360 (NANO) 4, ESE 5190 (HARDWARE) 5, MEAM 6200 (ROBOT) 7, UPENN 8, YALE 9 and MIT 10. ID 6 is unused. The Pi generates its preview locally from the authored shapes. Firmware draws from the [checked-in preset library](../software/path-processing/Core/Src/preset_data.inc), which contains the final typography for MIT, UPENN, YALE, ESE 5190, ESE 5360 and MEAM 6200. Firmware point coordinates are packed in 1/64 pixel and mapped with the same physical scale used for handwriting.

## Task status and recovery

GET_STATUS returns task state, motion status, done, received uint16 and frames uint32. The production task states are IDLE (0), RECEIVING (1), PLANNING (2), EXECUTING (3, protocol value reserved by this build), COMPLETED (4) and ERROR (5). COMPLETED reports planner publication. Replay may still own the job. The Pi reads terminal results and sends ACK_RESULT. Error recovery uses a new PING after the error has been reported. The next job can start when both the protocol and the replay buffer are available. Capture code 6 is specific to the independent fixture.

If replay still owns the buffer, another submission can return MOTION_BUSY (12) even after ACK. Wait for the physical return before starting again. A failed read after COMMIT or SELECT is ambiguous. Stop, inspect the task log and recheck the controller state before taking any action. A lost ACK request can leave a published result pending. PING only clears a reported error, so a pending COMPLETED result needs an explicit ACK after inspection. The production client never retries automatically. [Host reproducer and evidence](verification.md)
