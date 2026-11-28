# D03 hatch release with the two internal guides removed

[Watch the repeat from the workcell and hand cameras](media/D03-no-guides-repeat.mp4) · [Watch what the G1 head camera saw](physical-record/policy-head.mp4)

The hatch reached the top opening, briefly touched the shelf, then fell as the G1 released it. This independent repeat starts after pickup and the walk to the receiver, with the part already held in the right hand. The D03 shelf surface was 1.181 m high. Both inner guide rails were removed. The shipping and operator KPI totals exclude this checkpoint experiment.

| Time in this recording | Observed event |
|---|---|
| 0.00 s | Restored the original, opposed right-hand grip. The rack did not yet touch the hatch. |
| 9.30 s | The hand began opening. The hatch was 21.8 mm from the target and 10.6° off. Two fingers still touched it. There was no shelf contact. |
| 9.32 s | The hatch touched the shelf and came within 19.85 mm of its target. |
| 9.54 s | The shelf lost contact while the thumb and middle finger touched the hatch again. |
| 10.70 s | The hatch hit the floor. The controller later asked for help. |

The [earlier continuation](../checkpoint-hatch-no-guides.json) began from the same checkpoint and successfully seated the hatch at 12.01 mm and 9.02°. It already had receiver contact as opening began. These two tests show that removing the guides permits a successful insertion at this height, while release from the bare shelf remains unreliable. The recorded film shows the later **failed repeat**.

The two continuations share the same generalized positions, velocities, motor state and 1,420 preceding sensor/control ticks. The maximum difference in those preceding motor commands is zero. The saved checkpoint omits the solver's internal warm-start cache. The recording covers 16.72 seconds at 25 fps with 418 frames per angle. Seven synchronized Blender angles and 191 fresh head-camera exposures were retained along with the full joint trajectory and commands.

The [physical result](repeat-score.json), [contact history](release-support.json) and [recording verification](recording-receipt.json) include the input identities and time references. The camera images and films are stored locally under `media` and `physical-record`, both excluded from Git.
