# Commanding Motion

## Setting Joints

Each joint within an ARTUS product may be commanded with a target angular position, angular velocity, and effort.

This is achieved by writing a nested dictionary and calling the `set_joint_targets()` method.

For example, to move the pinky of an ARTUS Lite into its closed state, this may look like:

```python
from artusapi import ArtusAPI

lite = ArtusAPI(...)

pinky_dict = {"pinky_d2": {"index": 15, "target_angle": 90}}

lite.set_joint_targets(pinky_dict)
```

As seen in the example above, every joint is keyed by its **name**, with sub-keys for the **joint index** and the desired **angular position**, **angular velocity**, and **effort**.

This structure makes it possible to set joints directly via JSON files, as shown in the [excerpt from `/data/hand_posess/grasp_example.json`](/data/hand_poses/grasp_example.json) below.

```json
{
  "thumb_spread":
  {
  "index": 0,
    "target_angle": -25,
    "target_velocity": 50,
    "target_force": 40,
  },
  "thumb_flex":
  {
    "index": 1,
    "target_angle": 40,
    "target_velocity": 50,
    "target_force": 40,
  },
  "thumb_d2":
  {
    "index": 2,
    "target_angle": 40,
    "target_velocity": 40,
    "target_force": 40,
  },
  "thumb_d1":
  {
    "index": 3,
    "target_angle": 40,
    "target_velocity": 40,
    "target_force": 40,
  },
  ...
}
```

In the JSON snippet above, `target_velocity` and `target_force` parameters are also specified.
These fields are optional: when left empty, **the joint prioritizes the most recently commanded `target_velocity` and effort** parameters.
Otherwise, on boot, all ARTUS products will fallback to their default velocity/effort values, which can be found in their software-level definition in the [`/robot` directory](/artusapi/robot/).

> [!NOTE]
> Joint dictionaries accept **`target_effort`** or the legacy **`target_force`**. The naming convention is changing to `target_effort`; `target_force` remains accepted for compatibility. If both keys are present, `target_effort` is used.

Joint indices and key names depend on the relevant ARTUS product model.
Please refer to the relevant [product-specific documentation](https://github.com/Sarcomere-Dynamics/.github/blob/main/docs/hardware/quickstart.md) to locate your required joint map.

| Parameter         | Description                                                                                                                                                                                                                                                                                                                 |       Units        |
| ----------------- | --------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------- | :----------------: |
| `index`           | The joint's index within the joint map corresponding to the `robot_type` of the **ArtusAPI** object.                                                                                                                                                                                                                        |         -          |
| `target_angle`    | An integer value representing the desired angular position setpoint. **A more positive value corresponds to a more closed, while a more negative value represents a more open position**                                                                                                                                    |      Degrees       |
| `target_velocity` | An integer value representing the desired angular velocity setpoint. When in **position control mode**, the velocity setpoint is treated as an **absolute value**. When in **velocity control mode**, a positive value corresponds to a **closing motion**, while a negative value represents an **opening motion**         | Degrees per second |
| `target_effort` / `target_force` | A float value representing the desired effort setpoint from the joint. Prefer `target_effort`; `target_force` is the legacy alias. When in **position OR velocity control mode**, the effort setpoint is treated as an **absolute value**. When in **torque control mode**, a positive value corresponds to a **closing motion**, while a negative value represents an **opening motion**. On fingered systems using the ARTUS BLDC protocol (Talos, Dex) this is joint torque. On ARTUS Scorpion it is force at the jaws. On ARTUS Lite it is joint force. | Nm (Talos, Dex); N (Scorpion, Lite) |

## Next steps: Retrieving Feedback

[The following document describes the next steps to retrieve feedback from an ARTUS product.](/docs/guide/feedback.md)
