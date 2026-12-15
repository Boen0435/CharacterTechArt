# Maya Rigging Tools

Python scripts for joint-based muscle deformation, twist joints, and scapula helper joints in Autodesk Maya.

## Code overview

| File | Purpose |
| --- | --- |
| `jointBasedMuscle/muscle_bone_demo.py` | `MuscleJointGroup`: muscle joint creation, editable attachment placement, mirroring, and driven-key stretch/compression behavior. |
| `jointBasedMuscle/rollBone.py` | Twist, counter-twist, and non-flip twist setup utilities. |
| `jointBasedMuscle/rollBoneDemo.py` | Additional twist and counter-twist demonstration implementations. |
| `jointBasedMuscle/helper_bone.py` | Scapula helper joint creation for a biped with specific joint naming conventions. |

## Requirements

- Autodesk Maya with Python 3, `maya.cmds`, and Maya Python API 2.0.
- These scripts run inside Maya, not a standalone Python interpreter or PyCharm alone.
- No character meshes, Maya scenes, or skin weights are included.

## Quick start: muscle joint demo

Download or clone this repository. In Maya's Python Script Editor, replace the example path with your local repository folder:

```python
import sys
sys.path.insert(0, r"C:/path/to/maya-rigging-tools")

from jointBasedMuscle.muscle_bone_demo import MuscleJointGroup

muscle = MuscleJointGroup(
    muscleName="DemoMuscle",
    muscleLength=5.0,
    compressionFactor=0.5,
    stretchFactor=1.5,
)
```

The constructor creates a joint group and enters locator-based edit mode. Position its locators, then finalize with:

```python
muscle.update()
```

Use a test scene when exploring the scripts: they create and modify joints, constraints, and animation nodes.

## Scene-specific setup

`addScapulaJointsToBiped()` expects existing neck, back, and clavicle joints, including `JONeck1`, `JOBack3`, and `JOLeftClavicle1` or `JORightClavicle1`, plus three placement objects. Review those prerequisites before calling it.

Twist functions require existing joint chains and suitable axis arguments. See the function definitions for parameters.

## Validation

The source files pass Python syntax parsing. Maya runtime behavior has not been verified as part of preparing this repository.

## References

The muscle script describes inspiration from techniques used in *God of War: Ragnarök*. Its existing comments and docstrings are preserved. This README does not establish code authorship or add a license.
