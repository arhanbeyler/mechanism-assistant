"""
Drive train (drivetrain.py) in Fusion 360 (runs inside Fusion only): every stage is drawn by its own builder, side by
side along y in the order of the power path.  The shafts between the stages are not drawn: the stages stand next to
each other to be looked at, they are not placed as in a machine.
The builders place their parts around the root's origin and ground them, which Fusion allows only at the root level;
_Shifted lets them do so and moves every occurrence they create.
The add-in turns the stages together: their input joints are renamed "Stage k input", and the attribute
"train_factors" holds each input's speed relative to the first.
"""

import json

import adsk.core

from fusion_lib import fourbar

GAP = 40.0
INPUTS = ("Ground-Pinion", "Ground-Input", "Ground-Driver")


class _Shifted:
    """The root component or its occurrences, except that new occurrences are created moved by dy (mm)."""

    def __init__(self, target, dy):
        self._target, self._dy = target, dy

    def __getattr__(self, name):
        return getattr(self._target, name)

    def __iter__(self):
        return iter(self._target)

    @property
    def occurrences(self):
        return _Shifted(self._target.occurrences, self._dy)

    def _move(self, matrix):
        m, t = matrix.copy(), matrix.translation
        m.translation = adsk.core.Vector3D.create(t.x, t.y + fourbar.mm(self._dy), t.z)
        return m

    def addNewComponent(self, matrix):
        return self._target.addNewComponent(self._move(matrix))

    def addExistingComponent(self, comp, matrix):
        return self._target.addExistingComponent(comp, self._move(matrix))


def build(mech, root, design=None):
    y = 0.0
    for i, (part, size) in enumerate(zip(mech["parts"], mech["sizes"])):
        y += (size[1] / 2 if size else 60.0) if i else 0.0        # its width; a gearbox starts at its input shaft
        before = root.asBuiltJoints.count
        fourbar.builder(part["type"]).build(part, _Shifted(root, y), design)
        for k in range(before, root.asBuiltJoints.count):
            joint = root.asBuiltJoints.item(k)
            if joint.name.split(" (")[0] in INPUTS:
                joint.name = f"Stage {i + 1} input"
                break
        # the bodies' boxes: an occurrence's own box is still empty right after it was built
        y = max(b.boundingBox.maxPoint.y for o in root.occurrences for b in o.bRepBodies) * 10 + GAP
    design.attributes.add(fourbar.MARK_GROUP, "train_factors", json.dumps(mech["factors"]))
