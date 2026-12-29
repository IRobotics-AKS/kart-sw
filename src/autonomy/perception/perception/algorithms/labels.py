"""Per-pixel class ids shared by every perception algorithm.

These are the ids the simulator writes and the segmentation model was trained on
(`simulation/src/sim/cameras.py`): 0 off-track, 1 track, 2 object, and 255 for
pixels that are not scored, which in practice means the kart's own body.

ROS-free, like everything else under `algorithms/`.
"""

OFF_TRACK = 0
TRACK = 1
OBJECT = 2
IGNORE = 255

#: The classes the network predicts, in output-channel order.
CLASSES = ("off_track", "track", "object")
