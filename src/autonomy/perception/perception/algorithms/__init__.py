"""Pure perception algorithms: segmentation, track boundaries and obstacles.

No ROS, simulation, or driver imports. Label ids match the simulator and the
trained model: OFF_TRACK, TRACK, OBJECT, and IGNORE for the kart body.

PyTorch is optional at import time: `boundaries`, `obstacles`, `labels`, and
the self-mask helpers work with NumPy alone. Calling `UNet`, `Segmenter`, or
`select_device` without PyTorch installed raises `ImportError`.
"""

from perception.algorithms.boundaries import (BoundaryObservation, CameraModel,
                                              extract_boundary_pixels, extract_boundary_points,
                                              optical_rotation, project_to_ground)
from perception.algorithms.labels import CLASSES, IGNORE, OBJECT, OFF_TRACK, TRACK
from perception.algorithms.obstacles import (ObstacleObservation, connected_components,
                                             extract_obstacles)
from perception.algorithms.segmenter import (HAS_TORCH, MODEL_SIZE, Segmenter, UNet,
                                             build_self_mask_from_labels, load_self_mask,
                                             save_self_mask, select_device)

__all__ = [
    "BoundaryObservation",
    "CLASSES",
    "CameraModel",
    "HAS_TORCH",
    "IGNORE",
    "MODEL_SIZE",
    "OBJECT",
    "OFF_TRACK",
    "ObstacleObservation",
    "Segmenter",
    "TRACK",
    "UNet",
    "build_self_mask_from_labels",
    "connected_components",
    "extract_boundary_pixels",
    "extract_boundary_points",
    "extract_obstacles",
    "load_self_mask",
    "optical_rotation",
    "project_to_ground",
    "save_self_mask",
    "select_device",
]
