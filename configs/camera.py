"""Overview camera used by both OpenGL renderers."""

from math import atan, degrees

RGB_SIZE = (256, 256)  # Width, height
RGB_SHAPE = (RGB_SIZE[1], RGB_SIZE[0], 3)


def overview(arms: int) -> dict:
    dual = arms == 2
    focal = 2.04 if dual else 3.08
    return {
        "eye_m": [1.68, .23, 1.43] if dual else [.61, -1.22, .78],
        "look_at_m": [0., 0., .26] if dual else [-.235, 0., .29],
        "up": [0, 0, 1],
        "vertical_fov_deg": degrees(2 * atan(1 / focal)),
        "focal_ndc": focal,
    }


def recording_camera(arms: int, renderer: str, recorded: bool) -> dict:
    """Describe the recorded frame independently of the preview window size."""
    camera = dict(width=RGB_SIZE[0], height=RGB_SIZE[1], format="RGB8", recorded=recorded,
                  camera="overview", renderer=renderer)
    if renderer == "opengl":
        camera.update(overview(arms))
    return camera
