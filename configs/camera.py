"""Overview camera used by both OpenGL renderers."""

from math import atan, degrees, isfinite

RGB_SIZE = (256, 256)  # Width, height
RGB_SHAPE = (RGB_SIZE[1], RGB_SIZE[0], 3)
PREVIEW_SIZE = (768, 768)
SAPIEN_VIEWER_SIZE = (960, 720)  # Native viewer has a separate UI
MS_RGB_SCALE = 3  # OpenGL supersampling before RGB downsampling
MS_NEAR_M, MS_FAR_M = .1, 10.1
MJ_NEAR, MJ_FAR = .01, 50.  # MuJoCo uses fractions of model extent
MJ_SKYBOX_SIZE = (256, 256)  # Texture only, independent of sensor resolution

SINGLE_EYE_M = (.61, -1.22, .78)
SINGLE_TARGET_M = (-.235, 0., .29)
SINGLE_FOCAL_NDC = 3.08
DUAL_EYE_M = (1.68, .23, 1.43)
DUAL_TARGET_M = (0., 0., .26)
DUAL_FOCAL_NDC = 2.04
UP = (0, 0, 1)

if any(type(n) is not int or n < 1
       for n in (*RGB_SIZE, *PREVIEW_SIZE, *SAPIEN_VIEWER_SIZE, MS_RGB_SCALE)):
    raise ValueError("Camera dimensions and supersampling must be positive integers")
if not (0 < MS_NEAR_M < MS_FAR_M and 0 < MJ_NEAR < MJ_FAR):
    raise ValueError("Invalid camera clipping planes")


def render_size(viewer: bool, rgb: bool, scale: int = 1) -> tuple[int, int]:
    """Use the recording aspect ratio when a frame serves both outputs."""
    if viewer and not rgb:
        return PREVIEW_SIZE
    w, h = RGB_SIZE
    if viewer:
        factor = max(scale, min(PREVIEW_SIZE[0] / w, PREVIEW_SIZE[1] / h))
        return round(w * factor), round(h * factor)
    return w * scale, h * scale


def overview(arms: int) -> dict:
    dual = arms == 2
    focal = DUAL_FOCAL_NDC if dual else SINGLE_FOCAL_NDC
    eye = DUAL_EYE_M if dual else SINGLE_EYE_M
    target = DUAL_TARGET_M if dual else SINGLE_TARGET_M
    if (not isfinite(focal) or focal <= 0 or any(
            len(v) != 3 or not all(map(isfinite, v)) for v in (eye, target, UP))):
        raise ValueError("Invalid overview camera parameters")
    direction = tuple(a - b for a, b in zip(target, eye))
    if all(direction[i] * UP[i-1] == direction[i-1] * UP[i] for i in range(3)):
        raise ValueError("Camera direction and up must span a plane")
    return {
        "eye_m": list(eye),
        "look_at_m": list(target),
        "up": list(UP),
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
