"""OpenGL preview of live ManiSkill poses using the packaged Panda URDF meshes."""

import xml.etree.ElementTree as ET
from pathlib import Path

import cv2
import moderngl as gl
import numpy as np
import trimesh

VERTEX = """
#version 330
uniform mat4 camera, model;
in vec3 position, normal;
out vec3 world, n;
void main() {
    vec4 p = model * vec4(position, 1.);
    world = p.xyz;
    n = mat3(model) * normal;
    gl_Position = camera * p;
}
"""

FRAGMENT = """
#version 330
uniform vec3 color, eye;
uniform mat4 light;
uniform sampler2DShadow shadow;
uniform int kind;
in vec3 world, n;
out vec4 pixel;
void main() {
    vec3 N = normalize(n);
    vec3 L = normalize(vec3(.65, -.55, 1.5));
    vec3 V = normalize(eye - world);
    vec3 p = (light * vec4(world, 1.)).xyz * .5 + .5;
    float lit = 0.;
    for (int x=-1; x<=1; ++x)
        for (int y=-1; y<=1; ++y)
            lit += texture(shadow, vec3(p.xy + vec2(x,y)/1024., p.z-.0017))/9.;
    vec3 base = color;
    if (kind == 1) {
        vec2 xy = world.xy * 10.;
        vec2 grid = abs(fract(xy-.5)-.5) / fwidth(xy);
        base *= .89 + .11 * smoothstep(0., 1., min(grid.x, grid.y));
    }
    float diffuse = .43 + .13*N.z + .55*lit*max(dot(N,L), 0.);
    float spec = .18*lit*pow(max(dot(normalize(L+V),N), 0.), 45.);
    vec3 rgb = base * diffuse + spec;
    if (kind == 2) {
        float rim = pow(1.-abs(dot(N,V)), 2.);
        pixel = vec4(color, .18 + .8*rim);
    } else {
        pixel = vec4(rgb, 1.);
    }
}
"""


def camera_matrix(eye, target, projection):
    forward = np.subtract(target, eye)
    forward /= np.linalg.norm(forward)
    right = np.cross(forward, [0, 0, 1])
    right /= np.linalg.norm(right)
    view = np.eye(4)
    view[:3, :3] = [right, np.cross(right, forward), -forward]
    view[:3, 3] = -view[:3, :3] @ eye
    return projection @ view


def panda_parts(agent):
    links = {link.name: link for link in agent.robot.get_links()}
    urdf = Path(agent.urdf_path)
    for link in ET.parse(urdf).iter("link"):
        for visual in link.findall("visual"):
            path = urdf.parent / visual.find("geometry/mesh").get("filename")
            local = np.eye(4)
            if (origin := visual.find("origin")) is not None:
                local = trimesh.transformations.euler_matrix(*map(float, origin.get("rpy").split()))
                local[:3, 3] = np.fromstring(origin.get("xyz"), sep=" ")
            for mesh in trimesh.load_scene(path, process=False).dump():
                mesh.apply_transform(local)
                material = getattr(mesh.visual, "material", None)
                color = material.main_color[:3] / 255. if material is not None else (.22, .26, .30)
                yield links[link.get("name")], mesh, color


class Preview:
    def __init__(self, task, viewer):
        robots = getattr(task.agent, "agents", [task.agent])
        dual = len(robots) == 2
        self.window = "ManiSkill 3   |   " + ("TwoRobotPickCube-v1" if dual else "Franka Panda")
        self.visible = viewer
        self.presented = 0
        self.size = (768, 768)
        self.ctx = ctx = gl.create_standalone_context(require=330)
        print("OpenGL:", ctx.info["GL_RENDERER"], ctx.info["GL_VERSION"])
        ctx.enable(gl.DEPTH_TEST | gl.BLEND)
        self.program = ctx.program(vertex_shader=VERTEX, fragment_shader=FRAGMENT)
        self.depth = ctx.program(vertex_shader=VERTEX, fragment_shader="#version 330\nvoid main(){}")
        self.frame = ctx.simple_framebuffer(self.size)
        texture = ctx.depth_texture((1024, 1024))
        texture.repeat_x = texture.repeat_y = False
        texture.use(0)
        self.shadows = ctx.framebuffer(depth_attachment=texture)
        center = np.array([0., 0., .26] if dual else [-.235, 0., .29])
        eye = np.array([1.68, .23, 1.43] if dual else [.61, -1.22, .78])
        # Square perspective camera and an orthographic shadow map.
        focal = 2.04 if dual else 3.08
        projection = np.array([[focal, 0, 0, 0], [0, focal, 0, 0],
                               [0, 0, -1.02, -.202], [0, 0, -1, 0]])
        camera = camera_matrix(eye, center, projection)
        light = camera_matrix(center + [.65, -.55, 1.5], center,
                              np.diag([1., 1., -.5, 1.]))
        light[2, 3] -= 1.
        self.program["eye"].value = tuple(eye)
        for program, key, matrix in ((self.program, "camera", camera),
                                     (self.program, "light", light), (self.depth, "camera", light)):
            program[key].write(matrix.T.astype("f4").tobytes())

        self.parts = []
        table = trimesh.creation.box([1.21, 2.42, .05] if dual else [2.4, 1.7, .05])
        table.unmerge_vertices()
        self.add(None, table.apply_translation([-.12 if dual else -.2, 0, -.025]), (.54, .62, .68), 1)
        for arm in robots:
            for part in panda_parts(arm):
                self.add(*part)
        cube = trimesh.creation.box([2 * task.cube_half_size] * 3)
        cube.unmerge_vertices()
        self.add(task.cube, cube, (.96, .13, .08))
        self.add(task.goal_site, trimesh.creation.icosphere(radius=task.goal_thresh), (.08, 1., .48), 2)

    def add(self, obj, mesh, color, kind=0):
        data = np.column_stack((mesh.vertices, mesh.vertex_normals)).astype("f4")
        vertices = self.ctx.buffer(data.tobytes())
        indices = self.ctx.buffer(mesh.faces.astype("u4").tobytes())
        shaded = self.ctx.vertex_array(self.program, [(vertices, "3f 3f", "position", "normal")], indices)
        depth = self.ctx.vertex_array(self.depth, [(vertices, "3f 12x", "position")], indices)
        self.parts.append((obj, tuple(color), kind, shaded, depth))

    def render(self, capture, step, info, total_steps, phase=None):
        models = [(obj.pose.sp.to_transformation_matrix() if obj is not None else np.eye(4))
                  .T.astype("f4").tobytes() for obj, *_ in self.parts]
        self.shadows.use()
        self.shadows.clear(depth=1.)
        for matrix, (_, _, kind, _, depth) in zip(models, self.parts):
            if kind == 0:
                self.depth["model"].write(matrix)
                depth.render()
        self.frame.use()
        self.frame.clear(.18, .24, .30)
        for matrix, (_, color, kind, shaded, _) in zip(models, self.parts):
            self.program["model"].write(matrix)
            self.program["color"].value = color
            self.program["kind"].value = kind
            shaded.render()
        pixels = np.frombuffer(self.frame.read(components=3), np.uint8)
        image = pixels.reshape(*self.size, 3)[::-1]
        if self.visible and self.presented and cv2.getWindowProperty(self.window, cv2.WND_PROP_VISIBLE) < 1:
            self.visible = False
        if self.visible:
            state = "Success" if info["success"] else phase or ("Grasped" if info["is_grasped"] else "Approach")
            # Keep the status overlay out of the recorded training frames.
            display = cv2.cvtColor(image, cv2.COLOR_RGB2BGR)
            cv2.putText(display, f"Step {step}/{total_steps}   {state}", (22, 38),
                        cv2.FONT_HERSHEY_SIMPLEX, .7, (252, 250, 248), 1, cv2.LINE_AA)
            cv2.imshow(self.window, display)
            key = cv2.waitKey(1)
            if self.presented == 0:
                _, _, width, height = cv2.getWindowImageRect(self.window)
                print(f"Preview window: {width} x {height} | RGB std={image.std():.2f}")
                if width < 1 or height < 1 or image.std() < 1:
                    raise RuntimeError("No visible preview frame")
            self.presented += 1
            if key == 27 or cv2.getWindowProperty(self.window, cv2.WND_PROP_VISIBLE) < 1:
                if key == 27:
                    cv2.destroyWindow(self.window)
                self.visible = False
        if capture:
            return cv2.resize(image, (256, 256), interpolation=cv2.INTER_AREA)

    def close(self):
        self.ctx.release()
        if self.presented:
            print(f"OpenGL preview: {self.presented} frames presented")
            if self.visible:
                cv2.destroyWindow(self.window)
