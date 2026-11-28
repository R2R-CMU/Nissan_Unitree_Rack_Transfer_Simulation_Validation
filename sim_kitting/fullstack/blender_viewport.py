"""Persistent NVIDIA EGL viewport for a Blender scene, using recorded rigid poses.

Meshes, materials, textures and camera intrinsics come from the same Blender
scene as the offline EEVEE film. Shading is a lightweight live approximation.
"""

import bpy
import moderngl
import numpy as np
from PIL import Image
from .blender_views import graphics_context

VERTEX = """#version 430
in vec3 vert; in vec3 normal; in vec3 diffuse; in vec2 uv; in float body; in float layer;
layout(std430,binding=0) readonly buffer Bodies {mat4 transform[];};
uniform mat4 camera; uniform mat4 sun;
out vec3 world; out vec3 norm; out vec3 color; out vec2 tex;
flat out int image_layer; flat out int object_body; out vec4 shadow_pos;
void main(){mat4 model=transform[int(body+0.5)];vec4 p=model*vec4(vert,1);
world=p.xyz;norm=mat3(model)*normal;color=diffuse;tex=uv;image_layer=int(layer);object_body=int(body+0.5);
shadow_pos=sun*p;gl_Position=camera*p;}"""
DEPTH_VERTEX = """#version 430
in vec3 vert;in float body;layout(std430,binding=0) readonly buffer Bodies{mat4 transform[];};
uniform mat4 sun;void main(){gl_Position=sun*transform[int(body+0.5)]*vec4(vert,1);}"""
FRAGMENT = """#version 430
in vec3 world; in vec3 norm; in vec3 color; in vec2 tex;
flat in int image_layer;flat in int object_body;in vec4 shadow_pos;
uniform int mask_body;
uniform sampler2DArray atlas;uniform sampler2DShadow shadow_tex;uniform vec3 eye;
out vec4 pixel;
void main(){
if(mask_body>=0){pixel=vec4(vec3(object_body==mask_body?1.:0.),1.);return;}
vec3 N=normalize(norm),L=normalize(vec3(-2.6,-2.2,5.8)),V=normalize(eye-world);
vec3 albedo=image_layer<0?color:pow(texture(atlas,vec3(tex,image_layer)).rgb,vec3(2.2));
vec3 st=shadow_pos.xyz/shadow_pos.w*.5+.5;
float lit=1.;if (all(greaterThan(st,vec3(.001)))&&all(lessThan(st,vec3(.999)))){
lit=0.;float bias=max(.0009*(1.-dot(N,L)),.00022);
for(int i=-1;i<=1;i++)for(int j=-1;j<=1;j++)
 lit+=texture(shadow_tex,vec3(st.xy+vec2(i,j)/2048.,st.z-bias))/9.;}
float d=max(dot(N,L),0.),f=max(dot(N,normalize(vec3(.5,1.,.8))),0.);
vec3 reflected=albedo*(.29+.13*max(N.z,0.)+.90*d*lit+.23*f);
float spec=pow(max(dot(N,normalize(L+V)),0.),38.)*(.025+.035*dot(albedo,vec3(.333)))*lit;
vec3 scene=reflected+vec3(spec);
pixel=vec4(pow(clamp(scene,0.,1.),vec3(1./2.2)),1.);}"""


def field(collection, name, count, dtype=np.float32):
    out = np.empty(len(collection) * count, dtype)
    collection.foreach_get(name, out)
    return out.reshape(-1, count)


def geometry(mesh):
    mesh.calc_loop_triangles()
    tri = field(mesh.loop_triangles, "vertices", 3, np.int32)
    corners = tri.reshape(-1)
    xyz = field(mesh.vertices, "co", 3)[corners]
    n = field(mesh.vertices, "normal", 3)[corners]
    flat = ~field(mesh.loop_triangles, "use_smooth", 1, np.bool_).ravel()
    if np.any(flat):
        n.reshape(-1, 3, 3)[flat] = field(mesh.loop_triangles, "normal", 3)[
            flat, None, :
        ]
    uv = np.zeros((len(xyz), 2), np.float32)
    if mesh.uv_layers.active:
        indices = field(mesh.loop_triangles, "loops", 3, np.int32).ravel()
        uv = field(mesh.uv_layers.active.data, "uv", 2)[indices]
    return xyz, n, uv


def material(obj):
    if not obj.material_slots or obj.material_slots[0].material is None:
        return (0.35, 0.35, 0.35), None
    mat = obj.material_slots[0].material
    bsdf = mat.node_tree.nodes.get("Principled BSDF") if mat.use_nodes else None
    if not bsdf:
        return tuple(mat.diffuse_color[:3]), None
    tex = next(
        (
            node.image
            for node in mat.node_tree.nodes
            if node.type == "TEX_IMAGE" and node.image
        ),
        None,
    )
    return tuple(bsdf.inputs["Base Color"].default_value[:3]), tex


def sunlight():
    origin = np.array([-3.0, -2.3, 6.4])
    focus = np.array([0.0, 0.7, 0.5])
    back = origin - focus
    back /= np.linalg.norm(back)
    side = np.cross([0.0, 0.0, 1.0], back)
    side /= np.linalg.norm(side)
    up = np.cross(back, side)
    v = np.eye(4)
    v[:3, :3] = [side, up, back]
    v[:3, 3] = -v[:3, :3] @ origin
    # The entire working volume, excluding the far hall.
    projection = np.diag([0.22, 0.26, -2 / 15, 1.0])
    projection[2, 3] = -1.0
    return projection @ v


class Viewport:
    def __init__(self, scene, objects, width, height, device, live=False):
        self.ctx, self.runtime = graphics_context(device)
        self.scene, self.width, self.height = scene, width, height
        self.renderer = f"Blender {bpy.app.version_string} · EGL viewport"
        ctx = self.ctx
        ctx.enable(moderngl.DEPTH_TEST)
        self.program = ctx.program(vertex_shader=VERTEX, fragment_shader=FRAGMENT)
        self.depth = ctx.program(
            vertex_shader=DEPTH_VERTEX, fragment_shader="#version 430\nvoid main(){}"
        )
        bpy.context.view_layer.update()
        ids = {v: k for k, v in objects.bodies.items()}
        cache = {}
        textures = {}
        rows = []
        for obj in bpy.context.scene.objects:
            if obj.type != "MESH":
                continue
            mesh = obj.data
            if mesh not in cache:
                cache[mesh] = geometry(mesh)
            xyz, normals, uv = cache[mesh]
            body = ids.get(obj.parent, 0)
            mat = np.asarray(
                obj.matrix_local if obj.parent in ids else obj.matrix_world
            )
            xyz = xyz @ mat[:3, :3].T + mat[:3, 3]
            n = normals @ np.linalg.pinv(mat[:3, :3])
            n /= np.maximum(1e-8, np.linalg.norm(n, axis=1, keepdims=True))
            color, img = material(obj)
            if img and img not in textures:
                textures[img] = len(textures)
            a = np.empty((len(xyz), 13), np.float32)
            a[:, :3] = xyz
            a[:, 3:6] = n
            a[:, 6:9] = color
            a[:, 9:11] = uv
            a[:, 11] = body
            a[:, 12] = textures[img] if img else -1
            rows.append(a)
        vertices = np.ascontiguousarray(np.concatenate(rows))
        del rows
        # The index preserves triangle and draw order, UV seams and split normals.
        # Shared vertices run a single transform in the GPU vertex cache.
        packed = vertices.view(f"V{vertices.strides[0]}").reshape(-1)
        _, first, triangles = np.unique(packed, return_index=True, return_inverse=True)
        self.buffer = ctx.buffer(vertices[first].tobytes())
        self.indices = ctx.buffer(triangles.astype("u4").tobytes())
        self.source_vertices = len(vertices)
        self.unique_vertices = len(first)
        self.vao = ctx.vertex_array(
            self.program,
            [
                (
                    self.buffer,
                    "3f 3f 3f 2f f f",
                    "vert",
                    "normal",
                    "diffuse",
                    "uv",
                    "body",
                    "layer",
                )
            ],
            index_buffer=self.indices,
        )
        self.depth_vao = ctx.vertex_array(
            self.depth,
            [(self.buffer, "3f 32x f 4x", "vert", "body")],
            index_buffer=self.indices,
        )
        width_tex, height_tex = 256, 256
        layers = []
        for img in textures:
            with Image.open(bpy.path.abspath(img.filepath)) as raster:
                layers.append(
                    raster.convert("RGB")
                    .resize((width_tex, height_tex))
                    .transpose(Image.Transpose.FLIP_TOP_BOTTOM)
                    .tobytes()
                )
        self.atlas = ctx.texture_array(
            (width_tex, height_tex, max(1, len(layers))),
            3,
            b"".join(layers) or bytes(width_tex * height_tex * 3),
        )
        self.atlas.build_mipmaps()
        self.atlas.filter = (moderngl.LINEAR_MIPMAP_LINEAR, moderngl.LINEAR)
        self.program["mask_body"].value = -1
        self.program["atlas"].value = 0
        self.program["shadow_tex"].value = 1
        shadow_size = 1024 if live else 2048
        self.shadow = ctx.depth_texture((shadow_size, shadow_size))
        self.shadow.repeat_x = self.shadow.repeat_y = False
        self.shadow.compare_func = "<="
        self.shadow.filter = (moderngl.LINEAR, moderngl.LINEAR)
        self.shadow_fbo = ctx.framebuffer(depth_attachment=self.shadow)
        self.target = ctx.simple_framebuffer((width, height), components=3, samples=2 if live else 4)
        self.resolve = ctx.simple_framebuffer((width, height), components=3)
        self.transforms = ctx.buffer(reserve=objects.model.nbody * 64)
        self.transforms.bind_to_storage_buffer(0)
        self.sun = sunlight().astype("f4").T.tobytes()
        self.program["sun"].write(self.sun)
        self.depth["sun"].write(self.sun)

    def pose(self, data):
        poses = np.repeat(np.eye(4, dtype="f4")[None, :, :], len(data.xpos), axis=0)
        poses[:, :3, 3] = data.xpos
        poses[:, :3, :3] = data.xmat.reshape(-1, 3, 3)
        self.transforms.write(poses.transpose(0, 2, 1).copy().tobytes())
        self.shadow_fbo.use()
        self.shadow_fbo.clear(depth=1.0)
        self.depth_vao.render()

    def draw(self, camera):
        dg = bpy.context.evaluated_depsgraph_get()
        # Camera transforms are evaluated locally so switching views costs no global graph rebuild.
        matrix = camera.rotation_euler.to_matrix().to_4x4()
        matrix.translation = camera.location
        projection = camera.calc_matrix_camera(dg, x=self.width, y=self.height)
        matrix = projection @ matrix.inverted()
        self.program["camera"].write(np.asarray(matrix, dtype="f4").T.copy().tobytes())
        self.program["eye"].value = tuple(camera.location)
        self.target.use()
        self.target.clear(0.39, 0.43, 0.46, 1.0, depth=1.0)
        self.atlas.use(0)
        self.shadow.use(1)
        self.vao.render()
        self.ctx.copy_framebuffer(self.resolve, self.target)

    def pixels_to_image(self, pixels):
        return Image.frombytes(
            "RGB", (self.width, self.height), pixels, "raw", "RGB", 0, -1
        )

    def image(self, camera):
        self.draw(camera)
        return self.pixels_to_image(self.resolve.read(components=3, alignment=1))
