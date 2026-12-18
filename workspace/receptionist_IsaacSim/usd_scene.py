"""Helpers for authoring dynamic USD prims."""
import numpy as np
from pxr import Gf, Sdf, UsdGeom, UsdShade, Vt

WORLD = '/World'
ROBOT = WORLD + '/G1'
PELVIS = ROBOT + '/pelvis'


def vec3(values):
    return Gf.Vec3f(*map(float, values))


def quat(values):
    return Gf.Quatf(float(values[0]), vec3(values[1:]))


def transform(shape, pos, orientation):
    shape.AddTranslateOp().Set(Gf.Vec3d(*map(float, pos)))
    shape.AddOrientOp().Set(quat(orientation))


def mesh(stage, path, points, faces, uv):
    obj = UsdGeom.Mesh.Define(stage, path)
    faces = np.asarray(faces, dtype=np.int32)
    obj.CreatePointsAttr(Vt.Vec3fArray.FromNumpy(np.ascontiguousarray(points, dtype='f')))
    obj.CreateFaceVertexCountsAttr([faces.shape[1]] * len(faces))
    obj.CreateFaceVertexIndicesAttr(Vt.IntArray.FromNumpy(faces.flatten()))
    obj.CreateSubdivisionSchemeAttr('none')
    obj.CreateDoubleSidedAttr(True)
    st = UsdGeom.PrimvarsAPI(obj).CreatePrimvar('st', Sdf.ValueTypeNames.TexCoord2fArray, 'vertex')
    st.Set(Vt.Vec2fArray.FromNumpy(np.ascontiguousarray(uv, dtype='f')))
    return obj


def material(stage, name, rgba, *, texture=None, roughness=.6):
    path = WORLD + '/Materials/' + name
    mat = UsdShade.Material.Define(stage, path)
    shader = UsdShade.Shader.Define(stage, path + '/Surface')
    shader.CreateIdAttr('UsdPreviewSurface')
    color = shader.CreateInput('diffuseColor', Sdf.ValueTypeNames.Color3f)
    color.Set(vec3(rgba[:3]))
    shader.CreateInput('roughness', Sdf.ValueTypeNames.Float).Set(roughness)
    shader.CreateInput('opacity', Sdf.ValueTypeNames.Float).Set(float(rgba[3]))
    if texture:
        reader = UsdShade.Shader.Define(stage, path + '/UV')
        reader.CreateIdAttr('UsdPrimvarReader_float2')
        reader.CreateInput('varname', Sdf.ValueTypeNames.Token).Set('st')
        tex = UsdShade.Shader.Define(stage, path + '/Color')
        tex.CreateIdAttr('UsdUVTexture')
        tex.CreateInput('file', Sdf.ValueTypeNames.Asset).Set(Sdf.AssetPath(texture))
        tex.CreateInput('sourceColorSpace', Sdf.ValueTypeNames.Token).Set('sRGB')
        tex.CreateInput('st', Sdf.ValueTypeNames.Float2).ConnectToSource(
            reader.CreateOutput('result', Sdf.ValueTypeNames.Float2))
        color.ConnectToSource(tex.CreateOutput('rgb', Sdf.ValueTypeNames.Float3))
    mat.CreateSurfaceOutput().ConnectToSource(shader.CreateOutput('surface', Sdf.ValueTypeNames.Token))
    return mat
