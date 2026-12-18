"""Use the university G1 from its Isaac USD in Hall MU."""
from pathlib import Path

from pxr import Sdf, Usd, UsdGeom

ROOT = Path(__file__).resolve().parents[1]
POLICY = ROOT / 'policy'


def add_g1(stage):
    asset = str(ROOT / 'scene/reception.usdc')
    source = Usd.Stage.Open(asset)
    layer = stage.GetEditTarget().GetLayer()
    robot_path = Sdf.Path('/World/G1')
    source_robot = source.GetPrimAtPath(robot_path)
    if not source_robot:
        raise RuntimeError('The university USD is missing the G1')
    parts = list(Usd.PrimRange(source_robot))
    materials = {target for part in parts
                 for relationship in part.GetRelationships()
                 if relationship.GetName().startswith('material:binding')
                 for target in relationship.GetTargets()}
    geometry = set()
    geometry_path = Sdf.Path('/Geometry')
    for part in parts:
        refs = part.GetMetadata('references')
        if refs:
            geometry.update(ref.primPath for ref in refs.GetAddedOrExplicitItems()
                            if not ref.assetPath and ref.primPath.HasPrefix(geometry_path))
    scope = UsdGeom.Scope.Define(stage, geometry_path)
    scope.CreateVisibilityAttr(UsdGeom.Tokens.invisible)
    for path in sorted(geometry | materials):
        stage.OverridePrim(path).GetReferences().AddReference(asset, path)
    Sdf.CreatePrimInLayer(layer, robot_path.GetParentPath())
    if not Sdf.CopySpec(source.GetRootLayer(), robot_path, layer, robot_path):
        raise RuntimeError('Could not copy the G1 to Hall MU')
    return UsdGeom.Xform(stage.GetPrimAtPath(robot_path))
