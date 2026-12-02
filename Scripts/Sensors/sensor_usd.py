"""Shared USD placement, camera authoring, and startup scene rollback."""

import math

from pxr import Gf, Sdf, Usd, UsdGeom

from .sensor import SensorOutput


OWNER_KEY = "g1SensorSetup"
OPTICAL_ROTATION = Gf.Quatf(0.5, 0.5, -0.5, -0.5)


# region Mount lookup and output destinations

def find_mount(root, name):
    matches = [prim for prim in Usd.PrimRange(root) if prim.GetName() == name]
    if len(matches) != 1:
        raise RuntimeError(f"Expected one {name} under {root.GetPath()}, found {len(matches)}")
    mount = matches[0]
    if mount.IsInstanceProxy() or mount.IsInstance():
        raise RuntimeError(f"Make the mount editable before adding sensors: {mount.GetPath()}")
    return mount


def parent_scale(prim):
    matrix = UsdGeom.XformCache().GetLocalToWorldTransform(prim)
    axes = [matrix.TransformDir(axis) for axis in (Gf.Vec3d.XAxis(), Gf.Vec3d.YAxis(), Gf.Vec3d.ZAxis())]
    scale = axes[0].GetLength()
    if not math.isfinite(scale) or scale <= 0 or matrix.GetDeterminant() <= 0:
        raise ValueError(f"Invalid mounting scale: {prim.GetPath()}")
    if any(not math.isclose(axis.GetLength(), scale, rel_tol=1e-5) for axis in axes):
        raise ValueError(f"Nonuniform mounting scale: {prim.GetPath()}")
    if any(abs(Gf.Dot(axes[i], axes[j])) > 1e-5 * scale**2 for i, j in ((0, 1), (0, 2), (1, 2))):
        raise ValueError(f"Sheared sensor mount: {prim.GetPath()}")
    return scale


def prepare_outputs(stage, robot, settings):
    """Read the scene once per device, without authoring sensor objects."""
    mount = find_mount(robot, settings.mount_link)
    scale = parent_scale(mount)
    units = float(UsdGeom.GetStageMetersPerUnit(stage))
    schemas = {
        "rgb": UsdGeom.Camera,
        "depth": UsdGeom.Camera,
        "lidar": Usd.SchemaRegistry.GetTypeFromSchemaTypeName("OmniLidar"),
    }
    outputs = {}
    for output in settings.outputs:
        path = str(mount.GetPath().AppendChild(output.prim_name))
        schema = schemas[output.kind]
        if not schema:
            raise RuntimeError(f"USD sensor schema unavailable for {output.name}; enable its extension")
        existing = stage.GetPrimAtPath(path)
        if existing and (not existing.GetCustomDataByKey(OWNER_KEY) or not existing.IsA(schema)):
            raise RuntimeError(f"An unrelated prim already occupies {path}")
        if output.name in outputs:
            raise ValueError(f"Duplicate output name: {output.name}")
        outputs[output.name] = SensorOutput(output, path, scale, units)
    return outputs

# endregion

# region Shared authoring mechanics

def set_pose(prim, translation_m, rotation, output):
    """Cancel inherited uniform scale and convert metre offsets to parent units."""
    xform = UsdGeom.Xformable(prim)
    xform.ClearXformOpOrder()
    xform.AddTranslateOp().Set(Gf.Vec3d(translation_m) / (output.units * output.parent_scale))
    xform.AddOrientOp().Set(rotation)
    xform.AddScaleOp().Set(Gf.Vec3f(1.0 / output.parent_scale))


def configure_camera(stage, output, *, optics, clipping_m, translation_m, rotation, description):
    camera = UsdGeom.Camera.Define(stage, output.path)
    prim = camera.GetPrim()
    prim.SetCustomDataByKey(OWNER_KEY, True)
    prim.SetCustomDataByKey("sensorApproximation", description)
    set_pose(prim, translation_m, rotation, output)
    focal_m = optics.focal_length_m
    aperture_m = 2 * focal_m * math.tan(math.radians(optics.horizontal_fov_deg / 2))
    width, height = output.settings.resolution_px
    # Lens in millimetres whatever the stage units: the RTX renderer reads it that way, and the tiny
    # "tenths of a stage unit" values of a metre stage rendered ~10x zoomed in.
    camera.CreateFocalLengthAttr().Set(1000 * focal_m)
    camera.CreateHorizontalApertureAttr().Set(1000 * aperture_m)
    camera.CreateVerticalApertureAttr().Set(1000 * aperture_m * height / width)
    camera.CreateProjectionAttr().Set(UsdGeom.Tokens.perspective)
    camera.CreateClippingRangeAttr().Set(Gf.Vec2f(*(value / output.units for value in clipping_m)))
    camera.CreateFocusDistanceAttr().Set(1 / output.units)
    camera.CreateFStopAttr().Set(0)

# endregion

# region One managed session layer, restored if startup fails

class SceneTransaction:
    """Isolate setup edits from scene files; reuse the layer across restarts.

    Successful setup keeps its session opinions, including after reader shutdown.
    Failed setup restores this layer's prior contents, preserving other layers.
    Callers must release newly acquired readers before leaving on failure.
    """

    def __init__(self, stage):
        self.stage = stage

    def __enter__(self):
        self.session = self.stage.GetSessionLayer()
        layers = [Sdf.Layer.Find(path) for path in self.session.subLayerPaths]
        self.layer = next((layer for layer in layers if layer and layer.customLayerData.get(OWNER_KEY)), None)
        self.created = self.layer is None
        if self.created:
            self.layer = Sdf.Layer.CreateAnonymous("g1_sensor_setup.usda")
            self.layer.customLayerData = {OWNER_KEY: True}
            self.session.subLayerPaths.insert(0, self.layer.identifier)
        self.before = self.layer.ExportToString()
        self.context = Usd.EditContext(self.stage, self.layer)
        try:
            self.context.__enter__()
        except Exception:
            if self.created:
                self.session.subLayerPaths.remove(self.layer.identifier)
            raise
        return self

    def __exit__(self, error_type, error, traceback):
        self.context.__exit__(error_type, error, traceback)
        if error is not None:
            try:
                if self.created:
                    self.session.subLayerPaths.remove(self.layer.identifier)
                elif not self.layer.ImportFromString(self.before):
                    raise RuntimeError("Could not restore the sensor setup layer")
            except Exception as cleanup_error:
                error.add_note(f"Scene rollback also failed: {cleanup_error}")
        return False

# endregion
