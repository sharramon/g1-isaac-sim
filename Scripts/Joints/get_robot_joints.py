import carb
import omni.usd
from pxr import Usd, UsdPhysics
from isaacsim.core.prims import Articulation

def find_articulation_root(robot_prim):
    """Find Articulation Root Prim for robot"""
    for prim in Usd.PrimRange(robot_prim):
        if prim.HasAPI(UsdPhysics.ArticulationRootAPI):
            carb.log_info(f"Articulation root: {prim.GetPath()}")
            return prim

    carb.log_warn("No articulation root found under robot prim")
    return None

def create_articulation(root_prim):
    """Create Articulation at Root Prim"""
    if root_prim is None or not root_prim.IsValid():
        raise ValueError("Expected a valid articulation-root prim")
    
    g1_view = Articulation(
        prim_paths_expr=str(root_prim.GetPath()),
        name="g1_view",
        reset_xform_properties=False,
    )

    carb.log_info(f"Python object: {type(g1_view).__name__}")
    carb.log_info(f"Wrapped prims: {g1_view.prim_paths}")
    return g1_view


#def setup_joint_mapping(root):
