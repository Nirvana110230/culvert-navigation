"""Local corridor direction in the worker's target frame."""
import math
import numpy as np


class WallAtlas:
    def __init__(self, path, map_sha):
        with np.load(path, allow_pickle=False) as data:
            if str(data["map_sha256"]) != map_sha:
                raise ValueError("corridor_atlas_map_mismatch")
            self.size = data["cell_size"].copy()
            self.rows = {tuple(row[:3].astype(int)):tuple(row[3:]) for row in data["rows"]}
        self.map_sha = map_sha

    def lookup(self, xyz):
        return self.rows.get(tuple(np.floor(xyz/self.size).astype(int)))


def local_axis(info, predicted, atlas):
    # Horizontal normals of map planes actually supporting this scan. Eigenvalues
    # of this 2-D block describe directionality independently of yaw coupling.
    eig, vec = np.linalg.eigh(info[:2,:2])
    tangent = math.degrees(math.atan2(vec[1,0],vec[0,0]))
    concentration = float((eig[1]-eig[0])/max(1e-12,eig.sum()))
    cell = atlas.lookup(predicted[:3,3]) if atlas else None
    axis, source, resolved = tangent, "observed_principal", False
    if cell and cell[1] >= .52:
        axis, source = float(cell[0]), "prior_walls"
        disagreement = abs((axis-tangent+90.)%180.-90.)
        resolved = concentration >= .30 and disagreement <= 22.5
    elif not atlas and concentration >= .55:
        source, resolved = "observed_walls", True
    return dict(target_axis_deg=axis,axis_source=source,corridor_resolved=bool(resolved),
                scan_anisotropy=concentration,scan_axis_deg=tangent,
                map_wall_concentration=float(cell[1]) if cell else None)
