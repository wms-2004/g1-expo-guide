"""Small, deterministic display layers; never modify the planning map."""
import numpy as np


def surface_voxels(vmap, requested_size=0.2):
    """Return exposed coarse-cell centres and their display size.

    Coarsening applies to visualization only. Keep every occupied coarse cell
    touching empty space, rather than random point sampling.
    """
    if not np.isfinite(requested_size) or requested_size <= 0:
        raise ValueError('Display voxel size must be positive and finite')
    stride = max(1, int(np.ceil(requested_size/vmap.res-1e-6)))
    shape = tuple((n+stride-1)//stride for n in vmap.shape)
    coarse = np.zeros(shape, bool)
    idx = np.argwhere(vmap.grid > 0)//stride
    if not len(idx):
        return np.empty((0,3)), stride*vmap.res
    coarse[tuple(idx.T)] = True
    interior = coarse.copy()
    for axis in range(3):
        for shift in (-1,1):
            neighbour = np.roll(coarse,shift,axis=axis)
            edge = [slice(None)]*3
            edge[axis] = 0 if shift == 1 else -1
            neighbour[tuple(edge)] = False
            interior &= neighbour
    exposed = np.argwhere(coarse & ~interior)
    size = stride*vmap.res
    return vmap.origin+(exposed+0.5)*size, size


def ground_points(vmap, requested_size=0.2):
    """One averaged ground height per observed display cell, with no filling."""
    stride = max(1,int(np.ceil(requested_size/vmap.res-1e-6)))
    ij = np.argwhere(np.isfinite(vmap.ground_height))
    if not len(ij):
        return np.empty((0,3)), stride*vmap.res
    coarse,inverse = np.unique(ij//stride,axis=0,return_inverse=True)
    z = np.bincount(inverse,weights=vmap.ground_height[tuple(ij.T)])/np.bincount(inverse)
    xy = vmap.origin[:2]+(coarse+0.5)*(stride*vmap.res)
    return np.column_stack((xy,z)), stride*vmap.res
