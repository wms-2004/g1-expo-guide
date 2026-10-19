"""Observed local ground surfaces and bounded interpolation for PCD maps.

Ground support is distinct from empty space. Missing or ambiguous observations
stay unknown; all original occupied voxels are retained.
"""
from __future__ import annotations

import numpy as np
from scipy import ndimage
from scipy.spatial import Delaunay, QhullError


def validate_level_transform(matrix):
    matrix = np.asarray(matrix,float)
    if matrix.shape != (4,4) or not np.isfinite(matrix).all() or \
            not np.allclose(matrix[3],[0,0,0,1],atol=1e-8) or \
            not np.allclose(matrix[:3,:3].T@matrix[:3,:3],np.eye(3),atol=1e-6) or \
            not np.isclose(np.linalg.det(matrix[:3,:3]),1.,atol=1e-6):
        raise ValueError('Input transform must be a finite rigid 4x4 transform')
    return matrix


def preserve_up_transform(points):
    """Translate the floor reference, keeping FAST-LIO's gravity-aligned axes.

    Fitting a rotation to the entire terrain would flatten real ramps. Prefer
    observed ground near the initial IMU origin for the vertical reference.
    """
    points = np.asarray(points,float)
    from .voxelmap import floor_height_grid
    x0,y0,cell,grid = floor_height_grid(points,cell=.9,min_points=8)
    ij = np.argwhere(np.isfinite(grid))
    if not len(ij):
        raise ValueError('No observed floor reference for vertical translation')
    centers = np.array([x0,y0])+(ij+.5)*cell
    values = grid[tuple(ij.T)]
    near = np.linalg.norm(centers,axis=1)<=3.
    selected = values[near] if near.any() else values
    # The low part excludes furniture/ceiling cells; translation does not alter
    # any relative terrain height or its slope.
    low = selected[selected<=np.percentile(selected,35)]
    floor = float(np.median(low))
    transform = np.eye(4);transform[2,3]=-floor
    return transform,dict(tilt_deg=0.,roll_deg=0.,pitch_deg=0.,floor_z_orig=floor,
                          floor_cells=len(selected),method='preserve_world_up')


def bounded_ground_fill(height, res, max_gap=0.15, max_height_delta=0.10):
    """Fill only small enclosed holes with consistent surrounding elevations."""
    height = np.asarray(height, float).copy()
    known = np.isfinite(height)
    filled = np.zeros_like(known)
    if max_gap <= 0 or not known.any():
        return height, filled
    holes = ndimage.binary_fill_holes(known) & ~known
    labels, count = ndimage.label(holes)
    radius = max(1, int(np.ceil(max_gap / res)))
    dist, nearest = ndimage.distance_transform_edt(~known, return_indices=True)
    high = ndimage.maximum_filter(np.where(known, height, -np.inf), size=2*radius+1)
    low = ndimage.minimum_filter(np.where(known, height, np.inf), size=2*radius+1)
    agree = np.isfinite(high) & np.isfinite(low) & (high-low <= max_height_delta)
    max_area = max(1, int(np.ceil((2*max_gap/res)**2)))
    sizes = np.bincount(labels.ravel())
    for component,sl in enumerate(ndimage.find_objects(labels),1):
        if sizes[component] > max_area:
            continue
        region = labels[sl] == component
        if np.all(dist[sl][region]*res <= max_gap+1e-9) and np.all(agree[sl][region]):
            height[sl][region] = height[tuple(axis[sl][region] for axis in nearest)]
            filled[sl] |= region
    return height, filled


def triangulated_ground_fill(height, res, max_edge=0.35, max_height_delta=0.10,
                             max_slope=0.35):
    """Interpolate sampling gaps only inside short, consistent observed triangles.

    This also handles connected checkerboard gaps after .15m point sampling
    onto a .1m grid. Long edges, extrapolation and discontinuities stay unknown.
    """
    height = np.asarray(height, float).copy()
    filled = np.zeros(height.shape, bool)
    ij = np.argwhere(np.isfinite(height))
    if len(ij) < 3 or max_edge <= 0:
        return height, filled
    xy = (ij + .5) * res
    try:
        tri = Delaunay(xy)
    except QhullError:
        return height, filled
    vertices = xy[tri.simplices]
    values = height[tuple(ij[tri.simplices].transpose(2,0,1))]
    edges = np.linalg.norm(vertices-np.roll(vertices,1,axis=1),axis=2)
    safe = (edges.max(1) <= max_edge+1e-9) & (np.ptp(values,axis=1) <= max_height_delta+1e-9)
    matrices = vertices[:,1:]-vertices[:,:1]
    regular = np.abs(np.linalg.det(matrices)) > 1e-12
    gradients = np.full((len(vertices),2),np.inf)
    gradients[regular] = np.linalg.solve(matrices[regular],(values[:,1:]-values[:,:1])[regular])
    safe &= np.linalg.norm(gradients,axis=1) <= max_slope+1e-9
    missing = np.argwhere(~np.isfinite(height))
    query = (missing+.5)*res
    simplex = tri.find_simplex(query)
    accepted = (simplex >= 0) & safe[np.maximum(simplex,0)]
    missing,query,simplex = missing[accepted],query[accepted],simplex[accepted]
    weights = np.einsum('nij,nj->ni',tri.transform[simplex,:2],query-tri.transform[simplex,2])
    weights = np.c_[weights,1-weights.sum(1)]
    height[tuple(missing.T)] = (weights*values[simplex]).sum(1)
    filled[tuple(missing.T)] = True
    return height,filled


def bracketed_ground_fill(observed, height, res, max_span=.35,
                          max_height_delta=.10,max_slope=.35):
    """Fill short row/column sampling gaps using two original support endpoints.

    Global triangulation drops mixed-height triangles at a stair's boundary.
    These brackets stay on the measured tread; inferred endpoints cannot extend
    a gap beyond max_span. No extrapolation or cross-step height averaging.
    """
    original=np.asarray(observed,float)
    result=np.asarray(height,float).copy()
    filled=np.zeros(result.shape,bool)
    for axis in (0,1):
        a=np.swapaxes(original,0,axis)
        n,m=a.shape
        known=np.isfinite(a)
        rows=np.arange(n)[:,None]
        left=np.maximum.accumulate(np.where(known,rows,-n),axis=0)
        right=np.minimum.accumulate(np.where(known,rows,n)[::-1],axis=0)[::-1]
        inside=(left>=0)&(right<n)&(right>left)
        low=a[np.clip(left,0,n-1),np.arange(m)[None,:]]
        high=a[np.clip(right,0,n-1),np.arange(m)[None,:]]
        span=(right-left)*res
        safe=inside&(span<=max_span+1e-9)&(abs(high-low)<=max_height_delta+1e-9)
        safe &= abs(high-low)<=max_slope*span+1e-9
        value=low+(high-low)*(rows-left)/np.maximum(right-left,1)
        target=np.swapaxes(result,0,axis)
        take=safe & ~np.isfinite(target)
        target[take]=value[take]
        np.swapaxes(filled,0,axis)[take]=True
    return result,filled


def local_ground(points, vmap, model_cell=0.9, z_search=None,
                 min_points=8, tolerance=0.10, max_slope=0.35,
                 max_gap=0.15, max_height_delta=0.10, max_edge=0.35):
    """Fit local low horizontal peaks; accept only columns with inlier hits.

    z_search bounds candidate ground, not occupied obstacles. A model is rejected
    when its inliers lack horizontal spread, are steep or have large residuals.
    This is a single-surface model: stacked floors require separate maps.
    """
    pts = np.asarray(points, float)
    if z_search is None:
        if not len(pts):
            raise ValueError('Empty terrain point cloud')
        z_search = (float(pts[:,2].min()-.04),float(pts[:,2].max()+.04))
    if model_cell <= 0 or tolerance <= 0 or min_points < 3 or z_search[0] >= z_search[1]:
        raise ValueError('Invalid local ground parameters')
    valid = np.isfinite(pts).all(1)
    valid &= (pts[:,2] >= z_search[0]) & (pts[:,2] <= z_search[1])
    p = pts[valid]
    height = np.full(vmap.shape[:2], np.nan, np.float32)
    if len(p) < min_points:
        return height, {'models':0, 'observed_columns':0, 'filled_columns':0}
    coarse = np.floor((p[:,:2]-vmap.origin[:2])/model_cell).astype(np.int64)
    order = np.lexsort((coarse[:,1],coarse[:,0]))
    coarse, p = coarse[order], p[order]
    bounds = np.r_[0,np.flatnonzero(np.any(np.diff(coarse,axis=0),axis=1))+1,len(p)]
    models = 0
    hits = 0
    for lo,hi in zip(bounds[:-1],bounds[1:]):
        q = p[lo:hi]
        if len(q) < min_points:
            continue
        # Fit the continuous surface and every distinct elevation peak. A .9m
        # patch can contain several .3m stair treads; selecting only its lowest
        # peak deletes the higher treads. Narrow seeds keep adjacent levels apart.
        bins = np.arange(q[:,2].min()-.02,q[:,2].max()+.061,.04)
        hist,edges = np.histogram(q[:,2],bins=bins)
        peaks = np.flatnonzero((hist >= max(3,min_points//3,.15*hist.max())) &
            (hist >= np.r_[0,hist[:-1]]) & (hist >= np.r_[hist[1:],0]))
        significant = np.flatnonzero(hist>=max(3,min_points//3,.2*hist.max()))
        low_mode = (edges[significant[0]]+edges[significant[0]+1])/2 if len(significant) else q[:,2].min()
        seeds = [(q[np.abs(q[:,2]-low_mode)<=1.2*tolerance],True),(q,False)] + [
            (q[np.abs(q[:,2]-(edges[k]+edges[k+1])/2) <= .035],False) for k in peaks]
        centers = vmap.origin[:2]+(np.floor((q[:,:2]-vmap.origin[:2])/vmap.res)+.5)*vmap.res
        # A more accurate tread fit takes priority over an approximate ramp fit.
        best = np.full(len(q),np.inf)
        prediction = np.full(len(q),np.nan)
        for seed,broad in seeds:
            if len(seed) < min_points:
                continue
            sample = seed[::max(1,len(seed)//3000)]
            center = sample[:,:2].mean(0)
            for _ in range(3):
                design = np.c_[sample[:,:2]-center,np.ones(len(sample))]
                coef = np.linalg.lstsq(design,sample[:,2],rcond=None)[0]
                error = sample[:,2]-design@coef
                take = np.abs(error) <= (tolerance if broad else min(tolerance,.05))
                if take.all() or take.sum() < min_points:
                    break
                sample = sample[take]
            xy = sample[:,:2]-sample[:,:2].mean(0)
            spread = np.linalg.eigvalsh(xy.T@xy/max(1,len(sample)))
            if spread[0] < .0016 or np.linalg.norm(coef[:2]) > max_slope:
                continue
            design = np.c_[sample[:,:2]-center,np.ones(len(sample))]
            rms = float(np.sqrt(np.mean((sample[:,2]-design@coef)**2)))
            if rms > (.075 if broad else .05):
                continue
            estimate = (q[:,:2]-center)@coef[:2]+coef[2]
            residual = np.abs(q[:,2]-estimate)
            threshold = tolerance if broad else min(tolerance,max(.025,3*rms))
            take = (residual <= threshold) & (residual+rms < best-1e-9)
            if not take.any():
                continue
            best[take] = residual[take]+rms
            prediction[take] = ((centers[take]-center)@coef[:2]+coef[2])
            models += 1
        inliers = np.isfinite(prediction)
        ij = np.floor((q[inliers,:2]-vmap.origin[:2])/vmap.res).astype(int)
        inside = (ij>=0).all(1) & (ij<np.array(vmap.shape[:2])).all(1)
        ij,values = ij[inside],prediction[inliers][inside]
        if not len(ij):
            continue
        # Select the lowest observed support when XY overlaps (e.g. ceiling),
        # never average two levels into a fabricated ramp.
        unique,inverse = np.unique(ij,axis=0,return_inverse=True)
        local = np.full(len(unique),np.inf)
        np.minimum.at(local,inverse,values)
        height[tuple(unique.T)] = np.fmin(height[tuple(unique.T)],local)
        hits += int(inliers.sum())
    observed = int(np.isfinite(height).sum())
    observed_height=height.copy()
    height,inferred = triangulated_ground_fill(height,vmap.res,max_edge,max_height_delta,max_slope)
    height,bracketed = bracketed_ground_fill(observed_height,height,vmap.res,
                                           max_edge,max_height_delta,max_slope)
    inferred |= bracketed
    # Evidence below an inferred surface vetoes filling a depression/pit.
    minimum = np.full(height.shape,np.inf)
    pi = np.floor((p[:,:2]-vmap.origin[:2])/vmap.res).astype(int)
    inside = (pi>=0).all(1) & (pi<np.array(height.shape)).all(1)
    np.minimum.at(minimum,tuple(pi[inside].T),p[inside,2])
    veto = inferred & (minimum < height-2*tolerance)
    height[veto] = np.nan
    inferred[veto] = False
    height,filled = bounded_ground_fill(height,vmap.res,max_gap,max_height_delta)
    return height.astype(np.float32), dict(models=models, ground_inlier_points=hits,
        observed_columns=observed, interpolated_columns=int(inferred.sum()),
        filled_columns=int(filled.sum()), algorithm_version=4,
        bracketed_columns=int((bracketed&~veto).sum()),
        valid_columns=int(np.isfinite(height).sum()), model_cell=float(model_cell),
        z_search=list(map(float,z_search)), tolerance=float(tolerance),
        min_points=int(min_points),max_edge=float(max_edge),
        max_gap=float(max_gap), max_height_delta=float(max_height_delta))


def add_ground_support(vmap, height, thickness=0.20):
    """Add a slab underneath each accepted surface without deleting occupancy."""
    if thickness <= 0:
        raise ValueError('Ground thickness must be positive')
    height = np.asarray(height,np.float32)
    if height.shape != vmap.shape[:2]:
        raise ValueError('Ground height shape does not match voxel map')
    ii,jj = np.nonzero(np.isfinite(height))
    top = np.ceil((height[ii,jj]-vmap.origin[2])/vmap.res-1e-6).astype(int)
    inside = (top>=1) & (top<vmap.shape[2])
    rejected = np.zeros(height.shape,bool)
    rejected[ii[~inside],jj[~inside]] = True
    height = height.copy()
    height[rejected] = np.nan
    ii,jj,top = ii[inside],jj[inside],top[inside]
    # Keep measured support heights for physical step limits. Rounding .29m
    # to .30m would incorrectly reject a legal step (and can hide small drops).
    before = int(vmap.grid.sum())
    depth = max(1,int(np.ceil(thickness/vmap.res)))
    for dz in range(1,depth+1):
        kk = top-dz
        keep = kk>=0
        vmap.grid[ii[keep],jj[keep],kk[keep]] = 1
    vmap.ground_height = height
    return int(vmap.grid.sum())-before


def project_terrain(vmap, min_height=0.20, max_height=1.8):
    """2D occupancy uses height relative to local ground; unknown stays 205."""
    if vmap.ground_height is None:
        raise ValueError('Map has no local ground heights')
    known = np.isfinite(vmap.ground_height)
    grid = np.full(vmap.shape[:2],205,np.uint8)
    grid[known] = 254
    zz = vmap.origin[2]+(np.arange(vmap.shape[2])+0.5)*vmap.res
    obstacle = np.zeros(known.shape,bool)
    for k,z in enumerate(zz):
        relative = z-vmap.ground_height
        obstacle |= known & (relative>=min_height) & (relative<=max_height) & (vmap.grid[:,:,k]>0)
    grid[obstacle] = 0
    return grid.T, dict(free_cells=int((grid==254).sum()),
        occupied_cells=int((grid==0).sum()),unknown_cells=int((grid==205).sum()))
