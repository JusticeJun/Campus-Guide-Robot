"""Metric measurements from native RTAB decoded depth, never from VLM boxes.

Masks/point correspondences must be reviewed in the source image. A facade plane
can interpolate across glass only when independent viewpoints agree. A bounding
box is not a footprint and is never converted to a building polygon here.
"""
import math
import struct
import numpy as np


def depth_records(path):
    with open(path,'rb') as f:
        while header:=f.read(12):
            if len(header)!=12:raise ValueError('Truncated depth header')
            node,w,h=struct.unpack('<iii',header)
            if not 0<w<=8192 or not 0<h<=8192:raise ValueError('Invalid depth dimensions')
            intr=np.frombuffer(f.read(32),'<f8')
            camera=np.frombuffer(f.read(48),'<f4')
            depth=np.frombuffer(f.read(w*h*2),'<u2')
            if intr.size!=4 or camera.size!=12 or depth.size!=w*h:raise ValueError('Truncated depth record')
            yield node,intr,camera.reshape(3,4),depth.reshape(h,w)


def backproject(pixels, depths, intr, camera, base):
    pixels=np.asarray(pixels,float);depths=np.asarray(depths,float)
    local=np.column_stack(((pixels[:,0]-intr[2])*depths/intr[0],
                           (pixels[:,1]-intr[3])*depths/intr[1],depths))
    return (local@camera[:,:3].T+camera[:,3])@base[:,:3].T+base[:,3]


def validate_surface_holdout(point, depth, intr, camera, base, reviewed_mask, tolerance=.25):
    """Check an independent, visually reviewed surface without refitting the point.

    Out-of-view / out-of-mask is unobservable, not contradictory geometry.
    A mask must identify the same physical surface in this independent image;
    it must not be generated just by projecting the point being tested.
    """
    point=np.asarray(point,float)
    if point.shape!=(3,) or not np.isfinite(point).all() or reviewed_mask.shape!=depth.shape:
        raise ValueError('Invalid measured point or reviewed image mask')
    local=((point-base[:,3])@base[:,:3]-camera[:,3])@camera[:,:3]
    if local[2]<=.5:return {'status':'unobservable','reason':'behind_camera'}
    pixel=np.array([local[0]/local[2]*intr[0]+intr[2],local[1]/local[2]*intr[1]+intr[3]])
    result={'projected_pixel':pixel.tolist(),'refitted':False}
    h,w=depth.shape
    if not (2<=pixel[0]<w-2 and 2<=pixel[1]<h-2):
        return {**result,'status':'unobservable','reason':'outside_image'}
    from scipy.ndimage import distance_transform_edt
    radius=max(intr[:2])*tolerance/local[2]
    if not np.any(reviewed_mask) or distance_transform_edt(~reviewed_mask.astype(bool))[round(pixel[1]),round(pixel[0])]>radius:
        return {**result,'status':'unobservable','reason':'outside_reviewed_surface'}
    yy,xx=np.where(reviewed_mask);pixels=[];zs=[]
    for x,y in zip(xx,yy):
        if x%2 or y%2 or not (2<=x<w-2 and 2<=y<h-2):continue
        patch=depth[y-2:y+3,x-2:x+3]*.001;valid=(patch>.5)&(patch<12)
        if valid.sum()<20:continue
        dy,dx=np.mgrid[-2:3,-2:3];X=np.column_stack((dx[valid],dy[valid],np.ones(valid.sum())))
        beta=np.linalg.lstsq(X,1/patch[valid],rcond=None)[0]
        if beta[2]<=0 or np.quantile(np.abs(1/(X@beta)-patch[valid]),.95)>.12:continue
        pixels.append([x,y]);zs.append(1/beta[2])
    if not pixels:return {**result,'status':'unobservable','reason':'no_stable_depth'}
    points=backproject(pixels,zs,intr,camera,base);distances=np.linalg.norm(points-point,axis=1)
    count=int((distances<=tolerance).sum())
    return {**result,'status':'supported' if count>=8 else 'unsupported','stable_depth_points':len(points),
            'support_within_tolerance':count,'nearest_m':float(distances.min()),'tolerance_m':tolerance}


def planar_landmarks(depth,intr,camera,base,mask,pixels):
    """Fit a vertical measured facade, then intersect reviewed landmark rays.

    Reject missing depth, weak plane support, grazing rays and extrapolation
    outside measured support. Return measurements, not verified map features.
    """
    if mask.shape!=depth.shape:raise ValueError('Depth and reviewed mask dimensions differ')
    yy,xx=np.where(mask & (depth>=500) & (depth<=12000))
    if len(xx)<200:raise ValueError('Insufficient measured plane support')
    stride=max(1,len(xx)//5000);xx,yy=xx[::stride],yy[::stride]
    world=backproject(np.column_stack((xx,yy)),depth[yy,xx]*.001,intr,camera,base)
    rng=np.random.default_rng(41);best=None
    for _ in range(160):
        a,b,c=world[rng.choice(len(world),3,replace=False)]
        normal=np.cross(b-a,c-a);norm=np.linalg.norm(normal)
        if norm<1e-6:continue
        normal/=norm
        if abs(normal[2])>.15:continue
        residual=np.abs((world-a)@normal);good=residual<.06
        if best is None or good.sum()>best.sum():best=good
    if best is None or best.mean()<.85:raise ValueError('Facade plane is inconsistent')
    support=world[best];center=support.mean(0)
    _,_,vh=np.linalg.svd(support-center,full_matrices=False);normal=vh[-1]
    residual=np.abs((support-center)@normal)
    if np.quantile(residual,.95)>.06 or abs(normal[2])>.15:raise ValueError('Unstable facade fit')
    origin=base[:,:3]@camera[:,3]+base[:,3]
    rays=backproject(pixels,np.ones(len(pixels)),intr,camera,base)-origin
    denominator=rays@normal
    if np.any(np.abs(denominator)<.1):raise ValueError('Grazing projection')
    ranges=((center-origin)@normal)/denominator
    if np.any((ranges<.5)|(ranges>12)):raise ValueError('Landmark beyond reliable depth range')
    points=origin+rays*ranges[:,None]
    # Reviewed brick masks must surround the projected door, not merely be nearby.
    axis=vh[0];extent=(support-center)@axis;projected=(points-center)@axis
    if np.any((projected<extent.min())|(projected>extent.max())):raise ValueError('Unsupported plane extrapolation')
    return {'points':points.tolist(),'support_pixels':len(support),'inlier_fraction':float(best.mean()),
            'plane_normal':normal.tolist(),'plane_center':center.tolist(),'p95_plane_residual_m':float(np.quantile(residual,.95))}


def fuse_landmarks(measurements, observer_positions, max_spread=.25):
    if len(measurements)<2 or len(observer_positions)!=len(measurements):raise ValueError('Independent viewpoints required')
    observers=np.asarray(observer_positions,float)
    baseline=float(np.linalg.norm(observers[:,None]-observers[None,:],axis=-1).max())
    if baseline<.6:raise ValueError('Viewpoint baseline too small')
    points=np.asarray([m['points'] for m in measurements],float)
    if not np.isfinite(points).all():raise ValueError('Non-finite measurement')
    spread=float(np.linalg.norm(points[:,None]-points[None,:],axis=-1).max())
    if spread>max_spread:raise ValueError(f'Viewpoint disagreement {spread:.3f}m')
    # Relative agreement is not surveyed absolute accuracy. Keep graph error separate.
    return {'points':points.mean(0).tolist(),'max_view_disagreement_m':spread,
            'observer_baseline_m':baseline,'surveyed':False,
            'uncertainty_note':'Frame agreement excludes global SLAM deformation and semantic identity error.'}


def fuse_surface_patch(clouds, observer_positions, max_spread=.25):
    """Intersect reviewed opaque-surface observations, without inventing a boundary.

    Returns one observed patch location, never a whole-object centroid/footprint.
    All views must support each retained neighbourhood. A spatially distributed
    patch is required so duplicate depth pixels cannot establish consensus.
    Semantic identity and masks still require independent visual review.
    """
    from scipy.spatial import cKDTree
    if len(clouds)<3 or len(clouds)!=len(observer_positions):
        raise ValueError('Three independently reviewed surface views required')
    clouds=[np.asarray(c,float) for c in clouds];observers=np.asarray(observer_positions,float)
    if any(c.ndim!=2 or c.shape[1]!=3 or len(c)<8 or not np.isfinite(c).all() for c in clouds):
        raise ValueError('Insufficient finite surface measurements')
    baseline=float(np.linalg.norm(observers[:,None]-observers[None,:],axis=-1).max())
    if baseline<.6:raise ValueError('Viewpoint baseline too small')
    # Anchor on the sparsest cloud to avoid repeated dense pixels dominating.
    order=sorted(range(len(clouds)),key=lambda i:len(clouds[i]));anchor=clouds[order[0]]
    matches=[anchor]+[clouds[i][cKDTree(clouds[i]).query(anchor)[1]] for i in order[1:]]
    triplets=np.stack(matches,axis=1)
    spreads=np.linalg.norm(triplets[:,:,None]-triplets[:,None,:],axis=-1).max(axis=(1,2))
    keep=spreads<=max_spread;points=triplets[keep].mean(axis=1)
    if len(points)<8 or len(np.unique(np.round(points/.05).astype(int),axis=0))<6:
        raise ValueError('Views do not support a common measured surface patch')
    # Remove isolated depth speckles, not whole conflicting surfaces. Two
    # substantial components remain ambiguous and must be reviewed separately.
    from scipy.sparse import coo_matrix
    from scipy.sparse.csgraph import connected_components
    _,indices=np.unique(np.round(points/.05).astype(int),axis=0,return_index=True)
    voxels=points[indices];pairs=cKDTree(voxels).query_pairs(.16,output_type='ndarray')
    graph=coo_matrix((np.ones(len(pairs)),(pairs[:,0],pairs[:,1])),shape=(len(voxels),len(voxels)))
    count,labels=connected_components(graph,directed=False)
    components=[voxels[labels==i] for i in range(count) if (labels==i).sum()>=6]
    if len(components)!=1:raise ValueError('No single common measured surface patch; split ambiguous surfaces first')
    patch=components[0];center=np.median(patch,axis=0);radius=float(np.linalg.norm(patch-center,axis=1).max())
    if radius>.5:raise ValueError('Observed support is not a compact patch; split surfaces first')
    return {'point':center.tolist(),'geometry_scope':'observed_surface','retained_neighbourhoods':int(keep.sum()),
            'input_points':[len(c) for c in clouds],'max_view_disagreement_m':float(spreads[keep].max()),
            'patch_radius_m':radius,'observer_baseline_m':baseline,'surveyed':False,
            'support_points':patch.tolist(),'isolated_voxels_excluded':len(voxels)-len(patch),
            'limitations':'Only the overlapping observed patch is localized; no full boundary, object centre, absolute survey accuracy, or current condition is inferred.'}
