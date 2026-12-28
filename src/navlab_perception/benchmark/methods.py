"""Ground candidates on gravity-aligned XYZ. Never discard or reorder input rows."""
import ctypes as ct
import numpy as np


def candidates(size, indices):
    ids = np.asarray(indices).reshape(-1)
    if ids.size and (ids.dtype.kind not in 'iu' or ids.min() < 0 or ids.max() >= size):
        raise ValueError('Invalid ground indices')
    mask = np.zeros(size, dtype=bool)
    if ids.size:
        mask[ids] = True
    if int(mask.sum()) != len(ids):
        raise ValueError('Duplicate ground indices')
    return mask


def height_band(height):
    return lambda xyz: np.abs(xyz[:, 2].astype(float) + height) <= 0.09


def plane(library, height):
    segment = ct.CDLL(str(library.resolve())).segment
    segment.argtypes = [np.ctypeslib.ndpointer(np.float32, ndim=2, flags='C_CONTIGUOUS'),
                        ct.c_int, ct.c_float, np.ctypeslib.ndpointer(np.uint8, ndim=1)]
    segment.restype = ct.c_int

    def run(xyz):
        if xyz.shape[1] != 3 or len(xyz) > 2**31 - 1:
            raise ValueError('Invalid PCL input')
        mask = np.zeros(len(xyz), dtype=np.uint8)
        count = segment(xyz, len(xyz), height, mask)
        if count < 0 or count != mask.sum():
            raise RuntimeError('PCL segmentation failed')
        return mask.view(bool)

    return run


def patchwork(height):
    import pypatchworkpp as pw

    params = pw.Parameters()
    params.sensor_height = height
    params.enable_RNR = False  # XYZ archive has no intensity.
    params.min_range = 0.1
    params.max_range = 40.
    estimator = pw.patchworkpp(params)

    def run(xyz):
        estimator.estimateGround(xyz)
        return candidates(len(xyz), estimator.getGroundIndices())

    return run


def cloth(xyz, csf_module):

    csf = csf_module.CSF()
    csf.params.bSloopSmooth = False
    csf.params.cloth_resolution = 0.2
    csf.params.class_threshold = 0.09
    csf.params.rigidness = 3
    csf.params.interations = 500
    csf.params.time_step = 0.65
    csf.setPointCloud(xyz.astype(np.float64))
    ground, other = csf_module.VecInt(), csf_module.VecInt()
    csf.do_filtering(ground, other, False)
    mask = candidates(len(xyz), list(ground))
    if not np.array_equal(~mask, candidates(len(xyz), list(other))):
        raise ValueError('CSF output is not a partition')
    return mask
