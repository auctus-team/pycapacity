from pycapacity.objects import *
import numpy as np


# write a test for constructing the ellipsoid object
def test_ellipsoid_construction():
    e = Ellipsoid(rotation=np.eye(3), radii=np.zeros((3,1)))
    assert e.radii.shape == (3,1)

# write a test for constructing the polytope object
def test_polytope_construction():
    p = Polytope(vertices=np.zeros((3,1)))
    assert p.vertices.shape == (3,1)

# write a test for polytope construction from point cloud
def test_polytope_from_point_cloud():
    points = np.round(np.random.rand(3,10),2)
    p = Polytope()
    p.find_from_point_cloud(points)
    print(points, p.vertices, np.isin(p.vertices, points))
    assert p.vertices.shape[1] <= points.shape[1] and np.all(p.H@points - p.d.reshape(-1,1)< 0.001) and np.all(np.isin(np.round(p.vertices,2), points))

# write a test for polytope half-plane representation from a set of vertices
def test_polytope_from_halfplane():
    points = np.round(np.random.rand(3,10),2)
    p = Polytope()
    p.find_from_point_cloud(points)
    p.find_halfplanes()
    assert np.all(p.H@points - p.d.reshape(-1,1)< 0.001)

# write a test for polytope face representation from a set of vertices
def test_polytope_from_face():
    points = np.round(np.random.rand(3,10),2)
    p = Polytope()
    p.find_from_point_cloud(points)
    p.find_faces()
    # check if all faces in the face representation are in the vertex representation
    assert np.all(np.isin(p.faces,p.vertices))

# write a test for polytope vertex representation from a set of half-planes
def test_polytope_from_halfplane_to_vertex():
    points = np.round(np.random.rand(3,10),2)
    p = Polytope()
    p.find_from_point_cloud(points)
    p.find_vertices()
    # check if all vertices in the vertex representation are in the half-plane representation
    assert np.all(np.isin(np.round(p.vertices,2),points))

# write a test for polytope face representation from a set of vertices
def test_polytope_from_vertex_to_face():
    points = np.round(np.random.rand(3,10),2)
    p = Polytope(vertices=points)
    p.find_faces()
    # check if all faces in the face representation are in the vertex representation
    assert np.all(np.isin(p.faces,p.vertices))

# test minowski sum of two polytopes
# testing for a cube
def test_polytope_minkowski_sum():
    p1 = Polytope(H = np.vstack((np.eye(3),-np.eye(3))), d = np.vstack((np.ones((3,1)),np.ones((3,1)))))
    p2 = Polytope(H = np.vstack((np.eye(3),-np.eye(3))), d = np.vstack((2*np.ones((3,1)),2*np.ones((3,1)))))
    p_sum = p1 + p2
    assert np.all(p_sum.H@p1.vertices - p_sum.d.reshape(-1,1)  < 1e-5) and  np.all(p_sum.H@p2.vertices - p_sum.d.reshape(-1,1) < 1e-5)

# test intersection of two polytopes
# testing for a cube
def test_polytope_intersection():
    p1 = Polytope(H = np.vstack((np.eye(3),-np.eye(3))), d = np.vstack((np.ones((3,1)),np.ones((3,1)))))
    p2 = Polytope(H = np.vstack((np.eye(3),-np.eye(3))), d = np.vstack((2*np.ones((3,1)),2*np.ones((3,1)))))
    p_int = p1 & p2
    p1.find_halfplanes()
    p2.find_halfplanes()
    p_int.find_vertices()
    assert np.all(p1.H@p_int.vertices - p1.d.reshape(-1,1) < 1e-5) and  np.all(p2.H@p_int.vertices - p2.d.reshape(-1,1) < 1e-5)

# test chebychev ball of a polytope using a cube
def chebyshev_ball():
    p = Polytope(H = np.vstack((np.eye(3),-np.eye(3))), d = np.vstack((np.zeros((3,1)),np.ones((3,1)))))
    e = p.chebyshev_ball()
    assert np.all(e.radii == 0.5) and np.all(e.rotation == np.eye(3)) and np.all(e.center == 0.5*np.ones((3,1)))

# ---------------------------------------------------------------------------
# minimal representations and polytope operations
# ---------------------------------------------------------------------------
from scipy.spatial import ConvexHull
from pycapacity.algorithms import (convex_hull_representations, minkowski_sum_vertices,
                                   hspace_to_vertex, vertex_to_hspace, hyper_plane_shift_method)


def _cube(a=1.0, c=None):
    c = np.zeros(3) if c is None else np.asarray(c, float)
    return Polytope(H=np.vstack((np.eye(3), -np.eye(3))), d=np.concatenate((a + c, a - c)))


def _rot(seed=1):
    return np.linalg.qr(np.random.default_rng(seed).standard_normal((3, 3)))[0]


def _same_set(P1, P2, tol=1e-7):
    """same polytope: the vertices of each one satisfy the inequalities of the other"""
    V1, V2 = np.atleast_2d(P1.vertices), np.atleast_2d(P2.vertices)
    s = max(1.0, np.abs(V1).max())
    return (np.all(P2.H @ V1 <= P2.d + tol * s) and np.all(P1.H @ V2 <= P1.d + tol * s))


def test_vertex_to_hspace_one_row_per_facet():
    # rotated cube with extra points on its faces and inside
    X = np.array(np.meshgrid([0, 1], [0, 1], [0, 1])).reshape(3, -1).astype(float)
    X = np.hstack((X, np.array([[.5, .5, .3], [.5, .5, 0], [.2, .7, 1], [.5, .5, .5]]).T))
    X = _rot() @ X
    H, d = vertex_to_hspace(X)
    assert H.shape == (6, 3) and np.all(H @ X <= d + 1e-12)
    V, H2, d2, faces = convex_hull_representations(X)
    assert V.shape == (3, 8) and faces.shape == (12, 3) and faces.max() < 8


def test_point_cloud_vertices_are_extreme_points():
    rng = np.random.default_rng(0)
    X = rng.standard_normal((3, 200))
    p = Polytope.from_points(X)
    assert p.vertices.shape[1] == len(ConvexHull(X.T).vertices)
    assert np.all(p.H @ X <= p.d + 1e-9)


def test_hspace_to_vertex_duplicates_and_redundancy():
    # cube with duplicated and redundant rows: 8 vertices, each once
    H = np.vstack((np.eye(3), -np.eye(3), np.eye(3), [[1, 1, 1]]))
    d = np.concatenate((np.ones(6), np.ones(3), [10]))
    V, faces = hspace_to_vertex(H, d)
    assert V.shape == (3, 8) and faces.max() < 8
    # HPSM zonotope with degenerate vertices
    rng = np.random.default_rng(2)
    A = np.round(rng.standard_normal((3, 6)), 1)
    H, d = hyper_plane_shift_method(A, -np.ones(6), np.ones(6))
    V, _ = hspace_to_vertex(H, d)
    assert V.shape[1] == np.unique(np.round(V, 8), axis=1).shape[1]


def test_minkowski_sum_vertices_and_volume():
    p = _cube(1) + _cube(2)
    assert p.vertices.shape[1] == 8 and p.H.shape[0] == 6
    assert np.isclose(p.volume(), 216)
    rng = np.random.default_rng(3)
    p1, p2 = Polytope.from_points(rng.random((3, 40))), Polytope.from_points(rng.random((3, 30)))
    s = p1 + p2
    allsums = (p1.vertices[:, :, None] + p2.vertices[:, None, :]).reshape(3, -1)
    assert s.vertices.shape[1] == len(ConvexHull(allsums.T).vertices)
    assert np.all(s.H @ allsums <= s.d + 1e-9)
    # chunked (bounded memory) gives the same vertices
    Vc = minkowski_sum_vertices(p1.vertices, p2.vertices, max_points=50)
    assert np.allclose(np.sort(np.round(Vc, 9), axis=1), np.sort(np.round(s.vertices, 9), axis=1))


def test_minkowski_sum_of_force_polytopes_returns_only_vertices():
    from pycapacity.robot import force_polytope
    rng = np.random.default_rng(0)
    J = rng.standard_normal((3, 7))
    t = rng.uniform(10, 50, 7)
    f = force_polytope(J, t, -t)
    s = f + f
    # f + f = 2 f
    assert s.vertices.shape[1] == f.vertices.shape[1]
    assert _same_set(s, 2 * Polytope.from_points(f.vertices), tol=1e-6)


def test_sum_of_list_translation_scaling_linear_map():
    c = _cube(1)
    assert np.isclose(sum([c, c, c]).volume(), 216)
    t = c + np.array([1, 2, 3])
    assert t.contains(np.array([1.9, 2.9, 3.9])) and not t.contains(np.array([0, 0, 0]))
    assert _same_set(t - np.array([1, 2, 3]), c)
    m = -2 * c
    assert np.isclose(m.volume(), 64) and m.contains(np.array([-1.9, 1.9, 0]))
    R = _rot(4)
    r = R @ c
    x = R @ np.array([0.99, -0.99, 0.5])
    assert r.contains(x) and np.isclose(r.volume(), 8)
    assert not r.contains(R @ np.array([1.01, 0, 0]))
    # non invertible map: projection onto the plane z = 0
    pr = np.diag([1., 1., 0.]) @ c
    assert pr.vertices.shape[1] == 4 and np.isclose(pr.volume(), 0)


def test_intersection_and_reduce():
    p = _cube(1) & _cube(1, c=[1, 1, 1]) & _cube(5)
    p.find_vertices()
    assert p.vertices.shape[1] == 8 and np.isclose(p.volume(), 1)
    assert p.H.shape[0] > 6
    p.reduce()
    assert p.H.shape[0] == 6 and p.contains(np.array([.5, .5, .5]))
    # intersection of V-polytopes
    rng = np.random.default_rng(5)
    a, b = Polytope(vertices=rng.random((3, 30))), Polytope(vertices=rng.random((3, 30)) + .3)
    i = a & b
    i.find_vertices()
    assert np.all(a.H @ i.vertices <= a.d + 1e-9) and np.all(b.H @ i.vertices <= b.d + 1e-9)


def test_flat_polytopes():
    # a square in the plane z = 1
    sq = Polytope.from_points(np.array([[0, 1, 1, 0, .5], [0, 0, 1, 1, .5], [1, 1, 1, 1, 1.]]))
    assert sq.vertices.shape[1] == 4 and len(sq.face_indices) == 2
    back = Polytope(H=sq.H, d=sq.d)
    back.find_vertices()
    assert back.vertices.shape[1] == 4 and np.allclose(back.vertices[2], 1)
    # flat + full dimensional
    assert np.isclose((sq + _cube(1)).volume(), 3 * 3 * 2)
    # a triangle in 3D given by inequalities: z = 0 as two opposite rows, plus a redundant row
    H = np.array([[0, 0, 1], [0, 0, -1], [-1, 0, 0], [0, -1, 0], [1, 1, 0], [1, 0, 0.]])
    d = np.array([0, 0, 0, 0, 1, 5.])
    V, faces = hspace_to_vertex(H, d)
    assert V.shape[1] == 3 and np.allclose(V[2], 0) and len(faces) == 1


def test_one_dimensional_and_empty():
    p = Polytope.from_points(np.array([[0., 3, 1]]))
    assert p.vertices.shape == (1, 2) and np.isclose(p.volume(), 3)
    q = Polytope(H=p.H, d=p.d)
    q.find_vertices()
    assert np.allclose(np.sort(q.vertices), [[0, 3]])
    e = _cube(1) & _cube(1, c=[3, 0, 0])
    try:
        e.find_vertices()
        assert False, "empty polytope should raise"
    except ValueError:
        pass


def test_velocity_polytope_of_a_planar_robot_in_3d():
    # rank deficient jacobian: the polytope is a polygon in the plane z = 0
    from pycapacity.robot import velocity_polytope
    J = np.vstack((np.random.default_rng(6).standard_normal((2, 3)), np.zeros((1, 3))))
    p = velocity_polytope(J, -np.ones(3), np.ones(3))
    assert p.vertices.shape[1] == 6 and np.allclose(p.vertices[2], 0)
    # same polygon as in 2D
    p2 = velocity_polytope(J[:2], -np.ones(3), np.ones(3))
    assert np.isclose(Polytope.from_points(p.vertices[:2]).volume(), p2.volume())
    # one dimensional task space
    H, d = hyper_plane_shift_method(np.array([[1., -2, 3]]), -np.ones(3), np.ones(3))
    assert np.allclose(np.sort(H.ravel()), [-1, 1]) and np.allclose(d.ravel(), [6, 6])
