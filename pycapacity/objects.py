"""
Overview
---------

There two  genertic classes implemented in this module:

* `Polytope <#pycapacity\\.objects\\.Polytope>`_: A generic class representing a polytope with different representations (vertex, half-plane, face)
* `Ellipsoid <#pycapacity\\.objects\\.Ellipsoid>`_: A generic class representing an ellipsoid with a list of radii and rotation matrix
"""

from pycapacity.algorithms import *
from pycapacity.algorithms import _affine_hull
import pycapacity.algorithms as algorithms

class Polytope:
    """
    A generic class representing a polytope with different representations (vertex, half-plane, face)

    Vertex representation is a list of vertices of the polytope

    .. math::
        \\mathcal{H}\\!-\\!rep = \\{x \\in \\mathbb{R}^n | Hx \\leq d \\}

        
    Half-plane representation is a list of inequalities defining the polytope

    .. math::
        \\mathcal{V}\\!-\\!rep = \\{x_{v1},~ x_{v2},~ \\ldots, ~x_{vn} \\}

    Face representation is a list of triangles forming faces of the polytope, each triangle is represented as a list of tree vertices

    .. math::
        \\mathcal{F}\\!-\\!rep = \\{ [x_{v1},~ x_{v2}, ~x_{v2}],  ~ \\ldots , ~[x_{vi},~ x_{vj}, ~x_{vk}], \\ldots \\}


    :ivar vertices: vertex representation of the polytope
    :ivar H: half-plane representation of the polytope Hx<d - matrix H
    :ivar d: half-plane representation of the polytope Hx<d- vector d
    :ivar faces: face representation of the polytope - faces are represented as a list of triangulated vertices
    :ivar face_indices: face representation of the polytope - faces are represented as a list of indices of vertices


    Polytope object implements the following operators:

    - ``+`` : minkowski sum of two polytopes (``p1 + p2``) or translation by a vector (``p + x``)
    - ``-`` : translation by a vector (``p - x``)
    - ``*`` : scaling by a scalar (``2 * p``)
    - ``@`` : linear image of the polytope by a matrix (``R @ p``)
    - ``&`` : intersection of two polytopes

    and the methods ``contains(points)``, ``volume()``, ``reduce()`` (minimal representations),
    ``chebyshev_ball()`` and ``Polytope.from_points(points)`` (convex hull of a point cloud).

    Examples:
        >>> from pycapacity.objects import *
        >>> import numpy as np
        >>> # create a polytope object
        >>> p = Polytope(vertices=np.random.rand(3,10))
        >>> # find half-plane representation of the polytope
        >>> p.find_halfplanes()
        >>> # find face representation of the polytope
        >>> p.find_faces()
        >>> # find vertex representation of the polytope
        >>> p.find_vertices()
        >>> # create another polytope object
        >>> p1 = Polytope(vertices=np.random.rand(3,10))
        >>> # minkowski sum of two polytopes
        >>> p_sum = p + p1
        >>> # intersection of two polytopes
        >>> p_int = p & p1


    Additionally for robot's force polytopes will have additional attributes:
    
    - **torque_vertices**: (if applicable) joint torques corresponding to the vertices of the polytope

    Additionally for human's force polytopes will have additional attributes:

    - **torque_vertices**: (if applicable) joint torques corresponding to the vertices of the polytope
    - **muscle_forces_vertices**: (if applicable) muscle forces corresponding to the vertices of the polytope

    Human's velocity polytopes will have additional attributes:

    - **dq_vertices**: (if applicable) joint velocities corresponding to the vertices of the polytope
    - **dl_vert**: (if applicable) muscle elongation velocities corresponding to the vertices of the polytope
    """
    
    # numpy arrays defer to the operators of the polytope (R @ p, a * p)
    __array_ufunc__ = None

    def __init__(self, vertices=None,faces=None,face_indices=None,H=None,d=None):
        """
        A constructor of the polytope object

        Args:
            vertices (np.array): vertices of the polytope (optional)
            faces (list): list of triangulated faces of the polytope (optional)
            face_indices (list): list of indices of vertices of the polytope (optional)
            H (np.array): half-plane representation of the polytope Hx<d - matrix H (optional)
            d (np.array): half-plane representation of the polytope Hx<d- vector d (optional)

        """
        self.vertices = vertices
        self.faces = faces
        self.face_indices = face_indices
        if H is not None and d is not None:
            self.H = H
            self.d = d.reshape(-1,1)
        else:
            self.H = None
            self.d = None
    
    def find_vertices(self):
        """
        A function calculating the vertex representation of the polytope from the half-plane representation

        """
        if self.H is not None and self.d is not None:
            # finding vertices of the polytope from the half-plane representation
            self.vertices, self.face_indices = hspace_to_vertex(self.H,self.d)
        else:
            print("No half-plane representation of the polytope is available")

    def find_halfplanes(self):
        """
        A function calculating the half-plane representation of the polytope from the vertex representation
        """
        if self.vertices is not None:
            self.H, self.d = vertex_to_hspace(self.vertices)
        else:
            print("No vertex representation of the polytope is available")


    def find_faces(self):
        """
        A function calculating the face representation of the polytope from the vertex representation
        """
        if self.vertices is None:
            print("No vertex representation of the polytope is available - calculating it")
            self.find_vertices()
            
        if self.face_indices is not None:
            self.faces = face_index_to_vertex(self.vertices,self.face_indices)
        else:
            self.face_indices = vertex_to_faces(self.vertices)
            self.faces = face_index_to_vertex(self.vertices,self.face_indices)

    def find_from_point_cloud(self, points):
        """
        A function updating the polytope object from a point cloud it calculates the vertex and half-plane representation of the polytope. 
        
        Note:
            The polytope will be constructed as a convex hull of the point cloud. One convex hull is computed:
            the vertices are the extreme points of the cloud, the half-plane representation has one
            inequality per facet and the faces are triangulated (see :func:`pycapacity.algorithms.convex_hull_representations`).

        Args:
            points (np.array): an array of points forming a point cloud 
        """
        self.vertices, self.H, self.d, self.face_indices = convex_hull_representations(points)
        self.faces = None

    @classmethod
    def from_points(cls, points):
        """
        Polytope given as the convex hull of a point cloud (vertices, half-planes and face indices are computed)

        Args:
            points (np.array): points as columns (dimension x number of points)

        Returns:
            Polytope: the convex hull of the points
        """
        p = cls()
        p.find_from_point_cloud(points)
        return p

    @property
    def dim(self):
        """dimension of the space the polytope lives in"""
        if self.vertices is not None:
            return np.atleast_2d(self.vertices).shape[0]
        if self.H is not None:
            return self.H.shape[1]
        return None

    def __repr__(self):
        nv = None if self.vertices is None else np.atleast_2d(self.vertices).shape[1]
        nh = None if self.H is None else self.H.shape[0]
        return "Polytope(dim={}, vertices={}, half-planes={})".format(self.dim, nv, nh)

    def _ensure_vertices(self):
        if self.vertices is None:
            self.find_vertices()
        if self.vertices is None:
            raise ValueError("the polytope has neither a vertex nor a half-plane representation")
        return np.atleast_2d(self.vertices)

    def _ensure_halfplanes(self):
        if self.H is None or self.d is None:
            self.find_halfplanes()
        if self.H is None:
            raise ValueError("the polytope has neither a vertex nor a half-plane representation")
        return self.H, self.d.reshape(-1, 1)

    def contains(self, points, tol=1e-9):
        """
        Check if points are inside the polytope (using the half-plane representation)

        Args:
            points (np.array): one point (vector) or points as columns (dimension x number of points)
            tol (float): tolerance on the inequalities (relative to the size of the polytope)

        Returns:
            bool or np.array of bool: True for the points inside the polytope
        """
        H, d = self._ensure_halfplanes()
        x = np.array(points, dtype=float)
        single = x.ndim == 1
        x = x.reshape(-1, 1) if single else x
        if x.shape[0] != H.shape[1]:
            raise ValueError("points must be given as columns: expected {} rows, got an array of shape {}"
                             .format(H.shape[1], x.shape))
        scale = max(1.0, float(np.max(np.abs(d))))
        inside = np.all(H @ x <= d + tol * scale, axis=0)
        return bool(inside[0]) if single else inside

    def volume(self):
        """
        Volume of the polytope (area in 2D, length in 1D, zero if the polytope is flat)

        Returns:
            float: volume of the polytope
        """
        V = self._ensure_vertices()
        if V.shape[0] == 1:
            return float(np.ptp(V))
        _, U, _ = _affine_hull(V)
        if U.shape[1] < V.shape[0]:
            return 0.0
        return float(ConvexHull(V.T).volume)

    def reduce(self):
        """
        Make the representations of the polytope minimal: only the extreme points as vertices,
        one inequality per facet (the redundant inequalities, for example after an intersection, are removed),
        and the corresponding triangulated faces.

        Returns:
            Polytope: the polytope itself (for chaining)
        """
        V = self._ensure_vertices()
        self.find_from_point_cloud(V)
        return self

    # minkowski sum of two polytopes (or translation by a vector)
    def __add__(self, p):
        """
        Minkowski sum of two polytopes ``p1 + p2``, or translation of the polytope by a vector ``p + x``.

        The sum is computed from the vertices of both polytopes, as the convex hull of their pairwise sums
        (see :func:`pycapacity.algorithms.minkowski_sum_vertices`); the result has its vertices, half-plane
        representation and face indices.
        """
        if isinstance(p, Polytope):
            V = minkowski_sum_vertices(self._ensure_vertices(), p._ensure_vertices())
            return Polytope.from_points(V)
        if np.isscalar(p) and p == 0:  # sum([p1, p2, ...]) starts from 0
            return self
        x = np.array(p, dtype=float).reshape(-1, 1)
        if x.shape[0] != self.dim:
            raise ValueError("cannot add a vector of size {} to a polytope of dimension {}".format(x.shape[0], self.dim))
        P = Polytope(vertices=None if self.vertices is None else np.atleast_2d(self.vertices) + x,
                     face_indices=self.face_indices,
                     H=self.H, d=None if self.d is None else self.d.reshape(-1, 1) + self.H @ x)
        return P

    __radd__ = __add__

    def __sub__(self, x):
        """translation of the polytope by ``-x``"""
        if isinstance(x, Polytope):
            raise TypeError("p1 - p2 is not defined: use p1 + (-1)*p2 for the Minkowski sum with the reflected polytope")
        return self + (-np.array(x, dtype=float))

    def __rmul__(self, a):
        """scaling of the polytope ``a * p`` (by a scalar ``a``)"""
        if not np.isscalar(a):
            return NotImplemented
        if a == 0:
            return Polytope.from_points(np.zeros((self.dim, 1)))
        V = None if self.vertices is None else a * np.atleast_2d(self.vertices)
        if self.H is not None:
            s = np.sign(a)
            return Polytope(vertices=V, face_indices=self.face_indices, H=s * self.H, d=abs(a) * self.d.reshape(-1, 1))
        return Polytope(vertices=V, face_indices=self.face_indices)

    __mul__ = __rmul__

    def __rmatmul__(self, A):
        """
        Linear image ``A @ p = {A x | x in p}`` of the polytope, for example a change of frame ``R @ p``.

        For an invertible square matrix the half-plane representation is transformed as well
        (``H A^{-1} y <= d``), otherwise it is computed from the vertices.
        """
        A = np.atleast_2d(np.array(A, dtype=float))
        V = A @ self._ensure_vertices()
        if A.shape[0] == A.shape[1] and self.H is not None:
            try:
                Ainv = np.linalg.inv(A)
                if np.linalg.cond(A) < 1e12:
                    return Polytope(vertices=V, face_indices=self.face_indices, H=self.H @ Ainv, d=self.d)
            except np.linalg.LinAlgError:
                pass
        return Polytope.from_points(V)

    # intersecting two polytopes
    def __and__(self, p):
        """
        Intersection of two polytopes ``p1 & p2``: the half-plane representations are stacked
        (duplicated rows removed). The vertices are computed when needed (``find_vertices``, plotting);
        use ``reduce()`` to remove the redundant inequalities.
        """
        H1, d1 = self._ensure_halfplanes()
        H2, d2 = p._ensure_halfplanes()
        H_int, d_int = algorithms._unique_rows(np.vstack((H1, H2)), np.vstack((d1, d2)), tol=1e-12)
        return Polytope(H=H_int,d=d_int)

    # implement chebyshev ball
    def chebyshev_ball(self):
        """
        Function calculating the Chebyshev ball of the polytope, the largest ball that can be inscribed in the polytope. 
        The function calculates the center and radius of the ball and returns an ellipsoid object representing the Chebyshev ball of the polytope

        Th function uses one Linear Programming problem to find the Chebyshev ball of the polytope.
        See also: https://docs.scipy.org/doc/scipy/reference/generated/scipy.spatial.HalfspaceIntersection.html#r9b902253b317-1

        Returns:
            Ellipsoid(Ellipsoid): an ellipsoid object representing the Chebyshev ball of the polytope
        
        """
        if self.H is None or self.d is None:
            self.find_halfplanes()
        center, radius = chebyshev_ball(self.H,self.d.reshape(-1,1))
        return Ellipsoid(radii=np.ones(self.H.shape[1],)*radius,rotation=np.eye(self.H.shape[1]), center=center)


class Ellipsoid:
    """
    A generic class representing an ellipsoid with a list of radii and rotation matrix, where 
    every column of the rotation matrix is a vector of the ellipsoid's axes

    .. math::
        \\mathcal E = \\{x ~|~ x^T R^T W R x \\leq 1 \\}

    where :math:`W = diag(r_1^{-2}, r_2^{-2}, \\ldots, r_n^{-2})` and :math:`r_i` are radii of the ellipsoid, while :math:`R` is the rotation matrix
    

    :ivar center: ellipsoid center
    :ivar radii: radii of the ellipsoid
    :ivar rotation: rotation of the ellipsoid SO3 matrix
    """

    def __init__(self, radii=None, rotation=None, center=None):
        self.radii = radii
        self.rotation = rotation
        self.center = center