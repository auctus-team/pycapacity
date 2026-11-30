"""
Overview
---------

There are three main polytope evaluation algorithms implemented:

* `hyper_plane_shift_method <#pycapacity\.algorithms\.hyper_plane_shift_method>`_: Hyper plane shifting method implementation used to find half-space representation of problems of a form 

.. math:: P = \{x~ |~ y = Ax,\quad x_{min} <= x <= x_{max}\}

* `vertex_enumeration_vepoli2  <#pycapacity\.algorithms\.vertex_enumeration_vepoli2>`_: Efficient vertex enumeration algorithm for a problem of a form: 

.. math:: P = \{x~ |~ Ax = b,\quad b_{min} \leq b \leq b_{max}\}

* `iterative_convex_hull_method <#pycapacity\.algorithms\.iterative_convex_hull_method>`_: A function calculating the polytopes given by the equations form: 

.. math:: P = \{x~ |~ Ax = By,\quad y_{min} \leq y \leq y_{max}\}

Additionally this module implements different helping functions to half-plane and vertex representation manipulations of the polytopes:

* `hspace_to_vertex <#pycapacity\.algorithms\.hspace_to_vertex>`_: Function transforming H-representation to V-representation
* `vertex_to_hspace <#pycapacity\.algorithms\.vertex_to_hspace>`_: Function transforming V-representation to H-representation
* `vertex_to_faces <#pycapacity\.algorithms\.vertex_to_faces>`_: Helping function transforming vertices of the polytope to a triangulated faces
* `convex_hull_representations <#pycapacity\.algorithms\.convex_hull_representations>`_: Vertices, half-spaces and faces of the convex hull of a point cloud (one Qhull call)
* `minkowski_sum_vertices <#pycapacity\.algorithms\.minkowski_sum_vertices>`_: Vertices of the Minkowski sum of two polytopes

"""

import os
import numpy as np
import itertools
from scipy.spatial import ConvexHull, HalfspaceIntersection

# Optional compiled backend (package ``pycapacity-cpp``). When it is installed,
# hyper_plane_shift_method, vertex_enumeration_vepoli2 and
# iterative_convex_hull_method run in C++ (same inputs, same outputs).
# Select the backend with set_backend() or the PYCAPACITY_BACKEND environment
# variable: "auto" (default, C++ if installed), "cpp" or "python".
try:
    import pycapacity_cpp as _cpp
except ImportError:  # pragma: no cover
    _cpp = None
_backend = os.environ.get("PYCAPACITY_BACKEND", "auto").lower()


def set_backend(name):
    """
    Select the implementation of the polytope algorithms.

    Args:
        name: ``"auto"`` (C++ if ``pycapacity-cpp`` is installed, otherwise
            Python), ``"cpp"`` or ``"python"``

    :raises ValueError: if the name is unknown
    :raises ImportError: if ``"cpp"`` is requested but ``pycapacity-cpp`` is
        not installed
    """
    global _backend
    name = str(name).lower()
    if name not in ("auto", "cpp", "python"):
        raise ValueError("backend must be 'auto', 'cpp' or 'python'")
    if name == "cpp" and _cpp is None:
        raise ImportError("the C++ backend needs the pycapacity-cpp package")
    _backend = name


def get_backend():
    """Name of the implementation currently in use: ``"cpp"`` or ``"python"``."""
    return "cpp" if _cpp_active() else "python"


def _cpp_active():
    return _cpp is not None and _backend in ("auto", "cpp")
from cvxopt import matrix
import cvxopt.glpk


def iterative_convex_hull_method(A, B, y_min, y_max, tol, P = None, bias = None,  G_in = None, h_in = None, G_eq = None, h_eq = None, max_iter=1000, verbose=False):
    """
    A function calculating the polytopes of achievable x for equations form:

    .. math:: P_x = \{x~ |~ Ax = By,\quad y_{min} \leq y \leq y_{max}\}

    (optionally - additional projection matrix)

    .. math:: P_x = \{x~ |~Pz = x,~~ Az = By,\quad y_{min} \leq y \leq y_{max}\}

    (optionally - additional bias :math:`b`)

    .. math:: P_x = \{x~ |~Ax = By - b, \quad y_{min} \leq y \leq y_{max}\}

    (optionally - additional inequality constaints)

    .. math:: G_{in} y \leq h_{in}    
    
    (optionally - additional equality constaints)

    .. math:: G_{eq} y = h_{eq}

    Finally, the most general equation supported is

    .. math:: P_x = \{x~ |~Pz = x,~~ Az = By,~~ G_{in} y \leq h_{in} ,~~ G_{eq} y = h_{eq}, ~~ y_{min} \leq y \leq y_{max}\}

    Note:
        On-line feasible wrench polytope evaluation based on human musculoskeletal models: an iterative convex hull method
        A.Skuric,V.Padois,N.Rezzoug,D.Daney 

    Args:
        A: matrix
        B: matrix
        y_min: minimal values
        y_max: maximal values
        tol: tolerance for the polytope calculation
        P: an additional projection matrix 
        bias: bias in the intermediate space: :math:`Ax = By - b` (e.g. the gravity torque for :math:`J^Tf = NF - \tau_g`)
        G_in: matrix - inegality constraint G_in y < h_in
        h_in: vector - inegality constraint G_in y < h_in
        G_eq: matrix - equality constraint G_eq y = h_eq
        h_eq: vector - equality constraint G_eq y = h_eq
        max_iter: maximum number of iterations (number of linera programmes solved) - default 1000
        verbose: verbose program output - showing execution warnings - default False
    
    Returns
    ---------
        x_vert(list):  
            list of vertices
        H(list):  
            matrix of half-space representation `Hx<d`
        d(list): 
            vector of half-space representation `Hx<d`
        faces(list):   
            list of vertex indexes forming polytope faces  
        y_vert(list):
            list of y values producing x_vert
        z_vert(list):
            list of the values :math:`By + b` for the vertices (``y_vert``)
        
            
    :raises ValueError: if the dimensions of the input matrices are not valid
    :raises ValueError: if the limits dimensions are not valid
    :raises ValueError: if the limits min and max are not valid
    :raises ValueError: if the inequality/equality constraints dimensions are not valid
    :raises ValueError: if the the projection matrix dimensions are not valid
    
    """
    if _cpp_active():
        out = _cpp.iterative_convex_hull_method(
            A, B, y_min, y_max, tol, P=P, bias=bias, G_in=G_in, h_in=h_in,
            G_eq=G_eq, h_eq=h_eq, max_iter=max_iter, verbose=verbose)
        if out[0].shape[0] == 1:  # 1D output: same shapes as below
            return (out[0], out[1].reshape(-1, 1), out[2].reshape(-1, 1),
                    [], out[4], out[5])
        return out

    # svd of jacobian
    n, m = A.shape
    nB,L = B.shape
    #L = len(y_min)
    if n != nB:
        raise ValueError('ICHM: Matrix A and B must have same number fo rows. In your case A: {}, B: {} '.format(A.shape,B.shape))

    if m > n or n > L :
        raise ValueError('ICHM: Matrix A and B dimensions must be colB >= rowB = rowA >= colA. In your case A: {}, B: {} '.format(A.shape,B.shape))

    if L!= len(y_max) or L!= len(y_min):
        raise ValueError('ICHM: Limits dimensios are not valid, should have {:d} entries. In your case y_min:{} and y_max:{}'.format(L,len(y_min),len(y_max)))


    y_min = np.array(y_min).reshape((-1,))
    y_max = np.array(y_max).reshape((-1,))

    if np.min(y_max - y_min) < 0:
        raise ValueError('ICHM: Limits not valid, minimal value is higher than maximal value.')

    u, s, v = np.linalg.svd(A.T)
    r = len(s)
    V1 = np.array(v.transpose()[:,:r])
    V2 = np.array(v.transpose()[:,r:])

    # if bias not defiend set it to zero
    if bias is None:
        bias = np.zeros((n,1))  
    else:
        bias = np.array(bias).reshape((n,1))  
    
    # optimisation setup
    if n > m:
        # for redundant case
        M = np.linalg.pinv(A).dot(B)
        x_bias = -np.linalg.pinv(A).dot(bias)
        # - intersection with the image of the J^T 
        Aeq = matrix(V2.T.dot(B)) 
        beq = matrix(V2.T.dot(bias))
        # for 1d jacobian case
        if m == 1:
            u = np.array([[1]])
    else:
        # for non redundant case 
        M = np.linalg.pinv(A).dot(B)
        x_bias = -np.linalg.pinv(A).dot(bias)
        # - no need to intersect with the image of J^T
        Aeq = None
        beq = None
        # for the case when A is an identity matrix
        if m == n and np.all(np.equal(A,np.identity(n))):
            # use u vector of the B instead of A
            u, sn, vn = np.linalg.svd(B)
        # for 1d jacobian case
        if m == 1:
            u = np.array([[1]])

    # if optional projection defined
    if P is not None:
        # check the size
        nP, mP = P.shape
        if mP != m or nP > mP:
            raise ValueError('ICHM: Matrix P dimensions error - (rows,cols) = P.shape should be: rows > cols and cols = {:d}. In your case P.shape = {}.'.format(m,P.shape))
        M = P.dot(M)
        x_bias = P.dot(x_bias)
        u = P.dot(u)  

    if G_in is not None:
        # check the size
        nG, mG = G_in.shape
        h_in = np.array(h_in).reshape((-1,))
        if mG != L:
            raise ValueError('ICHM: Matrix G_in dimensions error - (rows,cols) = G_in.shape should be: col = {:d}. In your case G_in.shape = {}.'.format(L,G_in.shape))
        if nG != len(h_in):
            raise ValueError('ICHM: Vector h_in dimensions error - should have {:d} entries. In your case h_in.shape = {}.'.format(nG,len(h_in)))    

        G = matrix(np.vstack((-np.identity(L),np.identity(L),G_in)))
        h = matrix(np.hstack((list(-np.array(y_min)),y_max, h_in)))
    else:
        G = matrix(np.vstack((-np.identity(L),np.identity(L))))
        h = matrix(np.hstack((list(-np.array(y_min)),y_max)))

    if G_eq is not None:
        # check the size
        nG, mG = G_eq.shape
        h_eq = np.array(h_eq).reshape((-1,1))
        if mG != L: 
            raise ValueError('Matrix G_in dimensions error - (rows,cols) = G_in.shape should be: col = {:d}. In your case Geq.shape = {}.'.format(L,G_eq.shape))
        if nG != len(h_eq):
            raise ValueError('Vector h_in dimensions error - should have {:d} entries. In your case h_eq.shape = {}.'.format(nG,len(h_eq)))    
        if Aeq is not None:
            Aeq = matrix(np.vstack((Aeq,G_eq)))
            beq = matrix(np.vstack((beq,h_eq)))
        else:
            Aeq = matrix(G_eq)
            beq = matrix(h_eq)

    #solvers.options['show_progress'] = False
    solvers_opt = ""#"glpk"
    #solvers.options['glpk'] = dict(msg_lev='GLP_MSG_OFF')
    # solvers_opt.options['solver'] = 'mosek' # 'glpk'

    linprog_count = 0

    solvers_opt={'tm_lim': 100000, 'msg_lev': 'GLP_MSG_OFF', 'it_lim':10000}

    y_vert, x_p = [],[]
    for i in range(m):
        linprog_count = linprog_count + 2
        c = matrix((u[:,i].T).dot(M))
        res = cvxopt.glpk.lp(c=-c,  A=Aeq, b=beq, G=G,h=h, options=solvers_opt)
        if res[1] is not None:
            y_vert = stack(y_vert, res[1],'h')
        res = cvxopt.glpk.lp(c=c,  A=Aeq, b=beq, G=G,h=h, options=solvers_opt)
        if res[1] is not None:
            y_vert = stack(y_vert, res[1],'h')
    x_p  = M.dot(y_vert) + x_bias
    z_vert = B.dot(y_vert) + bias

    # if one directin only
    if m == 1:
        return x_p, np.array([[1],[-1]]), np.array([[np.max(x_p)],[-np.min(x_p)]]), [], y_vert, z_vert


    try:
        hull = ConvexHull(x_p.T, incremental=True)
    except:
        if(verbose): print("ICHM: Convex hull issue at init - continuing with a QJ option!")
        try:
            hull = ConvexHull(x_p.T, incremental=True, qhull_options="QJ")
        except:
            if(verbose): print("ICHM: Search stopped prematurely - inital convex hull not found!")
            z_vert = B.dot(y_vert) + bias
            x_vert  = M.dot(y_vert) + x_bias
            return x_vert, [], [], [], [], []

    # dictionary of face normals
    face_final = {}
    # set when the incremental hull had to be rebuilt with the joggle (QJ)
    # option: the equations of an incrementally updated joggled hull can be
    # inconsistent, so the final hull is then recomputed from the points
    qj_used = False
    # set the initial max delta to some random value higher than the tolerance
    max_delta = tol*100 
    # iterate until the maxima
    # insteadl distance between the target and 
    # the aproximated polytope is under tol value
    while max_delta > tol and linprog_count <= max_iter:
        
        x_center = np.mean(x_p,axis=1)
        
        y_vert_new = []
        max_delta = 0
        for face, equation in zip(hull.simplices,hull.equations):
            
            # create a string index of the face 
            # this value is used as a hash map index
            # to store dyamically the faces that have been found as final
            # (the coefficients in their order: sorting them would make
            # facets with permuted normals collide)
            face_key = tuple(np.round(equation, 10))
            # check if this face (face index) has been found as final
            if face_key in face_final.keys():
                continue
            
            # update linprog counter
            linprog_count = linprog_count + 1

            # calculate the normal vector to the face
            face_normal = equation[:-1]

            # calculate the projection of the centroid on the normal of the face
            # to figure out the direction of the LP
            dir = np.mean(face_normal.dot(x_p[:,face[0]] - x_center)) > 0
            # use linear programming to find a vertex in the face_normal direciton
            c = matrix((face_normal).dot(M))
            if dir:
                res = cvxopt.glpk.lp(c=-c,  A=Aeq, b=beq, G=G,h=h, options=solvers_opt)
            else:
                res = cvxopt.glpk.lp(c=c,  A=Aeq, b=beq, G=G,h=h, options=solvers_opt)
                
            res = np.array(res[1])

            # vertex distance from the face
            distance = np.abs( face_normal.dot( M.dot(res) + x_bias) -face_normal.dot( x_p[:,face[0]] ))

            if distance > tol:
                # new vertex found
                y_vert_new = stack(y_vert_new, res, 'h')
            else:
                face_final[face_key] = 1
            
            if distance > max_delta:
                max_delta = distance

        if len(y_vert_new):
            x_p_new = M.dot(y_vert_new) + x_bias

            x_p  = stack(x_p, x_p_new,'h')
            y_vert = stack(y_vert, y_vert_new,'h')

            z_new = B.dot(y_vert_new) + bias
            z_vert = stack(z_vert, z_new,'h')

            try:
                hull.add_points(x_p_new.T)
            except:
                if(verbose): print("ICHM: Convex hull issue - continuing with a QJ option!")
                hull = ConvexHull(x_p.T, incremental=True, qhull_options="QJ")
                qj_used = True
            
        elif max_delta > tol: 
            if(verbose): print("ICHM: Search stopped prematurely - search stuck at precision: {}!".format(max_delta))
            # raise error here instead
            break 

    if linprog_count >= max_iter:
        if(verbose): print("ICHM: Max iteration number reached: {}".format(max_iter))

    if qj_used:
        try:
            hull = ConvexHull(hull.points)
        except Exception:
            if(verbose): print("ICHM: final hull recomputation failed - returning the joggled hull")

    return hull.points.T, hull.equations[:,:-1], -hull.equations[:,-1], hull.simplices, y_vert, z_vert


def hyper_plane_shift_method(A, x_min, x_max, tol = 1e-15):
    """
    Hyper plane shifting method implementation used to solve problems of a form:

    .. math:: P = \{y~ |~y = Ax, \quad x_{min} \leq x \leq x_{max}\}

    Note:
        *Gouttefarde M., Krut S. (2010) Characterization of Parallel Manipulator Available Wrench Set Facets. In: Lenarcic J., Stanisic M. (eds) Advances in Robot Kinematics: Motion in Man and Machine. Springer, Dordrecht*


    This algorithm can be used to calculate acceleration polytope, velocity polytoe and even 
    polytope of the joint achievable joint torques based on the muscle forces

    Args:
        A: projection matrix
        x_min: minimal values
        x_max: maximal values 
        
    Returns
    --------
        H(list):  
            matrix of half-space representation `Hx<d`
        d(list): 
            vector of half-space representation `Hx<d`

    
    :raises ValueError: if the limits are not of the same size as the projection matrix
    :raises ValueError: if the limits are not of the same size

    """
    if len(x_min) != len(x_max):
        raise ValueError("x_min and x_max must be of the same size {} != {}".format(len(x_min),len(x_max)))
    A = np.atleast_2d(np.asarray(A, dtype=float))
    # rank deficient A (e.g. the velocity polytope of a planar robot seen in
    # 3D): the polytope is flat, so the method is applied in the column space
    # of A and the equalities of the orthogonal complement are added
    U_a, s_a, _ = np.linalg.svd(A, full_matrices=True)
    r_a = int(np.sum(s_a > 1e-10 * s_a[0])) if s_a.size and s_a[0] > 0 else 0
    if r_a < A.shape[0] or A.shape[0] == 1:
        lo = np.minimum(np.reshape(x_min, -1), np.reshape(x_max, -1))
        hi = np.maximum(np.reshape(x_min, -1), np.reshape(x_max, -1))
        Ur, W = U_a[:, :r_a], U_a[:, r_a:]
        if r_a == 0:
            Hr, dr = np.zeros((0, 0)), np.zeros((0, 1))
        elif r_a == 1:
            a = (Ur.T @ A).reshape(-1)
            Hr = np.array([[1.0], [-1.0]])
            dr = np.array([[np.sum(np.maximum(a * lo, a * hi))], [-np.sum(np.minimum(a * lo, a * hi))]])
        else:
            Hr, dr = hyper_plane_shift_method(Ur.T @ A, x_min, x_max, tol)
        H = np.vstack((Hr @ Ur.T, W.T, -W.T)) if r_a else np.vstack((W.T, -W.T))
        d = np.vstack((np.reshape(dr, (-1, 1)), np.zeros((2 * W.shape[1], 1))))
        return H, d

    if _cpp_active():
        H, d = _cpp.hyper_plane_shift_method(np.asarray(A, dtype=float), x_min, x_max)
        return H, d.reshape(-1, 1)


    H = []
    d = []

    # check if the limits are the same size
    if len(x_min) != len(x_max):
        raise ValueError("x_min and x_max must be of the same size {} != {}".format(len(x_min),len(x_max)))
    # check if the limits are the same size as the projection matrix
    if len(x_min) != A.shape[1]:
        raise ValueError("x_min and x_max must be of the same size as the projection matrix {} != {}".format(len(x_min),A.shape[1]))
    

    x_min = np.array(x_min).reshape((-1,1))
    x_max = np.array(x_max).reshape((-1,1))
    A = np.array(A)
    # Combination of n x n-1 columns of A
    #C = nchoosek(1:size(A,2),size(A,1)-1)
    C = np.array(list(itertools.combinations(range(A.shape[1]),A.shape[0]-1)))
    for comb in C:
        W = A[:,comb]
        U,S,V = np.linalg.svd(W.T)
        if ( A.shape[0] - np.linalg.matrix_rank(W) ) == 1 :
            c = V[-1,:]
            
            # Check for redundant constraint
            if len(H) :
                #diff = min(vecnorm(H - c,2,2))
                diff = np.min(np.linalg.norm(H-c,axis=1))
                if diff < tol:
                    c_exists = True
                else:
                    c_exists = False
            else: 
                c_exists = False

            # Compute offsets    
            if not c_exists :   
                I = c.dot(A)
                I_positive = np.where(I > 0)[0]
                I_negative = np.where(I < 0)[0]    
                d_positive = I[I_positive].dot(np.max([x_min[I_positive],x_max[I_positive]],0)) + I[I_negative].dot(np.min([x_min[I_negative],x_max[I_negative]],0))
                d_negative = -I[I_negative].dot(np.max([x_min[I_negative],x_max[I_negative]],0)) - I[I_positive].dot(np.min([x_min[I_positive],x_max[I_positive]],0))
                # Append constraints
                H = stack(H, c)
                H = stack(H, -c)
                d = stack(d, [d_positive, d_negative])

    return H, np.reshape(d, (-1, 1))

# maximal end effector force
def vertex_enumeration_vepoli2(A, b_max, b_min, b_bias = None):
    """
    Efficient vertex enumeration algorithm for a problem of a form:
    
    .. math:: P = \{x~ |~Ax = b, \quad b_{min} \leq b \leq b_{max}\}

    Optional (bias :math:`b_{bias}` can be added): 
    
    .. math:: P = \{x~ |~Ax = b - b_{bias}, \quad b_{min} \leq b \leq b_{max}\}

    Note:
        On-line force capability evaluation based on efficient polytope vertex search
        by A. Skuric, V. Padois, D. Daney

    Args:
        A:      system matrix A
        b_max:  maximal b 
        b_min:  minimal b  
        b_bias: b bias vector ( offset from 0 )

    Returns
    --------
        x_vertex(list): vertices of the polytope
        b_vartex(list): b values producing x_vertex

    :raises ValueError: if the A matrix dimensions are not valid  
    :raises ValueError: if the b_min and b_max are not of the same size as the A matrix
    :raises ValueError: if the b_bias is not of the same size as the A matrix

    """ 
    if _cpp_active():
        return _cpp.vertex_enumeration_vepoli2(A, b_max, b_min, b_bias)

    # Size calculation
    n, m = A.shape
    if m > n:
        raise ValueError('Matrix dimensions must be n >= m.  In your case n:'+str(n)+' m:'+str(m))

    if n!= len(b_max) or n!= len(b_min):
        raise ValueError('Limits dimensios are not valid, should have {:d} entries. In your case b_min:{} and b_max:{}'.format(n,len(b_min),len(b_max)))

    b_min = np.array(b_min).reshape(n,1)
    b_max = np.array(b_max).reshape(n,1)
    # if b_bias not specified
    if b_bias is None:
        b_bias = np.zeros((n,1))
    elif n!= len(b_bias) :
        raise ValueError('Bias dimensios are not valid, should have {:d} entries. In your case b_bias:{}'.format(n,len(b_bias)))
    else :
        b_bias = np.array(b_bias).reshape(n,1)

    # calculate svd
    U, S, V = np.linalg.svd(A.T)
    r = np.linalg.matrix_rank(A.T)
    V1 = np.array(V.transpose()[:,:m])
    V2 = np.array(V.transpose()[:,m:])

    # A matrix pseudo inverse
    A_inv = np.linalg.pinv(A)

    # matrix of axis vectors - for polytope search
    T_vec = np.diagflat(b_max-b_min)
    T_min = np.tile(b_min - b_bias,(1,2**m))
    b_max_bias = b_max - b_bias

    # all the face origin vector combiantions
    fixed_vectors_combinations = np.array(list(itertools.combinations(range(n),m)))
    permutations = np.array(list(itertools.product([0, 1], repeat=m))).T

    x_vertex = []
    b_vertex = []
    # A loop to go through all pairs of adjacent vertices
    for fixed_vectors in fixed_vectors_combinations:
        # find all n-m face vector indexes
        face_vectors = np.delete(range(n), fixed_vectors) 

        S = T_min.copy()
        for i in range(m): S[fixed_vectors[i], permutations[i] > 0] = b_max_bias[fixed_vectors[i]]
        S_v2 = V2.transpose().dot(S)

        # vectors to be used
        T = T_vec[:,face_vectors]
        # project the face vectors to the null space of the matrix A (using the V2)
        Z = V2.transpose().dot(-T)

        # figure out if some solutions can be discarded
        Z_min = Z.copy()
        Z_min[Z_min > 0] = 0
        Z_max = Z.copy()
        Z_max[Z_max < 0] = 0
        S_min = Z_min.dot(np.ones((n-m,1)))
        S_max = Z_max.dot(np.ones((n-m,1)))
        to_reject = np.any(S_v2 - S_min < - 10**-7, axis=0) + np.any(S_v2 - S_max > 10**-7, axis=0)
        if np.all(to_reject): # all should be discarded
            continue

        # remove the unfeasible solutions
        S = S[:,~to_reject]
        # project the fixed vectors to the null space of the matrix A (using the V2)
        S_v2 = V2.transpose().dot(S)
        
        # invert the matrix Z
        Z_inv = np.linalg.pinv(Z)
                                
        # calculate the solution of the x for each face
        X = Z_inv.dot(S_v2)
        # check if inverse correct - all error 0
        b_err = np.any( abs(S_v2 - Z.dot(X)) > 10**-7, axis=0) 
        # remove the solutions that are not in polytope 
        to_remove = (np.any(X < -10**-7, axis=0) + np.any(X - 1 > 10**-7 , axis=0)) + b_err
        X= X[:, ~to_remove]
        S= S[:, ~to_remove]
        if len(b_vertex) == 0:
            b_vertex =  S+T.dot(X)
        # add b vertex - corresponding to the x vertex
        b_vertex = np.hstack((b_vertex, S+T.dot(X)))
    
    # only unique vertices
    b_vertex = np.unique(np.around(b_vertex,7), axis=1)
    # calculate the forces based on the vertex torques
    x_vertex = A_inv.dot( b_vertex )
    return x_vertex, b_vertex

def chebyshev_center(A,b):
    """
    Calculating chebyshev center of a polytope given the half-space representation

    https://pageperso.lis-lab.fr/~francois.denis/IAAM1/scipy-html-1.0.0/generated/scipy.spatial.HalfspaceIntersection.html

    Args:
        A(list):  
            matrix of half-space representation `Ax<b`
        b(list): 
            vector of half-space representation `Ax<b`
    Returns:
        center(array): returns a chebyshev center of the polytope
    """
    # calculate the chebyshev ball
    c, r = chebyshev_ball(A,b)
    return c

def chebyshev_ball(A,b):
    """
    Calculating chebyshev ball of a polytope given the half-space representation

    https://docs.scipy.org/doc/scipy/reference/generated/scipy.spatial.HalfspaceIntersection.html#r9b902253b317-1

    Args:
        A(list):
            matrix of half-space representation `Ax<b`
        b(list):
            vector of half-space representation `Ax<b`
    Returns:
        center(array): returns a chebyshev center of the polytope
        radius(float): returns a chebyshev radius of the polytope

    Raises:
        ValueError: if the polytope is empty
    """
    A = np.atleast_2d(np.array(A, dtype=float))
    b = np.array(b, dtype=float).reshape(-1, 1)
    # calculating chebyshev center
    norm_vector = np.reshape(np.linalg.norm(A, axis=1), (A.shape[0], 1))
    c = np.zeros((A.shape[1] + 1,))
    c[-1] = -1
    G = matrix(np.hstack((A, norm_vector)))
    h = matrix(b)
    solvers_opt={'tm_lim': 100000, 'msg_lev': 'GLP_MSG_OFF', 'it_lim':10000}
    res = cvxopt.glpk.lp(c=c,  G=G, h=h, options=solvers_opt)
    if res[1] is None:
        raise ValueError("chebyshev_ball: the polytope is empty or unbounded (LP status: {})".format(res[0]))
    return np.array(res[1][:-1]).reshape((-1,)), np.array(res[1][-1]).reshape((-1,))


# ---------------------------------------------------------------------------
# conversions between the representations
# ---------------------------------------------------------------------------
# relative tolerance used to decide that a set of points (or of half-spaces)
# is flat, and to merge identical facets
_FLAT_TOL = 1e-9


def _unique_rows(H, d, tol=1e-6, points=None):
    """Merge the (nearly) identical rows of ``H x <= d``: the rows are
    normalised to unit norm and rows closer than ``tol`` (offsets relative to
    the largest one) are merged, keeping the first one. With ``points`` the
    offset of every kept row is the exact support value of the points (so
    the points stay inside). Keeps the order of the first occurrences."""
    if not len(H):
        return H, np.reshape(d, (-1, 1))
    from scipy.spatial import cKDTree
    from scipy.sparse import coo_matrix
    from scipy.sparse.csgraph import connected_components
    nrm = np.linalg.norm(H, axis=1)
    nrm[nrm == 0] = 1.0
    Hn, dn = H / nrm[:, None], np.reshape(d, -1) / nrm
    scale = max(1.0, float(np.max(np.abs(dn))))
    pairs = cKDTree(np.hstack((Hn, dn[:, None] / scale))).query_pairs(tol, output_type='ndarray')
    m = len(Hn)
    if len(pairs):
        G = coo_matrix((np.ones(len(pairs)), (pairs[:, 0], pairs[:, 1])), shape=(m, m))
        _, label = connected_components(G, directed=False)
        _, idx = np.unique(label, return_index=True)
        idx = np.sort(idx)
    else:
        idx = np.arange(m)
    Hn, dn = Hn[idx], dn[idx]
    if points is not None and len(idx) < m:
        dn = np.concatenate([np.max(Hn[i:i + 2000] @ points, axis=1)
                             for i in range(0, len(Hn), 2000)])
    return Hn, dn.reshape(-1, 1)


def _affine_hull(X, tol=_FLAT_TOL):
    """Affine hull of the columns of X: centre ``c``, orthonormal basis ``U``
    of the directions spanned and basis ``W`` of the orthogonal complement."""
    c = np.mean(X, axis=1, keepdims=True)
    # (full_matrices only when there are fewer points than dimensions:
    # U must be square, and V^T would be N x N)
    U, s, _ = np.linalg.svd(X - c, full_matrices=X.shape[1] < X.shape[0])
    r = int(np.sum(s > tol * s[0])) if s.size and s[0] > 0 else 0
    return c, U[:, :r], U[:, r:]


def _hull_in_subspace(Z):
    """Convex hull of the columns of Z (full dimensional, dim >= 1):
    vertex indices, ``H z <= d`` (merged facets) and the triangulated faces."""
    k = Z.shape[0]
    if k == 1:
        i_min, i_max = int(np.argmin(Z[0])), int(np.argmax(Z[0]))
        H = np.array([[1.0], [-1.0]])
        d = np.array([[Z[0, i_max]], [-Z[0, i_min]]])
        return np.array([i_min, i_max]), H, d, np.array([[i_min], [i_max]])
    try:
        hull = ConvexHull(Z.T)
    except Exception:  # noqa  (QhullError: precision issues)
        hull = ConvexHull(Z.T, qhull_options="QJ")
    # qhull triangulates the facets: the triangles of one facet share the
    # same hyperplane, so the duplicates are removed
    H, d = _unique_rows(hull.equations[:, :-1], -hull.equations[:, -1],
                        points=Z[:, hull.vertices])
    return hull.vertices, H, d, hull.simplices


def _hull_reps(X):
    """convex hull of the columns of X, any affine dimension: indices of the
    extreme points, ``H x <= d`` and the triangulated faces (indices into
    the columns of X)"""
    n = X.shape[0]
    c, U, W = _affine_hull(X)
    r = U.shape[1]
    if r == 0:  # a single point
        H = np.vstack((np.eye(n), -np.eye(n)))
        return np.array([0]), H, np.vstack((c, -c)), np.zeros((0, 1), dtype=int)
    if r == n:
        return _hull_in_subspace(X)
    Z = U.T @ (X - c)
    idx, Hr, dr, simplices = _hull_in_subspace(Z)
    # facets in the subspace, plus the equalities W^T x = W^T c
    H = np.vstack((Hr @ U.T, W.T, -W.T))
    d = np.vstack((dr + Hr @ U.T @ c, W.T @ c, -W.T @ c))
    if r == 2:  # a polygon: fan triangulation of its ordered vertices
        order = idx[order_index(Z[:, idx])]
        simplices = np.array([[order[0], order[i], order[i + 1]]
                              for i in range(1, len(order) - 1)], dtype=int)
    return idx, H, d, simplices


def convex_hull_representations(points):
    """
    Vertex, half-space and face representation of the convex hull of a point cloud,
    computed with one convex hull (Qhull).

    * the vertices are the extreme points only (no interior or boundary points),
    * the half-space representation has one row per facet (the triangles qhull returns for a facet are merged),
    * flat point clouds (lower dimensional polytopes, e.g. a polygon in 3D) are supported: their half-space representation contains the equality constraints of their affine hull as pairs of opposite inequalities.

    Args:
        points(array): points as columns (dimension x number of points)

    Returns
    -------
        vertices(array): extreme points (dimension x number of vertices)
        H(array): matrix of the half-space representation `Hx<d`
        d(array): vector of the half-space representation `Hx<d` (column)
        face_indices(array): triangulated faces as indices into ``vertices``

    Examples:
        >>> V, H, d, faces = convex_hull_representations(np.random.rand(3, 100))
    """
    X = np.atleast_2d(np.array(points, dtype=float))
    idx, H, d, simplices = _hull_reps(X)
    idx = np.asarray(idx)
    # re-index the faces to the extreme points
    remap = -np.ones(X.shape[1], dtype=int)
    remap[idx] = np.arange(len(idx))
    faces = remap[simplices] if len(simplices) else simplices
    if len(faces) and np.any(faces < 0):  # (QJ fallback only) keep valid faces
        faces = faces[np.all(faces >= 0, axis=1)]
    return X[:, idx], H, d, faces


def _implicit_equalities(H, d, tol=1e-7):
    """Rows of ``H x <= d`` that come in opposite pairs (``h x <= e`` and
    ``-h x <= -e``), i.e. equality constraints."""
    nrm = np.linalg.norm(H, axis=1)
    ok = nrm > 0
    Hn, dn = H[ok] / nrm[ok, None], d.reshape(-1)[ok] / nrm[ok]
    scale = max(1.0, float(np.max(np.abs(dn)))) if dn.size else 1.0
    M = np.hstack((Hn, dn[:, None] / scale))
    sq = np.sum(M**2, axis=1)
    eq = np.zeros(len(M), dtype=bool)
    for i in range(0, len(M), 1000):  # |M_i + M_j|^2 small: opposite rows
        D = sq[i:i + 1000, None] + sq[None, :] + 2 * M[i:i + 1000] @ M.T
        eq[i:i + 1000] = np.any(D < tol**2, axis=1)
    return Hn[eq], dn[eq]


def hspace_to_vertex(H,d):
    """
    From half-space representation to the vertex representation

    The polytope can be lower dimensional if its equality constraints are given as pairs of opposite inequalities
    (as returned by ``vertex_to_hspace`` for a flat point cloud). Redundant inequalities are allowed.

    Args:
        H(list):
            matrix of half-space representation `Hx<d`
        d(list):
            vector of half-space representation `Hx<d`
    Returns
    --------
        vertices(list)  : vertices of the polytope (each vertex once)
        face_indexes(list) : indexes of vertices forming triangulated faces of the polytope

    Raises:
        ValueError: if the polytope is empty
    """
    if not len(H):
        return None, None
    H = np.atleast_2d(np.array(H, dtype=float))
    d = np.array(d, dtype=float).reshape(-1, 1)
    n = H.shape[1]
    if n == 1:
        h, e = H[:, 0], d[:, 0]
        if np.any((h == 0) & (e < 0)):
            raise ValueError("hspace_to_vertex: the polytope is empty")
        hi = np.min(e[h > 0] / h[h > 0]) if np.any(h > 0) else np.inf
        lo = np.max(e[h < 0] / h[h < 0]) if np.any(h < 0) else -np.inf
        if not np.isfinite(lo) or not np.isfinite(hi):
            raise ValueError("hspace_to_vertex: the polytope is unbounded")
        if lo > hi + _FLAT_TOL * max(1.0, abs(lo), abs(hi)):
            raise ValueError("hspace_to_vertex: the polytope is empty")
        return np.array([[lo, hi]]), np.array([[0], [1]])

    # a feasible point strictly inside the polytope
    feasible_point, radius = chebyshev_ball(H, d)
    scale = max(1.0, float(np.max(np.abs(feasible_point))))
    if radius[0] <= _FLAT_TOL * scale:
        # no interior: look for equality constraints (pairs of opposite rows)
        # and solve the problem in the affine subspace they define
        E, e = _implicit_equalities(H, d)
        if not len(E):
            raise ValueError("hspace_to_vertex: the polytope is empty or has no interior")
        x0 = np.linalg.lstsq(E, e, rcond=None)[0].reshape(-1, 1)
        _, s, Vt = np.linalg.svd(E)
        rank = int(np.sum(s > _FLAT_TOL * s[0]))
        U = Vt[rank:].T  # basis of the null space of E
        if U.shape[1] == 0:
            return x0, np.zeros((0, 1), dtype=int)
        Hr, dr = H @ U, d - H @ x0
        keep = np.linalg.norm(Hr, axis=1) > _FLAT_TOL * np.linalg.norm(H, axis=1)
        if np.any(dr[~keep] < -1e-7 * scale):
            raise ValueError("hspace_to_vertex: the polytope is empty")
        if not np.any(keep):
            raise ValueError("hspace_to_vertex: the polytope is unbounded")
        Z, _ = hspace_to_vertex(Hr[keep], dr[keep])
        X = x0 + U @ Z
        _, _, _, faces = convex_hull_representations(X)
        return X, faces

    if n <= 3 and _cpp_active() and hasattr(_cpp._core, "halfspace_intersection"):
        ok, V, faces = _cpp._core.halfspace_intersection(H, d.reshape(-1), feasible_point)
        if ok:
            return V, faces

    hd_mat = np.hstack((H, -d))
    # calculate the convex hull
    try:
        hd = HalfspaceIntersection(hd_mat,feasible_point)
    except Exception:  # noqa  (QhullError)
        try:
            hd = HalfspaceIntersection(hd_mat,feasible_point,qhull_options='QJ')
        except Exception:  # noqa
            hd = HalfspaceIntersection(hd_mat,feasible_point,qhull_options='Q0')
    # a vertex where more than n half-spaces meet is found once per dual
    # facet: keep the extreme points only (one hull, also gives the faces)
    X = hd.intersections
    # (the same vertex once per triangle of its dual facet: remove the exact
    # duplicates first, they make the hull slow and can break it in 6D)
    s_x = max(1.0, float(np.max(np.abs(X))))
    _, first = np.unique(np.round(X / (1e-10 * s_x)), axis=0, return_index=True)
    X = X[np.sort(first)]
    try:
        hull = ConvexHull(X)
    except Exception:  # noqa
        vertices, _, _, faces = convex_hull_representations(X.T)
        return vertices, faces
    idx = hull.vertices
    if len(idx) == len(X):
        return X.T, hull.simplices
    remap = -np.ones(len(X), dtype=int)
    remap[idx] = np.arange(len(idx))
    return X[idx].T, remap[hull.simplices]


def vertex_to_hspace(vertex):
    """
    Function transforming vertices to half-space representation using a ConvexHull algorithm

    One inequality per facet of the convex hull (the triangles of a facet are merged), the points
    can be lower dimensional (then the equality constraints of their affine hull are included as
    pairs of opposite inequalities). See also :func:`convex_hull_representations`.

    Args:
        vertex(array):  list of vertices

    Returns
    -------
        H(list): matrix of half-space representation `Hx<d`
        d(list): vector of half-space representation `Hx<d`
    """
    _, H, d, _ = convex_hull_representations(vertex)
    return H, d


def vertex_to_faces(vertex):
    """
    Function grouping the vertices to faces using a ConvexHull algorithm


    Args:
        vertex(array):  list of vertices

    Returns:
        faces(array) : list of triangle faces with vertex indexes which form them
    """
    vertex = np.atleast_2d(np.array(vertex, dtype=float))
    if vertex.shape[0] == 1:
        faces = [0, 1]
    else:
        _, _, _, faces = _hull_reps(vertex)
    return faces


def _extreme_point_indices(X):
    """indices of the columns of X that are vertices of their convex hull"""
    return np.asarray(_hull_reps(X)[0])


def minkowski_sum_vertices(V1, V2, max_points=2000000):
    """
    Vertices of the Minkowski sum of two polytopes given by their vertices.

    Each vertex of the sum is the sum of a vertex of each polytope, so the sum is the convex hull of
    all the pairwise sums. When there are more than ``max_points`` sums they are processed in
    chunks, keeping only the extreme points of the previous chunks (bounded memory).

    Args:
        V1(array): vertices of the first polytope (dimension x N1)
        V2(array): vertices of the second polytope (dimension x N2)
        max_points(int): maximal number of points passed to one convex hull

    Returns:
        vertices(array): vertices of the sum (dimension x N)
    """
    V1 = np.atleast_2d(np.array(V1, dtype=float))
    V2 = np.atleast_2d(np.array(V2, dtype=float))
    if V1.shape[1] < V2.shape[1]:
        V1, V2 = V2, V1
    n, N2 = V2.shape
    step = max(1, int(max_points) // max(1, N2))
    keep = np.zeros((n, 0))
    for i in range(0, V1.shape[1], step):
        S = (V1[:, i:i + step, None] + V2[:, None, :]).reshape(n, -1)
        P = np.hstack((keep, S))
        keep = P[:, _extreme_point_indices(P)]
    return keep


def order_index(points):
    """
    Order clockwise 2D points

    Args:
        points:  matrix of 2D points

    Returns
        indexes(array) : ordered indexes
    """
    px = np.array(points[0,:]).ravel()
    py = np.array(points[1,:]).ravel()
    p_mean = np.array(np.mean(points,axis=1)).ravel()

    angles = np.arctan2( (py-p_mean[1]), (px-p_mean[0]))
    sort_index = np.argsort(angles)
    return sort_index

def face_index_to_vertex(vertices, indexes):
    """
    Helping function for transforming the list of faces with indexes to the vertices

    Args:
        vertices: list of vertices
        indexes: list of vertex indexes forming faces

    Returns:
        faces: list of faces composed of vertices

    """
    dim = min(np.array(vertices).shape)
    if dim == 2:
        v = vertices[:,np.unique(indexes.flatten())]
        return v[:,order_index(v)]
    else:
        return [vertices[:,face] for face in indexes]

def stack(A, B, dir='v'):
    """
    Helping function enabling vertical and horizontal stacking of numpy arrays
    """
    if A is None or not len(A):
        return B
    elif B is None or not len(B):
        return A
    elif dir == 'v':
        return  np.vstack((A, B))
    else:
        return  np.hstack((A, B))
        
def rotation_matrix_from_vectors(vec1, vec2):
    """ Find the rotation matrix that aligns vec1 to vec2
    
    See https://stackoverflow.com/questions/45142959/calculate-rotation-matrix-to-align-two-vectors-in-3d-space
    
    :param vec1: A 3d "source" vector
    :param vec2: A 3d "destination" vector
    :return mat: A transform matrix (3x3) which when applied to vec1, aligns it with vec2.
    """
    a, b = (vec1 / np.linalg.norm(vec1)).reshape(3), (vec2 / np.linalg.norm(vec2)).reshape(3)
    v = np.cross(a, b)
    c = np.dot(a, b)
    s = np.linalg.norm(v)
    if s < 1e-6:  # If vectors are nearly parallel, return identity matrix
        return np.eye(3)
    kmat = np.array([[0, -v[2], v[1]], [v[2], 0, -v[0]], [-v[1], v[0], 0]])
    rotation_matrix = np.eye(3) + kmat + kmat.dot(kmat) * ((1 - c) / (s ** 2))
    return rotation_matrix