"""Polytopes (mpt4py, the course toolbox): the maximal invariant set, the maximal robust
invariant set and the tube ingredients of the programming exercises."""

import numpy as np
from mpt4py import Polyhedron
from numpy.typing import ArrayLike
from scipy.optimize import linprog


def lp_max(c: ArrayLike, A: np.ndarray, b: np.ndarray) -> float:
    """max c^T x s.t. A x <= b (inf if unbounded)."""
    res = linprog(-np.asarray(c, float), A_ub=A, b_ub=b, bounds=(None, None), method="highs")
    if res.status == 3:
        return np.inf
    if res.status != 0:
        raise ValueError(f"LP failed: {res.message}")
    return -res.fun


def max_invariant_set(A_cl: np.ndarray, X: Polyhedron, max_iter: int = 500, tol: float = 1e-9) -> Polyhedron:
    """Maximal invariant set of x+ = A_cl x inside X: O_{i+1} = O_i ∩ pre(O_i) until
    pre(O_i) ⊇ O_i, checked with one LP per new row (exact stopping test)."""
    O = X
    F_new, f_new = X.A, X.b
    for _ in range(max_iter):
        F_pre = F_new @ A_cl
        cuts = [i for i in range(len(f_new)) if lp_max(F_pre[i], O.A, O.b) > f_new[i] + tol]
        if not cuts:
            O.minHrep()
            return O
        F_new, f_new = F_pre[cuts], f_new[cuts]
        O = Polyhedron.from_Hrep(np.vstack((O.A, F_new)), np.concatenate((O.b, f_new)))
    raise RuntimeError(f"maximal invariant set did not converge after {max_iter} iterations")


def max_robust_invariant_set(
    A_cl: np.ndarray, X: Polyhedron, W: Polyhedron, max_iter: int = 500, tol: float = 1e-9
) -> Polyhedron:
    """Maximal robust invariant set of x+ = A_cl x + w, w in W, inside X: the iteration of
    `max_invariant_set` with the robust pre-set {x : F A_cl x <= f - h_W(F)}."""
    O = X
    F_new, f_new = X.A, X.b
    for _ in range(max_iter):
        F_pre = F_new @ A_cl
        f_pre = np.array([f - lp_max(a, W.A, W.b) for a, f in zip(F_new, f_new)])
        cuts = [i for i in range(len(f_pre)) if lp_max(F_pre[i], O.A, O.b) > f_pre[i] + tol]
        if not cuts:
            O.minHrep()
            return O
        F_new, f_new = F_pre[cuts], f_pre[cuts]
        O = Polyhedron.from_Hrep(np.vstack((O.A, F_new)), np.concatenate((O.b, f_new)))
    raise RuntimeError(f"maximal robust invariant set did not converge after {max_iter} iterations")


def min_robust_invariant_support(A_cl: np.ndarray, W: Polyhedron, C: np.ndarray, tol: float = 1e-2) -> np.ndarray:
    """Support of the minimal robust invariant set F = W ⊕ A_cl W ⊕ A_cl^2 W ⊕ ... in the
    directions given by the rows of C: h_F(c) = sum_i h_W((A_cl^i)^T c), truncated when
    ||A_cl^i||_2 < tol (the sum and stopping rule of the exercises, without forming the sets)."""
    h, A_i, V = np.zeros(len(C)), np.eye(len(A_cl)), W.V
    while True:
        h += (C @ A_i @ V.T).max(axis=1)  # h_W is the maximum over the vertices of W
        if np.linalg.norm(A_i, 2) < tol:
            return h
        A_i = A_cl @ A_i


def robust_error_set(A_cl: np.ndarray, W: Polyhedron, D: np.ndarray) -> Polyhedron:
    """A robust invariant set of e+ = A_cl e + w, w in W, that contains the minimal one and exceeds
    it by at most 10% in the directions given by the rows of D: the maximal robust invariant set
    inside {e : D e <= 1.1 h_F(D)}, with h_F the support of the minimal set. It stands in for
    the minimal set of the exercises, whose Minkowski sum has far too many vertices here."""
    return max_robust_invariant_set(A_cl, Polyhedron.from_Hrep(D, 1.1 * min_robust_invariant_support(A_cl, W, D)), W)


def tighten(P: Polyhedron, S: Polyhedron) -> Polyhedron:
    """Pontryagin difference P ⊖ S by tightening each right-hand side with the support of S
    (one support function per row)."""
    # TODO: Pontryagin difference P - S, one support function (lp_max) per row
    raise NotImplementedError('TODO: Pontryagin difference P - S, one support function (lp_max) per row')


def is_invariant(P: Polyhedron, A_cl: np.ndarray, W: Polyhedron | None = None, tol: float = 1e-7) -> bool:
    """Exact LP test of A_cl P ⊕ W ⊆ P: max_{x in P} a_i^T A_cl x + h_W(a_i) <= b_i for every facet i."""
    h_W = (lambda a: lp_max(a, W.A, W.b)) if W is not None else (lambda a: 0.0)
    return all(lp_max(a @ A_cl, P.A, P.b) + h_W(a) <= bi + tol for a, bi in zip(P.A, P.b))
