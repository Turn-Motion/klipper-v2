# Small dense linear algebra for the bed-joint fit (pure stdlib)
#
# The problems are tiny (at most ~15 unknowns), so plain lists are fast
# enough and keep the calibration free of a numpy dependency on the host.
#
# This file may be distributed under the terms of the GNU GPLv3 license.
import math

SINGULAR_PIVOT = 1e-300


class SingularMatrix(ArithmeticError):
    """The linear system has no unique solution."""


def identity(n):
    return [[1.0 if i == j else 0.0 for j in range(n)] for i in range(n)]


def solve(a, b):
    """Solve a x = b by Gauss-Jordan elimination with partial pivoting."""
    n = len(b)
    m = [row[:] + [b[i]] for i, row in enumerate(a)]
    for col in range(n):
        piv = max(range(col, n), key=lambda r: abs(m[r][col]))
        if abs(m[piv][col]) < SINGULAR_PIVOT:
            raise SingularMatrix("singular system")
        m[col], m[piv] = m[piv], m[col]
        inv = 1.0 / m[col][col]
        for r in range(n):
            if r != col and m[r][col] != 0.0:
                f = m[r][col] * inv
                for k in range(col, n + 1):
                    m[r][k] -= f * m[col][k]
    return [m[i][n] / m[i][i] for i in range(n)]


def invert(a):
    """Inverse of a square matrix, column by column."""
    n = len(a)
    cols = [solve(a, row) for row in identity(n)]
    return [[cols[j][i] for j in range(n)] for i in range(n)]


def eigenvalues_symmetric(a, sweeps=60):
    """Eigenvalues of a symmetric matrix (cyclic Jacobi), ascending."""
    n = len(a)
    m = [row[:] for row in a]
    for _ in range(sweeps):
        off = math.sqrt(sum(m[i][j] ** 2
                            for i in range(n) for j in range(n) if i != j))
        scale = math.sqrt(sum(m[i][i] ** 2 for i in range(n))) or 1.0
        if off <= 1e-15 * scale:
            break
        for p in range(n - 1):
            for q in range(p + 1, n):
                if abs(m[p][q]) < SINGULAR_PIVOT:
                    continue
                theta = 0.5 * (m[q][q] - m[p][p]) / m[p][q]
                t = math.copysign(1.0, theta) / (
                    abs(theta) + math.sqrt(theta * theta + 1.0))
                c = 1.0 / math.sqrt(t * t + 1.0)
                s = t * c
                for k in range(n):
                    mkp, mkq = m[k][p], m[k][q]
                    m[k][p] = c * mkp - s * mkq
                    m[k][q] = s * mkp + c * mkq
                for k in range(n):
                    mpk, mqk = m[p][k], m[q][k]
                    m[p][k] = c * mpk - s * mqk
                    m[q][k] = s * mpk + c * mqk
    return sorted(m[i][i] for i in range(n))


def scale_symmetric(a, scales):
    """D a D for a diagonal D: rescales the unknowns of a normal matrix."""
    n = len(a)
    return [[a[i][j] * scales[i] * scales[j] for j in range(n)]
            for i in range(n)]


def add(a, b):
    return [[x + y for x, y in zip(ra, rb)] for ra, rb in zip(a, b)]


def condition_number(a):
    """Largest over smallest eigenvalue of a symmetric matrix."""
    evals = eigenvalues_symmetric(a)
    return evals[-1] / evals[0] if evals[0] > 0.0 else float('inf')


def logdet_spd(a):
    """log det of a symmetric positive definite matrix (Cholesky);
    -inf when the matrix is not positive definite."""
    n = len(a)
    low = [[0.0] * n for _ in range(n)]
    total = 0.0
    for i in range(n):
        for j in range(i + 1):
            s = a[i][j] - sum(low[i][k] * low[j][k] for k in range(j))
            if i == j:
                if s <= 0.0:
                    return float('-inf')
                low[i][i] = math.sqrt(s)
                total += math.log(low[i][i])
            else:
                low[i][j] = s / low[j][j]
    return 2.0 * total


def gram(columns, rhs=None):
    """(J^T J, J^T r) from Jacobian columns; J^T r is None without rhs."""
    n = len(columns)
    jtj = [[sum(a * b for a, b in zip(columns[i], columns[j]))
            for j in range(n)] for i in range(n)]
    jtr = None if rhs is None else [
        sum(a * b for a, b in zip(columns[i], rhs)) for i in range(n)]
    return jtj, jtr
