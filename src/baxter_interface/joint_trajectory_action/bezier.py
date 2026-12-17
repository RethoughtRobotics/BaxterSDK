# Software License Agreement (BSD License)
#
# Copyright (c) 2013-2015, Rethink Robotics
# All rights reserved.
#
# Copyright (c) 2011, Ian McMahon
# All rights reserved.
#
# Redistribution and use in source and binary forms, with or without
# modification, are permitted provided that the following conditions
# are met:
#
#  * Redistributions of source code must retain the above copyright
#    notice, this list of conditions and the following disclaimer.
#  * Redistributions in binary form must reproduce the above
#    copyright notice, this list of conditions and the following
#    disclaimer in the documentation and/or other materials provided
#    with the distribution.
#  * Neither the name of Ian McMahon nor the names of its
#    contributors may be used to endorse or promote products derived
#    from this software without specific prior written permission.
#
# THIS SOFTWARE IS PROVIDED BY THE COPYRIGHT HOLDERS AND CONTRIBUTORS
# "AS IS" AND ANY EXPRESS OR IMPLIED WARRANTIES, INCLUDING, BUT NOT
# LIMITED TO, THE IMPLIED WARRANTIES OF MERCHANTABILITY AND FITNESS
# FOR A PARTICULAR PURPOSE ARE DISCLAIMED. IN NO EVENT SHALL THE
# COPYRIGHT OWNER OR CONTRIBUTORS BE LIABLE FOR ANY DIRECT, INDIRECT,
# INCIDENTAL, SPECIAL, EXEMPLARY, OR CONSEQUENTIAL DAMAGES (INCLUDING,
# BUT NOT LIMITED TO, PROCUREMENT OF SUBSTITUTE GOODS OR SERVICES;
# LOSS OF USE, DATA, OR PROFITS; OR BUSINESS INTERRUPTION) HOWEVER
# CAUSED AND ON ANY THEORY OF LIABILITY, WHETHER IN CONTRACT, STRICT
# LIABILITY, OR TORT (INCLUDING NEGLIGENCE OR OTHERWISE) ARISING IN
# ANY WAY OUT OF THE USE OF THIS SOFTWARE, EVEN IF ADVISED OF THE
# POSSIBILITY OF SUCH DAMAGE.
#

"""
Compute Cubic Bezier Splines for R2..RN control points.

The Bezier library was implemented as a class project in CIS515,
Fundamentals of Linear Algebra, taught by Professor Jean Gallier
in the summer of 2011 at the University of Pennsylvania. For an
excellent explanation of Cubic Bezier Curves, and the math
represented in this library, see
http://www.cis.upenn.edu/~cis515/proj1-12.pdf

~~~~~~~~~~~~~~~~~~~~~~~~ Bezier ~~~~~~~~~~~~~~~~~~~~~~~~
A library for computing Bezier Cubic Splines for an arbitrary
set of control points in R2, R3, up to RN space.

Cubic Segment:
C(t) = (1 - t)^3*b0 + 3(1 - t)*b1 + 3(1 - t)*t^2*b2 + t^3*b3

Bezier Spline of Cubic Segments:
B(t) = C_(i)(t-i+1), i-1 <= t <= i
where C0 continuity exists: C_(i)(1) = C_(i+1)(0)
where C1 continuity exists: C'_(i)(1) = C'_(i+1)(0)
and where C2 continuity exists: C"_(i)(1) = C"_(i+1)(0)

ex. usage::

    import numpy
    import bezier
    points_array = numpy.array([[1, 2, 3], [4, 4, 4], [6, 4, 6], [2, 5, 6], [5, 6, 7]])
    d_pts = bezier.de_boor_control_pts(points_array)
    b_coeffs = bezier.bezier_coefficients(points_array, d_pts)
    b_curve = bezier.bezier_curve(b_coeffs, 50)
"""

import numpy as np


def de_boor_control_pts(points_array, d0=None, dN=None, natural=True):
    """
    Compute the de Boor control points for given control points.

    :param points_array: N x k array of user-supplied control points
    :param d0: first control point (1 x k), or None if natural
    :param dN: last control point (1 x k), or None if natural
    :param natural: signify natural start/end conditions
    :return: N+3 x k array of de Boor control points
    """
    # N+3 auxiliary points required to compute d_pts
    # dpts_(-1) = x_(0)
    # dpts_(N+1) = x_(N)
    # so it is only necessary to find N+1 pts, dpts_(0) to to dpts_(N)
    (rows, k) = np.shape(points_array)
    N = rows - 1  # minus 1 because list includes x_(0)
    # Compute A matrix
    if natural:
        if N > 2:
            A = np.zeros((N - 1, N - 1))
            A[np.ix_([0], [0, 1])] = [4, 1]
            A[np.ix_([N - 2], [N - 3, N - 2])] = [1, 4]
        else:
            A = 4.0
    else:
        if N > 2:
            A = np.zeros((N - 1, N - 1))
            A[np.ix_([0], [0, 1])] = [3.5, 1]
            A[np.ix_([N - 2], [N - 3, N - 2])] = [1, 3.5]
        else:
            A = 3.5
    for i in range(1, N - 2):
        A[np.ix_([i], [i - 1, i, i + 1])] = [1, 4, 1]
    # Construct de Boor Control Points from A matrix
    d_pts = np.zeros((N + 3, k))
    for col in range(0, k):
        x = np.zeros((max(N - 1, 1), 1))
        if N > 2:
            # Compute start / end conditions
            if natural:
                x[N - 2, 0] = 6 * points_array[-2, col] - points_array[-1, col]
                x[0, 0] = 6 * points_array[1, col] - points_array[0, col]
            else:
                x[N - 2, 0] = 6 * points_array[-2, col] - 1.5 * dN[0, col]
                x[0, 0] = 6 * points_array[1, col] - 1.5 * d0[0, col]
            x[range(1, N - 3 + 1), 0] = 6 * points_array[range(2, N - 2 + 1), col]
            # Solve bezier interpolation
            d_pts[2:(N + 1), col] = np.linalg.solve(A, x).T
        else:
            # Compute start / end conditions
            if natural:
                x[0, 0] = 6 * points_array[1, col] - points_array[0, col]
            else:
                x[0, 0] = 6 * points_array[1, col] - 1.5 * d0[col]
            # Solve bezier interpolation
            d_pts[2, col] = x / A
    # Store off start and end positions
    d_pts[0, :] = points_array[0, :]
    d_pts[-1, :] = points_array[-1, :]
    # Compute the second to last de Boor point based on end conditions
    if natural:
        one_third = 1.0 / 3.0
        two_thirds = 2.0 / 3.0
        d_pts[1, :] = (two_thirds) * points_array[0, :] + (one_third) * d_pts[2, :]
        d_pts[N + 1, :] = (one_third) * d_pts[-3, :] + (two_thirds) * points_array[-1, :]
    else:
        d_pts[1, :] = d0
        d_pts[N + 1, :] = dN
    return d_pts


def bezier_coefficients(points_array, d_pts=None):
    """
    Compute the Bezier coefficients for control points and de Boor points.

    These B coeffs are used to compute the cubic
    splines for each cubic spline segment as
    follows (where t is a percentage of time between
    b_coeff segments):
    C(t) = (1 - t)^3*b0 + 3(1 - t)*b1
            + 3(1 - t)*t^2*b2 + t^3*b3

    :param points_array: N x k array of user-supplied control points
    :param d_pts: N+3 x k array of de Boor control points
    :return: k x N x 4 array of Bezier coefficients
    """
    (rows, k) = np.shape(points_array)
    N = rows - 1  # N minus 1 because points array includes x_0
    b_coeffs = np.zeros(shape=(k, N, 4))
    if d_pts is None:
        for i in range(0, N):
            b_coeffs[0, i, 0] = points_array[i, 0]
            b_coeffs[0, i, 1] = points_array[i, 0] + (1.0 / 3.0) * points_array[i, 1]
            b_coeffs[0, i, 2] = points_array[i + 1, 0] - (1.0 / 3.0) * points_array[i + 1, 1]
            b_coeffs[0, i, 3] = points_array[i + 1, 0]
    else:
        for i in range(0, N):
            points_array_i = i + 1
            d_pts_i = i + 2
            if i == 0:
                for axis_pos in range(0, k):
                    b_coeffs[axis_pos, i, 0] = points_array[points_array_i - 1, axis_pos]
                    b_coeffs[axis_pos, i, 1] = d_pts[d_pts_i - 1, axis_pos]
                    b_coeffs[axis_pos, i, 2] = (
                        0.5 * d_pts[d_pts_i - 1, axis_pos]
                        + 0.5 * d_pts[d_pts_i, axis_pos]
                    )
                    b_coeffs[axis_pos, i, 3] = points_array[points_array_i, axis_pos]
            elif i == N - 1:
                for axis_pos in range(0, k):
                    b_coeffs[axis_pos, i, 0] = points_array[points_array_i - 1, axis_pos]
                    b_coeffs[axis_pos, i, 1] = (
                        0.5 * d_pts[d_pts_i - 1, axis_pos]
                        + 0.5 * d_pts[d_pts_i, axis_pos]
                    )
                    b_coeffs[axis_pos, i, 2] = d_pts[d_pts_i, axis_pos]
                    b_coeffs[axis_pos, i, 3] = points_array[points_array_i, axis_pos]
            else:
                for axis_pos in range(0, k):
                    b_coeffs[axis_pos, i, 0] = points_array[points_array_i - 1, axis_pos]
                    b_coeffs[axis_pos, i, 1] = (
                        2.0 / 3.0 * d_pts[d_pts_i - 1, axis_pos]
                        + 1.0 / 3.0 * d_pts[d_pts_i, axis_pos]
                    )
                    b_coeffs[axis_pos, i, 2] = (
                        1.0 / 3.0 * d_pts[d_pts_i - 1, axis_pos]
                        + 2.0 / 3.0 * d_pts[d_pts_i, axis_pos]
                    )
                    b_coeffs[axis_pos, i, 3] = points_array[points_array_i, axis_pos]

    return b_coeffs


def _cubic_spline_point(b_coeff, t):
    """
    Calculate a k-dimensional point along the supplied Bezier segment.

    :param b_coeff: k x 4 array of Bezier coefficients
    :param t: normalized elapsed time in [0, 1]
    :return: 1 x k position vector
    """
    return (
        pow((1 - t), 3) * b_coeff[:, 0]
        + 3 * pow((1 - t), 2) * t * b_coeff[:, 1]
        + 3 * (1 - t) * pow(t, 2) * b_coeff[:, 2]
        + pow(t, 3) * b_coeff[:, 3]
    )


def bezier_point(b_coeffs, b_index, t):
    """
    Find the k values describing the current position on the bezier curve.

    :param b_coeffs: k x N x 4 array of Bezier coefficients
    :param b_index: control-point segment index
    :param t: normalized elapsed time in [0, 1]
    :return: 1 x k position vector
    """
    if b_index <= 0:
        b_point = b_coeffs[:, 0, 0]
    elif b_index > b_coeffs.shape[1]:
        b_point = b_coeffs[:, -1, -1]
    else:
        t = 0.0 if t < 0.0 else t
        t = 1.0 if t > 1.0 else t
        b_coeff_set = b_coeffs[:, b_index - 1, range(4)]
        b_point = _cubic_spline_point(b_coeff_set, t)
    return b_point


def bezier_curve(b_coeffs, num_intervals):
    """
    Interpolate the entire Bezier curve at once across segments.

    :param b_coeffs: k x N x 4 array of Bezier coefficients
    :param num_intervals: intervals between control points (> 0)
    :return: (N * num_intervals + 1) x k interpolated positions
    """
    assert num_intervals > 0, 'Invalid number of intervals chosen (must be greater than 0)'
    interval = 1.0 / num_intervals
    (num_axes, num_bpts, _) = np.shape(b_coeffs)
    b_curve = np.zeros((num_bpts * num_intervals + 1, num_axes))
    # Copy out initial point
    b_curve[0, :] = b_coeffs[:, 0, 0]
    for current_bpt in range(num_bpts):
        b_coeff_set = b_coeffs[:, current_bpt, range(4)]
        for iteration, t in enumerate(np.linspace(interval, 1, num_intervals)):
            b_curve[(current_bpt * num_intervals + iteration + 1), :] = _cubic_spline_point(
                b_coeff_set, t
            )
    return b_curve
