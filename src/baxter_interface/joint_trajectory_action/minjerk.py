# Software License Agreement (BSD License)
#
# Copyright (c) 2016, Kei Okada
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
#  * Neither the name of Kei Okada nor the names of its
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
Minimum Jerk trajectory generation (Hoff & Arbib, 1992).

See http://mplab.ucsd.edu/tutorials/minimumJerk.pdf and Hoff B, Arbib MA
(1992) A model of the effects of speed, accuracy, and perturbation on
visually guided reaching, pp 285-306.
"""

import numpy as np


def minjerk_coefficients(points_array, duration_array=None):
    """
    Compute minimum-jerk coefficients for the supplied control points.

    :param points_array: N x k array of user-supplied control points
    :param duration_array: length N-1 array of segment durations
    :return: k x (N-1) x 7 array of min-jerk coefficients + durations
    """
    (rows, k) = np.shape(points_array)
    N = rows - 1  # N minus 1 because points array includes x_0
    m_coeffs = np.zeros(shape=(k, N, 7))
    x = points_array[0]
    v = np.zeros(k)
    a = np.zeros(k)
    if duration_array is None:
        duration_array = np.array([1.0] * N)
    assert len(duration_array) == N, (
        'Invalid number of intervals chosen (must be equal to N+1={})'.format(N)
    )
    for i in range(0, N):
        gx = points_array[i + 1]
        t = duration_array[i]
        if i == N - 1:
            gv = np.zeros(k)
        else:
            t0 = t
            t1 = duration_array[i + 1]
            d0 = points_array[i + 1] - points_array[i]
            d1 = points_array[i + 2] - points_array[i + 1]
            v0 = d0 / t0
            v1 = d1 / t1
            gv = np.where(np.multiply(v0, v1) >= 1e-10, 0.5 * (v0 + v1), np.zeros(k))  # 0 + eps
        ga = np.zeros(k)

        A = (gx - (x + v * t + (a / 2.0) * t * t)) / (t * t * t)
        B = (gv - (v + a * t)) / (t * t)
        C = (ga - a) / t
        a0 = x
        a1 = v
        a2 = a / 2.0
        a3 = 10 * A - 4 * B + 0.5 * C
        a4 = (-15 * A + 7 * B - C) / t
        a5 = (6 * A - 3 * B + 0.5 * C) / (t * t)
        x = gx
        v = gv

        m_coeffs[:, i, 0] = a0
        m_coeffs[:, i, 1] = a1
        m_coeffs[:, i, 2] = a2
        m_coeffs[:, i, 3] = a3
        m_coeffs[:, i, 4] = a4
        m_coeffs[:, i, 5] = a5
        m_coeffs[:, i, 6] = t
    return m_coeffs


def minjerk_trajectory(m_coeffs, num_intervals, duration_array=None):
    """
    Interpolate the entire minimum jerk trajectory at once across segments.

    :param m_coeffs: k x (N-1) x 7 array of min-jerk coefficients
    :param num_intervals: intervals between control points (> 0)
    :param duration_array: length N-1 array of segment durations
    :return: (N * num_intervals + 1) x k interpolated positions
    """
    assert num_intervals > 0, 'Invalid number of intervals chosen (must be greater than 0)'
    interval = 1.0 / num_intervals
    (num_axes, num_mpts, _) = np.shape(m_coeffs)
    m_curve = np.zeros((num_mpts * num_intervals + 1, num_axes))
    # Copy out initial point
    m_curve[0, :] = m_coeffs[:, 0, 0]
    if duration_array is None:
        duration_array = np.array([1.0] * num_mpts)
    assert len(duration_array) == num_mpts, (
        'Invalid number of intervals chosen (must be equal to N={})'.format(num_mpts)
    )
    for current_mpt in range(num_mpts):
        m_coeff_set = m_coeffs[:, current_mpt, range(7)]
        for iteration, t in enumerate(np.linspace(interval, 1, num_intervals)):
            m_curve[(current_mpt * num_intervals + iteration + 1), :] = (
                _minjerk_trajectory_point(m_coeff_set, t * duration_array[current_mpt])
            )
    return m_curve


def _minjerk_trajectory_point(m_coeff, t):
    """
    Calculate a k-dimensional point from minimum jerk coefficients.

    :param m_coeff: k x 7 array of minimum jerk coefficients and duration
    :param t: normalized elapsed time in [0, 1]
    :return: 1 x k position vector
    """
    a0 = m_coeff[:, 0]
    a1 = m_coeff[:, 1]
    a2 = m_coeff[:, 2]
    a3 = m_coeff[:, 3]
    a4 = m_coeff[:, 4]
    a5 = m_coeff[:, 5]
    tm = m_coeff[:, 6]

    # t is normalized [0, 1]; tm is segment duration, so t * tm is elapsed [s]
    t = t * tm

    # calculate x, v, a at elapsed time t
    # x = a0 + a1*t + a2*t^2 + a3*t^3 + a4*t^4 + a5*t^5
    x = (
        a0
        + a1 * t
        + a2 * np.power(t, 2)
        + a3 * np.power(t, 3)
        + a4 * np.power(t, 4)
        + a5 * np.power(t, 5)
    )
    _ = (
        a1
        + 2 * a2 * t
        + 3 * a3 * np.power(t, 2)
        + 4 * a4 * np.power(t, 3)
        + 5 * a5 * np.power(t, 4)
    )
    _ = 2 * a2 + 6 * a3 * t + 12 * a4 * np.power(t, 2) + 20 * a5 * np.power(t, 3)
    return x


def minjerk_point(m_coeffs, m_index, t):
    """
    Find the k values describing the current minjerk trajectory position.

    :param m_coeffs: k x N x 7 array of minimum jerk coefficients
    :param m_index: segment index
    :param t: normalized elapsed time in [0, 1]
    :return: 1 x k position vector
    """
    if m_index <= 0:
        m_point = m_coeffs[:, 0, 0]
    elif m_index > m_coeffs.shape[1]:
        t = 1
        m_coeff_set = m_coeffs[:, m_coeffs.shape[1] - 1, range(7)]
        m_point = _minjerk_trajectory_point(m_coeff_set, t)
    else:
        t = 0.0 if t < 0.0 else t
        t = 1.0 if t > 1.0 else t
        m_coeff_set = m_coeffs[:, m_index - 1, range(7)]
        m_point = _minjerk_trajectory_point(m_coeff_set, t)
    return m_point
