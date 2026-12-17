"""Uji cepat semua modul: jalankan `python -m pytest -q` atau `python tests_fixtures/test_modules.py`."""
import os, sys
sys.path.insert(0, os.path.join(os.path.dirname(__file__), ".."))
import numpy as np
from tankbot import transforms as tf, trajectory as tj, kinematics as kn, control as ct, planning as pl
from tankbot import odometry as od, ekf, part_d as pdm
from tankbot.params import rng


def test_se2_se3_inverse():
    T = tf.se2(1, 2, 0.7)
    assert np.allclose(T @ tf.se2_inv(T), np.eye(3))
    T3 = tf.se3(tf.rpy2r(.1, .2, .3), (1, 2, 3))
    assert np.allclose(T3 @ tf.se3_inv(T3), np.eye(4))


def test_orientation_roundtrip():
    r = rng(0)
    for _ in range(200):
        rpy = r.uniform(-1.4, 1.4, 3)
        R = tf.rpy2r(*rpy)
        assert np.allclose(tf.rpy2r(*tf.r2rpy(R)[:3]), R)
        k, a = tf.r2axang(R)
        assert np.allclose(tf.axang2r(k, a), R)
        assert np.allclose(tf.quat2r(tf.r2quat(R)), R)
    R = tf.rotx(np.pi)
    k, a = tf.r2axang(R)
    assert np.allclose(tf.axang2r(k, a), R)


def test_gimbal():
    R1 = tf.rpy2r(0.3, np.pi / 2, 0.1); R2 = tf.rpy2r(0.5, np.pi / 2, 0.3)
    assert np.allclose(R1, R2)
    assert tf.r2rpy(R1)[3]
    assert np.allclose(tf.rpy2r(*tf.r2rpy(R1)[:3]), R1)
    assert abs(np.linalg.det(tf.rpy_rate_matrix(0.3, np.pi / 2))) < 1e-12


def test_quintic():
    s, ds, dds = tf_q = tj.quintic(np.array([0., 1.]))
    assert np.allclose(s, [0, 1]) and np.allclose(ds, 0) and np.allclose(dds, [0, 0])
    res = tj.plan_quintic([(0, 0), (2, 0), (2, 2)], vmax=0.4, amax=0.5)
    assert res["speed"].max() <= 0.4 + 1e-6 and np.abs(res["acc_along"]).max() <= 0.5 + 1e-3
    assert np.allclose([res["x"][-1], res["y"][-1]], [2, 2], atol=1e-6)


def test_nonholonomic_and_pwm():
    P = kn.simulate([0, 0, 0.3], np.full(500, .3), np.full(500, .5), 0.01)
    assert np.abs(kn.nonholonomic_residual(P, 0.01)).max() < 1e-3
    cal = kn.TrackCal()
    pl_, pr = kn.vw_to_pwm(0.3, 0.5, cal)
    v, w = kn.pwm_to_vw(pl_, pr, cal)
    assert np.isclose(v, 0.3) and np.isclose(w, 0.5)


def test_controllers():
    H, e = ct.goto_point([0, 0, 0], [2, 0]); assert e < 0.011
    H, pe, he = ct.goto_pose([0, 0, 0], [1.5, 1.0, np.pi / 2]); assert pe < 0.03 and he < 0.02
    H, e = ct.follow_waypoints([0, 0, 0], [(1, 0), (1, 1), (0, 1), (0, 0)]); assert e < 0.011


def test_planners():
    g = pl.make_warehouse(); G = pl.inflate(g)
    a = pl.search(G, (2, 2), (37, 37), "astar"); d = pl.search(G, (2, 2), (37, 37), "dijkstra")
    assert a["path"] and abs(a["cost"] - d["cost"]) < 1e-9 and a["expanded"] < d["expanded"]
    true, c = pl.place_hidden_obstacle(g, a["path"])
    res = pl.follow_with_replanning(g, true, (2, 2), (37, 37))
    assert res["reached"] and len(res["events"]) >= 1


def test_odometry_and_ekf():
    mc = od.monte_carlo("square", 20, rng(1)); assert mc["pos_err"][-1].mean() > 0.01
    assert np.allclose(mc["truth"][-1, :2], mc["pose0"][:2], atol=1e-6)

    x = np.array([.3, -.2, .8]); lm = np.array([2., 1.]); lx = .08; Hn = np.zeros((2, 3))
    for i in range(3):
        dx = np.zeros(3); dx[i] = 1e-6
        d = ekf.h_landmark(x + dx, lm, lx) - ekf.h_landmark(x - dx, lm, lx); d[1] = tf.wrap(d[1]); Hn[:, i] = d / 2e-6
    assert np.allclose(Hn, ekf.H_landmark(x, lm, lx), atol=1e-5)


def test_stats():
    c = pdm.ci95([1, 2, 3, 4, 5])
    assert np.isclose(c["half"], 2.776 * np.std([1, 2, 3, 4, 5], ddof=1) / np.sqrt(5), atol=2e-3)


if __name__ == "__main__":
    for n, f in list(globals().items()):
        if n.startswith("test_"):
            f(); print("OK", n)
