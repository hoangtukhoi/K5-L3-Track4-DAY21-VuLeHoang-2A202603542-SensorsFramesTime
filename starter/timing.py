"""CP5 · Thời gian (slide 41–50, 52).

Mỗi điểm LiDAR được đo lúc t_point = scan_stamp − tau + t_rel. Driver gắn scan_stamp lúc nhận dữ liệu,
nên scan_stamp trễ hơn thời điểm bắt đầu thật của vòng quét một khoảng tau; tau là đại lượng cần tìm.
Camera đo lúc t_meas (giữa lúc phơi sáng).
odom: dict các mảng t, x, y, yaw (100 Hz) là pose của {B} trong {W}.
"""
from __future__ import annotations

import numpy as np

from lib.metrics import line_rms
from lib.poles import scan_centers

from . import camera, frames


class ExtrapolationError(ValueError):
    """Thời điểm truy vấn nằm ngoài khoảng có dữ liệu pose (không ngoại suy, giống tf2)."""


def interp_pose(t_query, odom: dict):
    """Pose (x, y, yaw) của robot tại t_query (vô hướng hoặc mảng), nội suy tuyến tính theo timestamp.

    Phải unwrap yaw (np.unwrap) trước khi nội suy, để góc không bị nhảy 2π khi đi qua ±π.
    Ném ExtrapolationError nếu có t_query ngoài [odom["t"][0], odom["t"][-1]].
    Trả ba mảng cùng hình dạng với t_query.
    Ví dụ (slide 45): x = 1,00 tại 2,20 s; 1,30 tại 2,40 s → x(2,30) = 1,15.
    """
    tq = np.asarray(t_query, float)
    t = np.asarray(odom["t"], float)
    if np.any(~np.isfinite(tq)) or np.any(tq < t[0]) or np.any(tq > t[-1]):
        raise ExtrapolationError(f"t_query ngoài khoảng odom [{t[0]}, {t[-1]}]")
    yaw = np.unwrap(np.asarray(odom["yaw"], float))
    return np.interp(tq, t, odom["x"]), np.interp(tq, t, odom["y"]), np.interp(tq, t, yaw)


def project_center_at_camera_time(c_L, t_point, t_cam, calib: dict, odom: dict) -> np.ndarray:
    """Chuỗi slide 49 cho N tâm cọc: {L} lúc t_point → {B} → {W} (pose lúc t_point) → {B} (pose lúc t_cam)
    → {C} → pixel. Trả uv (N, 2).

    c_L (N, 3); t_point, t_cam (N,). Dùng interp_pose, frames.transform, frames.inv_T, camera.project.
    Pose của {B} trong {W} ở thời điểm t là: p_W = rot_z(yaw)·p_B + (x, y, 0); chiều ngược lại
    p_B = rot_z(yaw)ᵀ·(p_W − (x, y, 0)). Có thể dùng lib_rot_z_batch(yaw) để có (N, 3, 3).
    """
    c_L = np.atleast_2d(np.asarray(c_L, float))
    p_W = _lidar_to_world(c_L, np.asarray(t_point, float).ravel(), calib, odom)   # {L} → {B} → {W} lúc t_point
    p_B = _world_to_body(p_W, np.asarray(t_cam, float).ravel(), odom)             # {W} → {B} lúc t_cam
    p_C = frames.transform(frames.inv_T(calib["T_B_C"]), p_B)                     # {B} → {C}
    uv, _ = camera.project(calib["K"], p_C)
    return uv


def estimate_tau(log, calib: dict, grid_ms=None, segments=("S1", "S2", "S3")) -> tuple[float, dict]:
    """Ước lượng tau (s).

    Với mỗi tau trên grid_ms (mặc định −50…250 ms, bước 2 ms): gọi tau_cost cho từng đoạn, rồi cộng tổng bình
    phương sai số của mọi đoạn, tức sum(rms² · n). Chọn tau cho tổng này nhỏ nhất. Sau đó quét mịn ±3 ms quanh
    giá trị đó, bước 0,25 ms.

    Trả (tau_s, curves) với curves = {"grid_ms": [...], "<đoạn>": [rms...], "total": [rms...]}
    (đường cost trên lưới thô, rms tính bằng px).
    """
    if grid_ms is None:
        grid_ms = np.arange(-50.0, 250.0 + 1e-9, 2.0)
    grid_ms = np.asarray(grid_ms, float)

    def total(tau_ms):
        """Tổng rms²·n trên các đoạn, tổng n, và rms từng đoạn."""
        per, sse, n_tot = {}, 0.0, 0
        for seg in segments:
            rms, n = tau_cost(log, calib, tau_ms / 1000.0, seg)
            per[seg] = rms
            if n > 0 and np.isfinite(rms):
                sse += rms ** 2 * n
                n_tot += n
        return (sse if n_tot else np.inf), n_tot, per

    curves = {"grid_ms": grid_ms.tolist(), **{s: [] for s in segments}, "total": []}
    sse_coarse = []
    for g in grid_ms:
        sse, n, per = total(g)
        for s in segments:
            curves[s].append(per[s])
        curves["total"].append(float(np.sqrt(sse / n)) if n else float("nan"))
        sse_coarse.append(sse)
    best = float(grid_ms[int(np.argmin(sse_coarse))])

    fine = np.arange(best - 3.0, best + 3.0 + 1e-9, 0.25)
    sse_fine = [total(g)[0] for g in fine]
    return float(fine[int(np.argmin(sse_fine))]) / 1000.0, curves


def world_shift(log, calib: dict, tau: float) -> dict:
    """Đưa tâm cọc sang {W} bằng pose tại t_point = scan_stamp − tau + t_rel, trung bình theo cọc trong mỗi đoạn
    S0, S1, S2; độ dời dọc x của S1 và S2 so với S0 (trung bình trên các cọc có ở cả hai đoạn).

    Cọc đứng yên nên nếu tau đúng thì độ dời ≈ 0. Với tau sai một lượng Δ, độ dời ≈ v·Δ (slide 44).
    Trả {"dx_S1_m", "dx_S2_m", "v_S1", "v_S2" (tốc độ trung bình từ odom = quãng đường đầu–cuối / thời gian), "ratio" = dx_S1/dx_S2,
         "tau_S1_ms" = (tau + dx_S1/v_S1)·1000, "tau_S2_ms" tương tự}.
    """
    cen = scan_centers(log.lidar, calib["pole_radius"])
    t_pt = log.lidar["scan_stamp"][cen["scan_id"]] - tau + cen["t_rel"]
    t_od = log.odom["t"]
    ok = (t_pt >= t_od[0]) & (t_pt <= t_od[-1])
    p_W = np.full((t_pt.size, 3), np.nan)
    p_W[ok] = _lidar_to_world(cen["c_L"][ok], t_pt[ok], calib, log.odom)

    def mean_by_pole(seg):
        t0, t1 = log.segment(seg)
        m = ok & (t_pt >= t0) & (t_pt <= t1)
        return {int(k): p_W[m & (cen["pole_id"] == k)].mean(axis=0) for k in np.unique(cen["pole_id"][m])}

    def speed(seg):
        t0, t1 = log.segment(seg)
        x, y, _ = interp_pose(np.array([t0, t1]), log.odom)
        return float(np.hypot(x[1] - x[0], y[1] - y[0]) / (t1 - t0))

    ref = mean_by_pole("S0")
    out = {}
    for seg in ("S1", "S2"):
        cur = mean_by_pole(seg)
        common = sorted(set(ref) & set(cur))
        out[f"dx_{seg}_m"] = float(np.mean([cur[k][0] - ref[k][0] for k in common])) if common else float("nan")
        out[f"v_{seg}"] = speed(seg)
    out["ratio"] = out["dx_S1_m"] / out["dx_S2_m"]
    out["tau_S1_ms"] = (tau + out["dx_S1_m"] / out["v_S1"]) * 1000.0
    out["tau_S2_ms"] = (tau + out["dx_S2_m"] / out["v_S2"]) * 1000.0
    return out


def deskew_scan(points_L, t_rel, t0: float, calib: dict, odom: dict) -> np.ndarray:
    """Đưa mọi điểm của một vòng quét về hệ {B} tại thời điểm t0 (đầu vòng quét thật) (slide 46).

    Điểm i đo lúc t0 + t_rel[i]: {L} → {B} (calib["T_B_L"]) → {W} (pose lúc t0 + t_rel[i]) → {B} (pose lúc t0).
    Trả (N, 3).
    """
    points_L = np.atleast_2d(np.asarray(points_L, float))
    t_rel = np.asarray(t_rel, float).ravel()
    p_W = _lidar_to_world(points_L, t0 + t_rel, calib, odom)
    return _world_to_body(p_W, np.full(t_rel.size, float(t0)), odom)


def _lidar_to_world(P_L, t, calib: dict, odom: dict) -> np.ndarray:
    """{L} → {B} (calib["T_B_L"]) → {W} theo pose nội suy tại từng thời điểm t (N,): p_W = R(yaw)·p_B + (x, y, 0)."""
    p_B = frames.transform(calib["T_B_L"], P_L)
    x, y, yaw = interp_pose(t, odom)
    R = lib_rot_z_batch(yaw)
    return np.einsum("nij,nj->ni", R, p_B) + np.column_stack([x, y, np.zeros_like(x)])


def _world_to_body(p_W, t, odom: dict) -> np.ndarray:
    """{W} → {B} theo pose nội suy tại từng thời điểm t (N,): p_B = R(yaw)ᵀ·(p_W − (x, y, 0))."""
    x, y, yaw = interp_pose(t, odom)
    R = lib_rot_z_batch(yaw)
    d = p_W - np.column_stack([x, y, np.zeros_like(x)])
    return np.einsum("nji,nj->ni", R, d)


# ---------------------------------------------------------------- cho sẵn
def camera_time(cam: dict) -> np.ndarray:
    """Timestamp dùng để ghép số đo camera: thời điểm đo (giữa phơi sáng), không phải lúc nhận (slide 43). (cho sẵn)"""
    return cam["t_meas"]


def lib_rot_z_batch(yaw) -> np.ndarray:
    """(N, 3, 3) ma trận xoay quanh z cho từng góc. (cho sẵn)"""
    yaw = np.atleast_1d(np.asarray(yaw, float))
    c, s = np.cos(yaw), np.sin(yaw)
    R = np.zeros((yaw.size, 3, 3))
    R[:, 0, 0], R[:, 0, 1], R[:, 1, 0], R[:, 1, 1], R[:, 2, 2] = c, -s, s, c, 1.0
    return R


def pair_frames(log, calib: dict, segment: str) -> dict:
    """Ghép mỗi phát hiện camera trong đoạn với tâm cùng cọc ở vòng quét có (scan_stamp + t_rel) gần t_cam nhất.

    Trả dict: c_L (N, 3), t_point_raw = scan_stamp + t_rel (N,), t_cam (N,), uv_cam (N, 2). Cache trong log.cache.
    """
    key = ("pairs", segment, calib["pole_radius"], id(camera_time))
    if key in log.cache:
        return log.cache[key]
    t0, t1 = log.segment(segment)
    cen = scan_centers(log.lidar, calib["pole_radius"])
    t_raw = log.lidar["scan_stamp"][cen["scan_id"]] + cen["t_rel"]
    cam = log.camera
    tc = camera_time(cam)
    m = (tc >= t0) & (tc <= t1)
    rows = {"c_L": [], "t_point_raw": [], "t_cam": [], "uv_cam": []}
    for k in np.flatnonzero(m):
        idx = np.flatnonzero(cen["pole_id"] == cam["pole_id"][k])
        if idx.size == 0:
            continue
        j = idx[np.argmin(np.abs(t_raw[idx] - tc[k]))]
        if abs(t_raw[j] - tc[k]) > 0.1:
            continue
        rows["c_L"].append(cen["c_L"][j])
        rows["t_point_raw"].append(t_raw[j])
        rows["t_cam"].append(tc[k])
        rows["uv_cam"].append([cam["u"][k], cam["v"][k]])
    out = {k: np.asarray(v, float) for k, v in rows.items()}
    log.cache[key] = out
    return out


def tau_cost(log, calib: dict, tau: float, segment: str) -> tuple[float, int]:
    """RMS pixel (px) giữa LiDAR (đưa về mốc ảnh bằng pose nội suy) và camera trên một đoạn, với tau cho trước.
    Trả (rms, số cặp)."""
    p = pair_frames(log, calib, segment)
    if len(p["t_cam"]) == 0:
        return float("nan"), 0
    uv = project_center_at_camera_time(p["c_L"], p["t_point_raw"] - tau, p["t_cam"], calib, log.odom)
    d = np.sum((uv - p["uv_cam"]) ** 2, axis=1)
    d = d[np.isfinite(d)]
    return float(np.sqrt(np.mean(d))), int(d.size)


def deskew_report(log, calib: dict, tau: float, segment: str = "S3") -> dict:
    """Độ thẳng của tường (RMS khoảng cách tới đường thẳng fit, m) trước và sau deskew, trung vị trên các vòng quét."""
    t0, t1 = log.segment(segment)
    L = log.lidar
    before, after = [], []
    for s in np.flatnonzero((L["scan_stamp"] - tau >= t0) & (L["scan_stamp"] - tau + 0.1 <= t1)):
        m = (L["scan_id"] == s) & (L["label"] == 0)
        if m.sum() < 20:
            continue
        P = L["points"][m]
        naive = frames.transform(calib["T_B_L"], P[:, :3])
        fixed = deskew_scan(P[:, :3], P[:, 3], L["scan_stamp"][s] - tau, calib, log.odom)
        before.append(line_rms(naive[:, :2]))
        after.append(line_rms(fixed[:, :2]))
    return {"segment": segment, "n_scans": len(before),
            "wall_rms_before_m": float(np.median(before)) if before else float("nan"),
            "wall_rms_after_m": float(np.median(after)) if after else float("nan")}
