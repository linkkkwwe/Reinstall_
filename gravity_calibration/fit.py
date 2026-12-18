"""离线拟合 Reinstall_-main 的静态重力补偿。只读 CSV，不连接硬件或写入固件。"""
from pathlib import Path
import sys
import numpy as np

def fit(data):
    if data.ndim != 2 or data.shape[1] != 4 or not np.isfinite(data).all():
        raise ValueError("每行需要四个有限数值，依次为 J2、J3 相对角及两路电机反馈力矩。")
    if len(np.unique(data[:, :2], axis=0)) < 12:
        raise ValueError("请提供至少 12 组不同的稳定姿态，大臂和小臂都要改变。")
    q, e, shoulder, elbow = data.T
    if ((q < -3.4413) | (q > -0.14) | (e < 0.03357) | (e > 4.4873)).any():
        raise ValueError("角度在限位附近或超出范围。请检查是否填入了实臂相对角，单位 rad。")
    if np.max(np.abs(data[:, 2:])) >= 27.9:
        raise ValueError("力矩接近解码满量程，检查数据和量程。")

    def solve(x, y):
        if np.linalg.cond(x) > 50:
            raise ValueError("姿态分布不足，请分别改变肩和肘的角度。")
        beta = np.linalg.lstsq(x, y, rcond=None)[0]
        leverage = np.diag(x @ np.linalg.pinv(x))
        if max(leverage) > 0.99:
            raise ValueError("个别姿态影响过大，需增加不同姿态。")
        err = (y - x @ beta) / (1 - leverage)
        return beta, np.sqrt(np.mean(err**2))

    candidates = []
    for d in [1, -1]:
        f = q + d*e
        x = np.column_stack((np.cos(f), np.sin(f)))
        b, err3 = solve(x, elbow)
        a, err2 = solve(np.column_stack((np.cos(q), np.sin(q), x)), shoulder)
        candidates.append((np.hypot(err2, err3), d, err2, err3, np.r_[a,b]))
    candidates.sort(key=lambda r:r[0])
    best, alt = candidates
    if alt[0] < 1e-7 or best[0] > 0.85*alt[0]:
        raise ValueError("两个方向的拟合结果接近，无法判断肘方向，请增加有区别的姿态。")
    _, d, err2, err3, beta = best
    out = [f"GRAV_ELBOW_DIR = {d}", f"留一验证误差 J2 {err2:.4f}，J3 {err3:.4f} N·m"]
    for name, (c,s) in zip(["J2","J23","J3"], beta.reshape(3,2)):
        out += [f"GRAV_A_{name} = {np.hypot(c,s):.6f}",f"GRAV_PHI_{name} = {np.arctan2(-s,-c):.6f}"]
    out.append("仅供复核。每轴实际前馈限制为 ±1 N·m，超出部分会被截断。")
    return "\n".join(out)

if __name__ == "__main__":
    p = Path(sys.argv[1]) if len(sys.argv)>1 else Path(__file__).with_name("samples.csv")
    try:
        print(fit(np.loadtxt(p, delimiter=",", skiprows=1, ndmin=2, encoding="utf-8-sig")))
    except (ValueError,OSError) as exc:
        sys.exit(str(exc))
