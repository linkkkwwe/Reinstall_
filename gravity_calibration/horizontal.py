"""水平标定。仅读取离线数据，不连接设备。"""
import argparse
import math
from pathlib import Path
import numpy as np

def wrap(x):
    return math.atan2(math.sin(x), math.cos(x))

def geometry(angles):
    shoulder, q1, e1, q2, e2 = angles
    if not all(map(math.isfinite, angles)):
        raise ValueError("角度必须是有限数值。")
    if not all(-3.59 <= v <= 0.01 for v in (shoulder, q1, q2)) or not all(
            -0.11 <= v <= 4.63 for v in (e1, e2)):
        raise ValueError("角度超出当前标定范围，请检查 relative_angle、单位和反馈。")
    candidates = []
    for d in (1, -1):
        first = q1 + d*e1
        delta = wrap(q2 + d*e2 - first)
        candidates.append((abs(delta), d, wrap(first + delta/2)))
    best, other = sorted(candidates)
    # 以下为离线数据质量判据，不影响固件。
    if best[0] > math.radians(10):
        raise ValueError("两次小臂水平角相差过大，请核对是否水平且指向同一侧。")
    if other[0] - best[0] < math.radians(15):
        raise ValueError("无法可靠区分合成方向，请选肩角差异更明显的两组记录。")
    return shoulder, best[1], best[2], math.degrees(best[0])

def amplitudes(g, data):
    if data.ndim != 2 or data.shape[1] != 4 or not np.isfinite(data).all():
        raise ValueError("力矩表每行需四个有限数值。")
    if len(np.unique(data[:, :2], axis=0)) < 4:
        raise ValueError("请提供至少四个不同姿态的静态力矩记录。")
    q, e, t2, t3 = data.T
    if ((q < -3.4413) | (q > -0.14) | (e < 0.03357) | (e > 4.4873)).any():
        raise ValueError("力矩样本靠近限位或越界，请检查角度与单位。")
    if np.max(np.abs(data[:,2:])) >= 27.9:
        raise ValueError("力矩接近反馈满量程，请核对数据。")
    p, d, f, _ = g
    fore = -np.cos(q + d*e - f)
    X = np.column_stack((-np.cos(q-p), fore))
    if np.linalg.cond(X) > 15 or min(np.linalg.norm(X,axis=0)) < 0.4:
        raise ValueError("无法分离大小臂的贡献，需增加不同倾角组合。")
    shoulder = np.linalg.lstsq(X,t2,rcond=None)[0]
    elbow = (fore @ t3)/(fore @ fore)
    y2, y3 = X @ shoulder, fore * elbow
    rms = np.sqrt(np.mean((np.column_stack((y2,y3))-data[:,2:])**2,axis=0))
    return (*shoulder, elbow), rms

def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("angles", nargs="*", type=float, help="大臂水平 J2，小臂水平 A 的 J2 J3，B 的 J2 J3")
    parser.add_argument("--torque", action="store_true", help="用同目录 samples.csv 估算幅值")
    args = parser.parse_args()
    a = args.angles or [float(input(label+" (rad) ")) for label in
        ("大臂水平 J2", "小臂水平 A 的 J2", "小臂水平 A 的 J3", "小臂水平 B 的 J2", "小臂水平 B 的 J3")]
    if len(a) != 5:
        parser.error("需要五个角度值。")
    g = geometry(a)
    p, d, f, difference = g
    print(f"两次小臂水平偏差 {difference:.2f}°")
    print(f"GRAV_ELBOW_DIR = {d}\nGRAV_PHI_J2 = {p:.6f}\nGRAV_PHI_J23 = {f:.6f}\nGRAV_PHI_J3 = {f:.6f}")
    if not args.torque:
        print("仅完成角度标定，三个力矩幅值尚未确定。")
        return
    data = np.loadtxt(Path(__file__).with_name("samples.csv"),delimiter=",",skiprows=1,ndmin=2,encoding="utf-8-sig")
    values, errors = amplitudes(g,data)
    for name,value in zip(("J2","J23","J3"),values):
        print(f"GRAV_A_{name} = {value:.6f}")
    print(f"样本内均方根误差 J2 {errors[0]:.4f}，J3 {errors[1]:.4f} N·m")
    if abs(values[0])+abs(values[1]) > 1 or abs(values[2]) > 1:
        print("注意，部分姿态可能超过固件 ±1 N·m 的补偿上限。")
    print("这是候选值，请用独立样本复核。工具不会写入固件。")

if __name__ == "__main__":
    try:
        main()
    except (ValueError, OSError, EOFError) as exc:
        raise SystemExit(str(exc))
