import numpy as np


def svdICP(src,dst):
    src = np.array(src).T
    dst = np.array(dst).T

    mean_src = np.mean(np.array(src),axis=1,keepdims=True)
    mean_dst = np.mean(np.array(dst),axis=1,keepdims=True)

    src_norm = src-mean_src
    dst_norm = dst-mean_dst

    mat_s = src_norm.dot(dst_norm.T)
    u, sigma, v_t = np.linalg.svd(mat_s)
    temp = u.dot(v_t)

    det = np.linalg.det(temp)
    s = np.array([[1,0],[0,det]])

    mat_r = v_t.T.dot(s).dot(u.T)

    translation = mean_dst.T - mean_src.T.dot(mat_r.T)
    return np.hstack((mat_r, translation.reshape(-1,1)))


# ============================================================================
# 确定性 2D 刚体 RANSAC
#
# 旧实现: 从 n 个匹配里随机抽两点做假设 (np.random.randint, 1000 次)。
#   1) 没有种子 —— 同一份输入每次跑出不同结果，所以同一地点会「这次能定位、下次不能」；
#   2) 2D 刚体最少只需要 2 个点，n=256 时只有 C(256,2)=32640 种假设，随机抽 1000 次
#      覆盖率 3%，内点率一低就容易漏掉正确的那一对；
#   3) 两点定旋转有解析解，不用做 SVD，可以整批向量化，比 Python 里循环 1000 次 svdICP 快。
#
# 现在: 按固定顺序枚举全部点对 (超过上限时按固定步长抽样，仍然完全确定)，解析求每对的
# 旋转/平移，一次算完所有假设的共识点数，取共识最多的那对再用 svdICP 精修。
#
# 旧实现还多了一步 `points1[:,[1,0]]` 的坐标交换。它对 query/db 同时生效，所以不改变
# 共识集的算法，但**输出的变换是镜像坐标系下的**：yaw 符号反了、平移 x/y 调换了。
# 合成数据验证: 真值 yaw=+20°、t=(0.7,-0.3)，旧实现返回 -20°、(-0.3,0.7)。这个初值
# 交给 small_gicp 后，只有「真值本来就很接近单位阵」时才能收敛，正确关键帧因此时好时坏。
# 现在不再交换，返回的就是 query→db 在 (x, y) 下的刚体变换。
# ============================================================================


def rigidRansac(points1, points2, threshold=0.5, max_hypotheses=4000, chunk=512):
    """两点假设穷举版 2D 刚体 RANSAC。

    points1: (n,2) 源点 (x,y)
    points2: (n,2) 目标点 (x,y)，与 points1 逐行对应
    threshold: 共识判定距离 (m)
    max_hypotheses: 点对上限。n=256 时 C(n,2)=32640，超过就按固定步长抽样，
                    仍然是确定性的，同一份输入每次结果完全一致。
    返回: (mat 2x3, mask (n,) bool, 最大共识点数)
    """
    p1 = np.asarray(points1, dtype=np.float64).reshape(-1, 2)
    p2 = np.asarray(points2, dtype=np.float64).reshape(-1, 2)
    n = min(p1.shape[0], p2.shape[0])
    if n < 2:
        return np.zeros((2, 3)), np.zeros((n,), dtype=bool), 0
    p1 = p1[:n]
    p2 = p2[:n]

    # 固定顺序枚举点对：先按 i 再按 j，不依赖任何随机数。
    ii, jj = np.triu_indices(n, k=1)
    if ii.size > max_hypotheses:
        step = int(np.ceil(ii.size / float(max_hypotheses)))
        sel = np.arange(0, ii.size, step)[:max_hypotheses]
        ii, jj = ii[sel], jj[sel]

    v_src = p1[jj] - p1[ii]
    v_dst = p2[jj] - p2[ii]
    len_src = np.hypot(v_src[:, 0], v_src[:, 1])
    len_dst = np.hypot(v_dst[:, 0], v_dst[:, 1])
    # 刚体变换保长度：两个点都当内点时 |len_src-len_dst| <= 2*threshold。先用这条把
    # 明显不可能的点对扔掉（省算力、也少给一对错点做假设的机会）。
    ok = (len_src > 1e-6) & (len_dst > 1e-6) & (np.abs(len_src - len_dst) <= 2.0 * threshold)
    if not np.any(ok):
        ok = (len_src > 1e-6) & (len_dst > 1e-6)
    if not np.any(ok):
        return np.zeros((2, 3)), np.zeros((n,), dtype=bool), 0
    ii, jj = ii[ok], jj[ok]
    v_src = v_src[ok]
    v_dst = v_dst[ok]

    # 两点定旋转的解析解: theta = angle(dst 向量) - angle(src 向量)，平移取中点对齐。
    theta = np.arctan2(v_dst[:, 1], v_dst[:, 0]) - np.arctan2(v_src[:, 1], v_src[:, 0])
    cos_t = np.cos(theta)
    sin_t = np.sin(theta)
    mid_src = 0.5 * (p1[ii] + p1[jj])
    mid_dst = 0.5 * (p2[ii] + p2[jj])
    tx = mid_dst[:, 0] - (cos_t * mid_src[:, 0] - sin_t * mid_src[:, 1])
    ty = mid_dst[:, 1] - (sin_t * mid_src[:, 0] + cos_t * mid_src[:, 1])

    thr_sq = float(threshold) * float(threshold)
    best_count = -1
    best_err_sq = None
    # 分块算所有假设 × 所有点的残差，避免一次铺开 H×N 的大矩阵（H=32640, N=256 时
    # 单份就是 8.4M double = 67MB；Jetson 上内存要省）。
    for start in range(0, theta.size, chunk):
        stop = min(start + chunk, theta.size)
        c = cos_t[start:stop, None]
        s = sin_t[start:stop, None]
        src_x = p1[None, :, 0]
        src_y = p1[None, :, 1]
        y_hat_x = c * src_x - s * src_y + tx[start:stop, None]
        y_hat_y = s * src_x + c * src_y + ty[start:stop, None]
        dx = y_hat_x - p2[None, :, 0]
        dy = y_hat_y - p2[None, :, 1]
        err_sq = dx * dx + dy * dy
        counts = np.count_nonzero(err_sq < thr_sq, axis=1)
        k = int(np.argmax(counts))
        if int(counts[k]) > best_count:  # 严格大于 → 并列时取最早的一对，结果确定
            best_count = int(counts[k])
            best_err_sq = err_sq[k]

    if best_err_sq is None or best_count < 2:
        # 没有任何一对点能把 ≥2 个点同时拉进容差：数据压根对不上，不要硬拟合。
        return np.zeros((2, 3)), np.zeros((n,), dtype=bool), max(best_count, 0)

    mask = best_err_sq < thr_sq
    mat = svdICP(p1[mask], p2[mask])
    return mat, mask, best_count
