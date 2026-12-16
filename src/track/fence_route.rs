#![allow(
    clippy::assert_is_empty,
    reason = "断言统一写成 assert_eq! 形态，与相邻的长度断言保持一致"
)]
#![allow(
    clippy::cast_possible_truncation,
    reason = "浮点取整与窄化发生在坐标、像素和桶下标上，输入已由 1e4 级尺寸与 ±180° 坐标界定"
)]
#![allow(
    clippy::cast_possible_wrap,
    reason = "i64/usize 互转只发生在时间戳与下标，值域小于 2^31"
)]
#![allow(
    clippy::cast_precision_loss,
    reason = "整数转浮点是距离、像素与计数口径，值域远小于 2^53"
)]
#![allow(
    clippy::cast_sign_loss,
    reason = "先转无符号的都是长度、计数与时间差，负数在此前已过滤"
)]
#![allow(
    clippy::many_single_char_names,
    reason = "这里就是数学公式，单字母是行内记号"
)]
#![allow(
    clippy::map_unwrap_or,
    reason = "unwrap_or 与 map_or 的求值时机在这里有语义差别"
)]
#![allow(
    clippy::missing_errors_doc,
    reason = "这个入口的错误类别已在返回值与调用方注释里说明"
)]
#![allow(
    clippy::missing_panics_doc,
    reason = "panic 只发生在内部不变量被破坏时，公开入口正常输入走不到"
)]
#![allow(
    clippy::similar_names,
    reason = "几何公式里 lat/lng/x/y 是通用记号，改名反而看不清式子"
)]
#![allow(
    clippy::too_many_lines,
    reason = "这些是平铺的数据表、注册表或测试夹具，按行数切开反而看不出全貌"
)]
#![allow(
    clippy::uninlined_format_args,
    reason = "格式串单独写是为了与相邻日志模板对齐"
)]

//! 在围栏内规划路线。
//!
//! 之前的做法是「以围栏顶点均值为圆心，按目标里程反推半径画圈」——完全不管
//! 围栏形状。围栏是长条形或不规则多边形时，圆会有一大半落在围栏外，服务端
//! 判定轨迹越界，整条记录作废（表现为距离 0.00km）。
//!
//! 这里改成真正的围栏内填充：多边形内缩出安全区，用蛇形（boustrophedon）
//! 扫描铺满，实际长度对不上目标就调扫描间距重来。

use super::geo::{distance, m_per_deg_lat, m_per_deg_lng};
use crate::error::{Error, ErrorKind};

/// 离围栏边界至少留这么多米。贴边容易被判越界。
pub const EDGE_MARGIN_M: f64 = 20.0;

/// 蛇形扫描结果。
#[derive(Debug, Clone)]
pub struct FenceRoute {
    /// 路线点（BD-09，与围栏同坐标系）。
    pub points: Vec<(f64, f64)>,
    /// 实际长度（米）。
    pub length_m: f64,
    /// 用的扫描线数。
    pub lines: usize,
}

/// 多边形面积（鞋带公式，度²）。
fn polygon_area(poly: &[(f64, f64)]) -> f64 {
    if poly.len() < 3 {
        return 0.0;
    }
    let mut a = 0.0;
    for i in 0..poly.len() {
        let j = (i + 1) % poly.len();
        a += poly[i].0 * poly[j].1 - poly[j].0 * poly[i].1;
    }
    (a / 2.0).abs()
}

/// 把多边形往内缩（沿质心方向按比例缩放）。
///
/// 不是严格的 Minkowski 内缩，但对凸/近似凸的操场围栏足够用；不规则的凹多边形
/// 会缩得偏多，保守方向是对的——宁可小一点也不越界。
#[must_use]
pub fn shrink(poly: &[(f64, f64)], margin_m: f64) -> Vec<(f64, f64)> {
    if poly.len() < 3 {
        return poly.to_vec();
    }
    let n = poly.len() as f64;
    let cy = poly.iter().map(|p| p.0).sum::<f64>() / n;
    let cx = poly.iter().map(|p| p.1).sum::<f64>() / n;
    let mlat = m_per_deg_lat(cy).max(1.0);
    let mlng = m_per_deg_lng(cy).max(1.0);

    poly.iter()
        .map(|&(lat, lng)| {
            let dy = (lat - cy) * mlat;
            let dx = (lng - cx) * mlng;
            let d = (dy * dy + dx * dx).sqrt();
            if d <= margin_m || d < 1e-9 {
                // 太小的多边形缩完就没了，原地保留
                return (lat, lng);
            }
            let k = (d - margin_m) / d;
            (cy + dy * k / mlat, cx + dx * k / mlng)
        })
        .collect()
}

/// 点是否在多边形内（射线法）。
#[must_use]
pub fn contains(poly: &[(f64, f64)], lat: f64, lng: f64) -> bool {
    if poly.len() < 3 {
        return false;
    }
    let mut inside = false;
    let mut j = poly.len() - 1;
    for i in 0..poly.len() {
        let (yi, xi) = poly[i];
        let (yj, xj) = poly[j];
        if ((yi > lat) != (yj > lat)) && (lng < (xj - xi) * (lat - yi) / (yj - yi) + xi) {
            inside = !inside;
        }
        j = i;
    }
    inside
}

/// 求多边形与水平线的交点（用于扫描填充）。
fn scan_intersections(poly: &[(f64, f64)], lat: f64) -> Vec<f64> {
    let mut xs = Vec::new();
    let mut j = poly.len() - 1;
    for i in 0..poly.len() {
        let (yi, xi) = poly[i];
        let (yj, xj) = poly[j];
        if (yi > lat) != (yj > lat) {
            let t = (lat - yi) / (yj - yi);
            xs.push(xi + t * (xj - xi));
        }
        j = i;
    }
    xs.sort_by(|a, b| a.partial_cmp(b).unwrap_or(std::cmp::Ordering::Equal));
    xs
}

// ============ 障碍避让（建筑、水体） ============
//
// 几何规划是把打卡点按顺序用弧线串起来，纯几何，不看地面有什么。校区里
// 打卡点分属不同楼群，弧线直接从楼中间穿过去，地图上一眼假。
//
// 做法分两层：
//   1. 逐点：落在多边形内部的点，沿最近边推到边界外 margin
//   2. 逐段：线段横穿多边形（两端都在外面）时，插一段贴边绕行
// 第二层是必须的——采样间隔 8m，30m 宽的楼可能两端都在外面而中间穿墙。

/// 点是否严格落在多边形内部（射线法）。
#[must_use]
pub fn point_in_poly(poly: &[(f64, f64)], p: (f64, f64)) -> bool {
    if poly.len() < 3 {
        return false;
    }
    let mut inside = false;
    let mut j = poly.len() - 1;
    for i in 0..poly.len() {
        let (yi, xi) = poly[i];
        let (yj, xj) = poly[j];
        if (yi > p.0) != (yj > p.0) {
            let t = (p.0 - yi) / (yj - yi);
            if p.1 < xi + t * (xj - xi) {
                inside = !inside;
            }
        }
        j = i;
    }
    inside
}

/// 点到线段的最近点及其距离（米）。
fn closest_on_seg(a: (f64, f64), b: (f64, f64), p: (f64, f64)) -> ((f64, f64), f64) {
    let mlat = m_per_deg_lat(p.0).max(1.0);
    let mlng = m_per_deg_lng(p.0).max(1.0);
    let ay = a.0 * mlat;
    let ax = a.1 * mlng;
    let by = b.0 * mlat;
    let bx = b.1 * mlng;
    let py = p.0 * mlat;
    let px = p.1 * mlng;
    let dy = by - ay;
    let dx = bx - ax;
    let len2 = dy * dy + dx * dx;
    let t = if len2 < 1e-9 {
        0.0
    } else {
        (((py - ay) * dy + (px - ax) * dx) / len2).clamp(0.0, 1.0)
    };
    let qy = ay + t * dy;
    let qx = ax + t * dx;
    (
        ((qy / mlat), (qx / mlng)),
        ((py - qy).powi(2) + (px - qx).powi(2)).sqrt(),
    )
}

/// 把落在多边形内的点推到边界外 `margin_m`。
fn push_out(poly: &[(f64, f64)], p: (f64, f64), margin_m: f64) -> Option<(f64, f64)> {
    if !point_in_poly(poly, p) {
        return None;
    }
    // 找最近的一条边，从最近点沿「远离多边形」的方向推出去
    let mut best = f64::MAX;
    let mut nearest = p;
    for i in 0..poly.len() {
        let a = poly[i];
        let b = poly[(i + 1) % poly.len()];
        let (q, d) = closest_on_seg(a, b, p);
        if d < best {
            best = d;
            nearest = q;
        }
    }
    let mlat = m_per_deg_lat(p.0).max(1.0);
    let mlng = m_per_deg_lng(p.0).max(1.0);
    // 方向必须是「从 p 指向最近边点」再延伸出去。
    // 原来写成 nearest + (p - nearest) * k，那是往楼里推，越推越深。
    if best < 1e-6 {
        // 正好压在边上：用「远离多边形质心」当外法向
        let (cy, cx) = poly
            .iter()
            .fold((0.0, 0.0), |acc, q| (acc.0 + q.0, acc.1 + q.1));
        let cy = cy / poly.len() as f64;
        let cx = cx / poly.len() as f64;
        let (ny, nx) = (p.0 - cy, p.1 - cx);
        let nl = (ny * ny + nx * nx).sqrt().max(1e-12);
        return Some((
            p.0 + ny / nl * margin_m / mlat,
            p.1 + nx / nl * margin_m / mlng,
        ));
    }
    let dy = nearest.0 - p.0;
    let dx = nearest.1 - p.1;
    let k = (best + margin_m) / best;
    Some((p.0 + dy * k, p.1 + dx * k))
}

/// 线段是否与多边形某条边严格相交（端点重合不算）。
fn seg_crosses_poly(a: (f64, f64), b: (f64, f64), poly: &[(f64, f64)]) -> bool {
    for i in 0..poly.len() {
        let c = poly[i];
        let d = poly[(i + 1) % poly.len()];
        if seg_intersect(a, b, c, d) {
            return true;
        }
    }
    false
}

fn seg_intersect(a: (f64, f64), b: (f64, f64), c: (f64, f64), d: (f64, f64)) -> bool {
    let orient = |p: (f64, f64), q: (f64, f64), r: (f64, f64)| -> f64 {
        (q.0 - p.0) * (r.1 - p.1) - (q.1 - p.1) * (r.0 - p.0)
    };
    let o1 = orient(a, b, c);
    let o2 = orient(a, b, d);
    let o3 = orient(c, d, a);
    let o4 = orient(c, d, b);
    let eps = 1e-15;
    o1 * o2 < -eps && o3 * o4 < -eps
}

/// 线段的绕行方案：a → 贴边顶点序列 → b。
///
/// 只处理「两端都在多边形外」的情况。把顶点按在 a→b 的哪一侧分组，
/// 各组沿 a→b 投影排序，得到左右两条候选，取不穿墙且较短的那条。
fn detour_around(
    a: (f64, f64),
    b: (f64, f64),
    poly: &[(f64, f64)],
    margin_m: f64,
) -> Option<Vec<(f64, f64)>> {
    if poly.len() < 3 {
        return None;
    }
    let mlat = m_per_deg_lat(a.0).max(1.0);
    let mlng = m_per_deg_lng(a.0).max(1.0);
    // 外扩：顶点沿质心方向外推 margin
    let (cy, cx) = poly
        .iter()
        .fold((0.0, 0.0), |acc, p| (acc.0 + p.0, acc.1 + p.1));
    let cy = cy / poly.len() as f64;
    let cx = cx / poly.len() as f64;
    let grown: Vec<(f64, f64)> = poly
        .iter()
        .map(|p| {
            let dy = (p.0 - cy) * mlat;
            let dx = (p.1 - cx) * mlng;
            let dl = (dy * dy + dx * dx).sqrt().max(1e-9);
            (
                p.0 + dy / dl * margin_m / mlat,
                p.1 + dx / dl * margin_m / mlng,
            )
        })
        .collect();

    let diry = (b.0 - a.0) * mlat;
    let dirx = (b.1 - a.1) * mlng;
    let proj = |p: (f64, f64)| -> f64 { (p.0 - a.0) * mlat * diry + (p.1 - a.1) * mlng * dirx };
    let side = |p: (f64, f64)| -> f64 { diry * (p.1 - a.1) * mlng - dirx * (p.0 - a.0) * mlat };

    let mut cands: Vec<Vec<(f64, f64)>> = Vec::new();
    for want_left in [true, false] {
        let mut vs: Vec<(f64, f64)> = grown
            .iter()
            .copied()
            .filter(|p| {
                let sd = side(*p);
                if want_left { sd > 0.0 } else { sd < 0.0 }
            })
            .collect();
        if vs.is_empty() {
            continue;
        }
        vs.sort_by(|p, q| {
            proj(*p)
                .partial_cmp(&proj(*q))
                .unwrap_or(std::cmp::Ordering::Equal)
        });
        let mut path = vec![a];
        path.extend(vs);
        path.push(b);
        // 每一段都不能再穿墙
        let clean = path
            .windows(2)
            .all(|w| !seg_crosses_poly(w[0], w[1], &grown));
        if clean {
            cands.push(path);
        }
    }
    cands.into_iter().min_by(|p, q| {
        path_len(p)
            .partial_cmp(&path_len(q))
            .unwrap_or(std::cmp::Ordering::Equal)
    })
}

/// 整条折线避让障碍：逐点推出 + 逐段绕行。
///
/// 返回新点列。避不开的部分保持原样（宁可穿一次也不要整条轨迹断掉）。
#[expect(
    clippy::unwrap_used,
    reason = "non-empty is guaranteed by the guard above"
)]
#[must_use]
pub fn avoid_blockers(
    points: &[(f64, f64)],
    blockers: &[Vec<(f64, f64)>],
    margin_m: f64,
) -> Vec<(f64, f64)> {
    if points.len() < 2 || blockers.is_empty() {
        return points.to_vec();
    }
    // 只留下真正有面积的局部障碍：
    // - 退化成一个点或一条线的 way 丢掉；
    // - 比轨迹自身尺度大得多的多边形丢掉——典型是跨区河道被错闭合成几十公里
    //   的巨大多边形：`detour_around` 会把它的顶点按投影全串进绕行路线，地图上
    //   就是一个横跨全区的大环（与路网/围栏/打卡点都无关）；`push_out` 也会把
    //   点甩到远处边界；
    //    （整条路线都在巨面里的情形同样由尺寸护栏拦住：巨面跨度远大于轨迹尺度。）
    let route_span_m = point_span_m(points);
    let polys: Vec<&Vec<(f64, f64)>> = blockers
        .iter()
        .filter(|p| p.len() >= 3 && point_span_m(p) > 4.0)
        .filter(|p| plausible_blocker(p, route_span_m))
        .collect();
    if polys.is_empty() {
        return points.to_vec();
    }

    // 第一步：把所有落在楼里的点推出去。
    //
    // 顺序很关键。先推再查段——否则「进入楼体」那一段的终点在楼里、
    // 「离开楼体」那一段的起点在楼里，两段都会被跳过，结果一个绕行点
    // 都不插，整条线照样穿墙（实测 400 点进去 400 点出来，什么都没变）。
    let mut pre: Vec<(f64, f64)> = points.to_vec();
    for p in &mut pre {
        for poly in &polys {
            if let Some(q) = push_out(poly, *p, margin_m) {
                *p = q;
            }
        }
    }

    // 第二步：两端都在外面的段，若仍横穿楼体就插一段贴边绕行
    let mut out: Vec<(f64, f64)> = Vec::with_capacity(pre.len());
    out.push(pre[0]);
    for i in 1..pre.len() {
        let (a, b) = (pre[i - 1], pre[i]);
        let mut cur = a;
        let mut hits: Vec<&Vec<(f64, f64)>> = polys
            .iter()
            .copied()
            .filter(|poly| {
                !point_in_poly(poly, cur)
                    && !point_in_poly(poly, b)
                    && seg_crosses_poly(cur, b, poly)
            })
            .collect();
        hits.sort_by(|p, q| {
            let dp = closest_on_seg(cur, b, p[0]).1;
            let dq = closest_on_seg(cur, b, q[0]).1;
            dp.partial_cmp(&dq).unwrap_or(std::cmp::Ordering::Equal)
        });
        for poly in hits {
            if !point_in_poly(poly, cur)
                && seg_crosses_poly(cur, b, poly)
                && let Some(path) = detour_around(cur, b, poly, margin_m)
            {
                for p in path.into_iter().skip(1) {
                    if p != b {
                        out.push(p);
                    }
                }
                cur = *out.last().unwrap();
            }
        }
        out.push(b);
    }

    // 第三步：绕行点可能又贴到别的楼，再推一次
    for p in &mut out {
        for poly in &polys {
            if let Some(q) = push_out(poly, *p, margin_m) {
                *p = q;
            }
        }
    }
    out
}

/// 只把落在多边形内的点推出去，**不插点、不动点数、不改时间戳**。
///
/// 给「折线避让 → 沿弧长重新取点」之后的兜底用：重新取的点落在原折线的
/// 弦上，两条弦的交点会切进多边形角部（实测修好坐标系和预览之后，158 个
/// 上报点里仍有 2 个在禁区里，最近边界 0.6 m——视觉上就是线还擦着楼角）。
/// 这里逐点做一次最小位移推出，点数不变，所以后面按索引对时间戳的映射
/// 依然成立。
///
/// 返回被推动的点数。
pub fn nudge_outside(
    points: &mut [(f64, f64)],
    blockers: &[Vec<(f64, f64)>],
    margin_m: f64,
) -> usize {
    if points.is_empty() || blockers.is_empty() {
        return 0;
    }
    let route_span_m = point_span_m(points);
    let polys: Vec<&Vec<(f64, f64)>> = blockers
        .iter()
        .filter(|p| p.len() >= 3 && point_span_m(p) > 4.0)
        .filter(|p| plausible_blocker(p, route_span_m))
        .collect();
    if polys.is_empty() {
        return 0;
    }
    let mut moved = 0usize;
    for p in points.iter_mut() {
        let before = *p;
        for poly in &polys {
            if let Some(q) = push_out(poly, *p, margin_m) {
                *p = q;
            }
        }
        if *p != before {
            moved += 1;
        }
    }
    moved
}

/// `spacing_m` 是相邻扫描线的间距（米）。越小线越密、总长越长。
// route_along_fence 已接管，保留作算法参考；现在只有测试在用。
/// 带障碍的蛇形扫描。障碍（湖、河、楼）内部不铺线。
fn boustrophedon_avoiding(
    poly: &[(f64, f64)],
    spacing_m: f64,
    blockers: &[Vec<(f64, f64)>],
) -> (Vec<(f64, f64)>, usize) {
    if poly.len() < 3 || spacing_m <= 0.0 {
        return (Vec::new(), 0);
    }
    let lat_min = poly.iter().map(|p| p.0).fold(f64::MAX, f64::min);
    let lat_max = poly.iter().map(|p| p.0).fold(f64::MIN, f64::max);
    let mlat = m_per_deg_lat(f64::midpoint(lat_min, lat_max)).max(1.0);
    let dlat = spacing_m / mlat;

    let mut pts = Vec::new();
    let mut line_idx = 0usize;
    let mut lat = lat_min + dlat / 2.0;
    let mut forward = true;

    while lat < lat_max {
        let xs = scan_intersections(poly, lat);
        // 交点成对出现，逐段填充（支持凹多边形）
        for pair in xs.chunks(2) {
            if pair.len() < 2 {
                break;
            }
            let (mut x0, mut x1) = (pair[0], pair[1]);
            // 被障碍盖住的区间直接跳过——不然轨迹从湖面上划过去
            let mid = f64::midpoint(x0, x1);
            if blockers.iter().any(|b| contains(b, lat, mid)) {
                continue;
            }
            if !forward {
                std::mem::swap(&mut x0, &mut x1);
            }
            // 换线时必须补本行起点：只比较经度会漏判——换行时经度本来就相同
            // （都在同一侧），纬度却变了，跳过后会从上一行末端斜穿到本行起点。
            pts.push((lat, x0));
            pts.push((lat, x1));
        }
        forward = !forward;
        line_idx += 1;
        lat += dlat;
    }
    (pts, line_idx)
}

/// 点集的南北跨度（米），用来定外扩量。
fn point_span_m(pts: &[(f64, f64)]) -> f64 {
    if pts.len() < 2 {
        return 0.0;
    }
    let mlat = m_per_deg_lat(pts[0].0).max(1.0);
    let mlng = m_per_deg_lng(pts[0].0).max(1.0);
    let dlat = pts.iter().map(|p| p.0).fold(f64::MIN, f64::max)
        - pts.iter().map(|p| p.0).fold(f64::MAX, f64::min);
    let dlng = pts.iter().map(|p| p.1).fold(f64::MIN, f64::max)
        - pts.iter().map(|p| p.1).fold(f64::MAX, f64::min);
    ((dlat * mlat).powi(2) + (dlng * mlng).powi(2)).sqrt()
}

/// 障碍多边形是否在「局部障碍」的合理尺寸内。
///
/// 跨区河道被错闭合成巨大多边形时，`detour_around` 会把它的全部顶点按投影
/// 串进绕行路线（几十公里的大环），`push_out` 也会把点甩到远处边界。超过
/// 轨迹自身尺度的 4 倍 + 300m 的多边形不再当作局部障碍（正常楼/湖/施工区
/// 都在这个范围内）。数据入口处另有一道 `roadnet::sanitize_polygons`。
fn plausible_blocker(poly: &[(f64, f64)], route_span_m: f64) -> bool {
    point_span_m(poly) <= route_span_m * 4.0 + 300.0
}

/// 折线总长（米）。
#[must_use]
pub fn path_len(pts: &[(f64, f64)]) -> f64 {
    pts.windows(2).map(|w| distance(w[0], w[1])).sum()
}

/// 在围栏内规划一条长度接近 `want_m` 的路线。
///
/// 不靠调扫描间距——间距只能取「几条线」，总长是跳变的（800m 的目标只能拿到
/// 850m 或 1284m，中间没有解）。改成先铺一条足够密的蛇形路径，再沿路径走到
/// 目标长度为止。这样长度是连续可控的。
///
/// # Errors
///
/// 失败时返回 [`Error`]：`ErrorKind` 区分登录态、限频、网络、厂商拒绝、围栏几何
/// 与本机 IO，调用方按类别决定提示与是否重试。
pub fn route_in_fence(fence: &[(f64, f64)], want_m: f64) -> Result<FenceRoute, Error> {
    route_in_fence_with(fence, want_m, &[])
}

/// 带必经点的版本。
///
/// 打卡点必须被轨迹经过（服务端按「轨迹点离打卡点多近」判定命中），所以
/// 蛇形不能从围栏一头漫无目的地铺——2000m 的里程在 1km 高的围栏里只够铺两三行，
/// 铺在最南边就离北边的打卡点 700 多米远，五个点全部 MISS。
///
/// 做法：先用必经点算出包围盒，在盒内（再和围栏求交）铺蛇形，最后把路径
/// 整体平移到覆盖所有必经点。
///
/// # Errors
///
/// 失败时返回 [`Error`]：`ErrorKind` 区分登录态、限频、网络、厂商拒绝、围栏几何
/// 与本机 IO，调用方按类别决定提示与是否重试。
pub fn route_in_fence_with(
    fence: &[(f64, f64)],
    want_m: f64,
    must: &[(f64, f64)],
) -> Result<FenceRoute, Error> {
    route_in_fence_avoiding(fence, want_m, must, &[])
}

/// 带障碍的版本：湖、河、池塘等区域不铺线。
///
/// # Errors
///
/// 失败时返回 [`Error`]：`ErrorKind` 区分登录态、限频、网络、厂商拒绝、围栏几何
/// 与本机 IO，调用方按类别决定提示与是否重试。
pub fn route_in_fence_avoiding(
    fence: &[(f64, f64)],
    want_m: f64,
    must: &[(f64, f64)],
    blockers: &[Vec<(f64, f64)>],
) -> Result<FenceRoute, Error> {
    if fence.len() < 3 {
        return Err(ErrorKind::fence("围栏点数不足，无法规划".into()));
    }
    if want_m <= 0.0 {
        return Err(ErrorKind::fence("目标里程必须为正".into()));
    }

    // 只保留真正落在围栏内的必经点
    let must_inside: Vec<(f64, f64)> = must
        .iter()
        .copied()
        .filter(|p| contains(fence, p.0, p.1))
        .collect();

    // 有必经点时，蛇形范围收缩到「必经点包围盒」与「围栏」的交集，
    // 这样里程才会花在打卡点附近，而不是花在没人去的角落。
    let work_area: Vec<(f64, f64)> = if must_inside.len() >= 2 {
        // 外扩要够：钉点必须落在扫描线覆盖的区域内，否则会撕出几百米的直线跳跃
        let pad_m = 15.0_f64.max(point_span_m(&must_inside) * 0.35);
        let mlat = m_per_deg_lat(must_inside[0].0).max(1.0);
        let mlng = m_per_deg_lng(must_inside[0].0).max(1.0);
        let lat_min = must_inside.iter().map(|p| p.0).fold(f64::MAX, f64::min) - pad_m / mlat;
        let lat_max = must_inside.iter().map(|p| p.0).fold(f64::MIN, f64::max) + pad_m / mlat;
        let lng_min = must_inside.iter().map(|p| p.1).fold(f64::MAX, f64::min) - pad_m / mlng;
        let lng_max = must_inside.iter().map(|p| p.1).fold(f64::MIN, f64::max) + pad_m / mlng;
        let box_poly = vec![
            (lat_min, lng_min),
            (lat_min, lng_max),
            (lat_max, lng_max),
            (lat_max, lng_min),
        ];
        // 这里**不做**围栏求交：直接拿包围盒当扫描范围，越界的采样点由后面
        // 的围栏过滤掉。早先注释写着「用围栏裁掉盒子的越界部分」，但那段裁剪
        // 并不存在（`box_poly` 只算出来就被丢弃），别按注释去找那段逻辑。
        let _ = &box_poly;
        box_poly
    } else {
        shrink(fence, EDGE_MARGIN_M)
    };

    let inner = work_area;
    let lat_min = inner.iter().map(|p| p.0).fold(f64::MAX, f64::min);
    let lat_max = inner.iter().map(|p| p.0).fold(f64::MIN, f64::max);
    let heat_m = (lat_max - lat_min) * m_per_deg_lat(f64::midpoint(lat_min, lat_max));
    if heat_m < 10.0 {
        return Err(ErrorKind::fence(format!(
            "围栏太窄（南北 {heat_m:.0}m），放不下轨迹"
        )));
    }

    let mlat = m_per_deg_lat(f64::midpoint(lat_min, lat_max)).max(1.0);
    let mlng = m_per_deg_lng(f64::midpoint(lat_min, lat_max)).max(1.0);
    let area_m2 = polygon_area(&inner) * mlat * mlng;

    // 铺密一点：间距取「15m」和「能塞下的最密」二者较大值
    let spacing = 15.0f64.max(heat_m / 400.0);
    let (dense, lines) = boustrophedon_avoiding(&inner, spacing, blockers);
    if dense.len() < 2 {
        return Err(ErrorKind::fence("围栏内没能生成扫描线".into()));
    }
    let dense_len = path_len(&dense);
    if dense_len < want_m {
        return Err(ErrorKind::fence(format!(
            "围栏面积不够：内缩后约 {area_m2:.0} m²，铺满只有 {dense_len:.0} m 轨迹（目标 {want_m:.0} m）\n\
             换个更小的目标里程，或者确认围栏是否正确"
        )));
    }

    // 沿密路径走 `walk` 米，返回折线和实际长度
    let walk_to = |walk: f64| -> (Vec<(f64, f64)>, f64) {
        let mut pts: Vec<(f64, f64)> = vec![dense[0]];
        let mut acc = 0.0;
        for w in dense.windows(2) {
            let d = distance(w[0], w[1]);
            if acc + d >= walk {
                let t = ((walk - acc) / d).clamp(0.0, 1.0);
                pts.push((
                    w[0].0 + (w[1].0 - w[0].0) * t,
                    w[0].1 + (w[1].1 - w[0].1) * t,
                ));
                acc = walk;
                break;
            }
            pts.push(w[1]);
            acc += d;
        }
        (pts, acc)
    };

    // 闭合要占里程，但「回起点的距离」取决于走到哪里，是个不动点问题：
    // 走 want-back 得到新终点 → 新 back 又变了。迭代几次就收敛得差不多了。
    // 不预留会超（2000 跑成 2320），只迭代一次又会欠（2000 跑成 1803）。
    let mut target = want_m;
    let mut best: Option<(Vec<(f64, f64)>, f64)> = None;
    for _ in 0..6 {
        let (mut pts, acc) = walk_to(target.max(1.0));
        let total = match (pts.first(), pts.last()) {
            (Some(&a), Some(&b)) => {
                let back = distance(b, a);
                // 绕回起点的距离占比太小时才闭合。小围栏上这段能占到 40%，
                // 硬闭合会把目标里程压得对不上，不如留个开环——
                // 服务端按累计里程判定，开环不会因此变无效。
                if back > 1.0 && back <= want_m * 0.12 {
                    pts.push(a);
                    acc + back
                } else {
                    acc
                }
            }
            _ => acc,
        };
        let err = (total - want_m).abs();
        if best.as_ref().is_none_or(|b| err < b.1) {
            best = Some((pts, total));
        }
        if err < want_m * 0.01 {
            break;
        }
        // 按误差修正：跑长了就少走，跑短了多走。
        // 上限给到 want_m * 1.15：不闭合时 target 就是真实里程，不受闭合距离挤压。
        target = (target - (total - want_m)).clamp(want_m * 0.3, want_m * 1.15);
    }

    let (points, _length_m) = best.ok_or_else(|| ErrorKind::fence("围栏内规划失败".into()))?;

    // 把必经点钉进折线，保证轨迹真的穿过打卡点。
    //
    // 钉点会把折线拐出去再拐回来，长度随之变长（实测 2000m 能涨到 2551m）。
    // 所以先量一次钉点带来的增量，按缺口重新规划，再钉一次。
    // 钉点的增量取决于点位相对路径的位置，第一次估不准——缩短后重规划，
    // 路径变了，增量也跟着变。迭代几次取最接近目标的那个。
    let points = if must_inside.is_empty() {
        points
    } else {
        let mut best_pin: Option<(Vec<(f64, f64)>, f64)> = None;
        let mut target = want_m;
        for _ in 0..5 {
            let base = if (target - want_m).abs() < 1.0 {
                points.clone()
            } else {
                match route_in_fence_with(fence, target.max(want_m * 0.3), &[]) {
                    Ok(r) => r.points,
                    Err(_) => break,
                }
            };
            let pinned = pin_checkpoints(&base, &must_inside);
            let len = path_len(&pinned);
            let err = (len - want_m).abs();
            if best_pin.as_ref().is_none_or(|b| err < b.1) {
                best_pin = Some((pinned, err));
            }
            if err < want_m * 0.03 {
                break;
            }
            target = (target - (len - want_m)).clamp(want_m * 0.3, want_m * 1.5);
        }
        best_pin.map(|b| b.0).unwrap_or(points)
    };
    let length_m = path_len(&points);

    Ok(FenceRoute {
        points,
        length_m,
        lines,
    })
}

/// 转角倒圆：把折线的尖角换成圆弧。
///
/// 蛇形扫描出来是 `_|_|_|_|` 这种直角折线，在地图上一眼就是机器画的。
/// 人跑步拐弯是弧线，哪怕原地折返也有个半径。
///
/// `radius_m` 是倒圆半径，超过半边长就自动收敛。
///
/// # Panics
///
/// 只在内部不变量被破坏时 panic（下标依赖调用方已校验的长度）；
/// 通过公开入口的正常输入不会走到。
#[must_use]
pub fn round_corners(path: &[(f64, f64)], radius_m: f64, seg_per_corner: usize) -> Vec<(f64, f64)> {
    if path.len() < 3 || radius_m <= 0.0 || seg_per_corner == 0 {
        return path.to_vec();
    }
    let mut out = vec![path[0]];
    for i in 1..path.len() - 1 {
        let (a, b, c) = (path[i - 1], path[i], path[i + 1]);
        let ab = distance(a, b);
        let bc = distance(b, c);
        if ab < 1e-6 || bc < 1e-6 {
            out.push(b);
            continue;
        }
        // 倒圆半径不能超过任一边的一半
        let r = radius_m.min(ab / 2.0).min(bc / 2.0);
        if r < 0.5 {
            out.push(b);
            continue;
        }
        // 从 b 沿两边各退 r 米，得到切点
        let ka = r / ab;
        let kc = r / bc;
        let p1 = (b.0 + (a.0 - b.0) * ka, b.1 + (a.1 - b.1) * ka);
        let p2 = (b.0 + (c.0 - b.0) * kc, b.1 + (c.1 - b.1) * kc);
        // 用二次贝塞尔近似圆弧，控制点就是顶点 b
        for k in 0..=seg_per_corner {
            let t = k as f64 / seg_per_corner as f64;
            let u = 1.0 - t;
            out.push((
                u * u * p1.0 + 2.0 * u * t * b.0 + t * t * p2.0,
                u * u * p1.1 + 2.0 * u * t * b.1 + t * t * p2.1,
            ));
        }
    }
    #[expect(
        clippy::unwrap_used,
        reason = "non-empty is guaranteed by the guard above"
    )]
    out.push(*path.last().unwrap());
    out
}

/// 给路径叠一层低频摆动。
///
/// 人跑步不会精确贴线，会有横向漂移（避让行人、贴着路边）。用几段不同频率
/// 的正弦叠加，平均值为零，不改变起终点和总长度太多。
#[must_use]
pub fn add_wander(
    path: &[(f64, f64)],
    amp_m: f64,
    wavelength_m: f64,
    seed: u64,
) -> Vec<(f64, f64)> {
    if path.len() < 3 || amp_m <= 0.0 || wavelength_m <= 1.0 {
        return path.to_vec();
    }
    // 先算累计弧长，摆动按弧长走，不按点数
    let mut acc = vec![0.0f64; path.len()];
    for i in 1..path.len() {
        acc[i] = acc[i - 1] + distance(path[i - 1], path[i]);
    }
    let total = acc[path.len() - 1];
    if total < 1.0 {
        return path.to_vec();
    }
    // 三个不成整数比的频率，避免周期性太明显
    let ph1 = (seed % 1000) as f64 / 1000.0 * std::f64::consts::TAU;
    let ph2 = (seed % 997) as f64 / 997.0 * std::f64::consts::TAU;

    let mut out = Vec::with_capacity(path.len());
    for i in 0..path.len() {
        // 切线方向。必须先把度换算成米——纬度和经度的度长差了 1.65 倍，
        // 直接拿度当向量算，法向会歪到天涯海角（实测把点推到 108km 外）。
        let (dlat, dlng) = if i + 1 < path.len() {
            (path[i + 1].0 - path[i].0, path[i + 1].1 - path[i].1)
        } else {
            (path[i].0 - path[i - 1].0, path[i].1 - path[i - 1].1)
        };
        let mlat = m_per_deg_lat(path[i].0).max(1.0);
        let mlng = m_per_deg_lng(path[i].0).max(1.0);
        let (dy_m, dx_m) = (dlat * mlat, dlng * mlng);
        let len_m = (dy_m * dy_m + dx_m * dx_m).sqrt().max(1e-9);
        // 法向（左转 90 度），仍是米
        let (ny_m, nx_m) = (-dx_m / len_m, dy_m / len_m);

        let s = acc[i];
        let w = amp_m
            * (0.6 * (s / wavelength_m * std::f64::consts::TAU + ph1).sin()
                + 0.3 * (s / (wavelength_m * 2.7) * std::f64::consts::TAU + ph2).sin()
                + 0.1 * (s / (wavelength_m * 7.3) * std::f64::consts::TAU).sin());

        // 首尾不摆动，保证起终点精确
        let fade = if i == 0 || i + 1 == path.len() {
            0.0
        } else {
            let head = (s / 20.0).min(1.0);
            let tail = ((total - s) / 20.0).min(1.0);
            head.min(tail)
        };

        // 米的偏移再换算回度
        out.push((
            path[i].0 + ny_m * w * fade / mlat,
            path[i].1 + nx_m * w * fade / mlng,
        ));
    }
    out
}

/// 沿边界绕圈最多几圈：再多就明显是机器绕圈了。
pub const MAX_FENCE_LAPS: f64 = 3.0;

/// 沿边界内缩跑的一圈长度与可生成上限（米）。
///
/// 圈数被 [`MAX_FENCE_LAPS`] 卡住，所以目标里程超过 `3 × 周长` 时无论怎么
/// 生成都到不了。规划前把这个数说出来，用户才知道该把目标调到多少，
/// 而不是只看到「偏差 -29.9%」以为生成器坏了（#21）。
#[must_use]
pub fn along_fence_capacity(fence: &[(f64, f64)], inset_m: f64) -> (f64, f64) {
    let one_lap = path_len(&shrink(fence, inset_m));
    (one_lap, one_lap * MAX_FENCE_LAPS)
}

/// 沿围栏边界内缩跑。
///
/// OSM 在多数校园里几乎是空的（实测某个校区整片只有 1 个 landuse 标签），
/// 拿不到道路和水域，就没法判断哪里能走哪里是湖。但**围栏边界一定是可走的**
/// ——学校圈地时边界就是围墙或道路。
///
/// 所以最稳的路线是贴着围栏内缩若干米跑圈：不会穿水、不会穿楼，形状也像
/// 人绕着校园跑。里程不够就再来一圈。
///
/// # Errors
///
/// 失败时返回 [`Error`]：`ErrorKind` 区分登录态、限频、网络、厂商拒绝、围栏几何
/// 与本机 IO，调用方按类别决定提示与是否重试。
pub fn route_along_fence(
    fence: &[(f64, f64)],
    want_m: f64,
    inset_m: f64,
    must: &[(f64, f64)],
) -> Result<FenceRoute, Error> {
    if fence.len() < 3 {
        return Err(ErrorKind::fence("围栏点数不足".into()));
    }
    if want_m <= 0.0 {
        return Err(ErrorKind::fence("目标里程必须为正".into()));
    }
    let ring = shrink(fence, inset_m);
    let one_lap = path_len(&ring);
    if one_lap < 20.0 {
        return Err(ErrorKind::fence(format!(
            "内缩后周长只有 {one_lap:.0}m，太短"
        )));
    }

    // 圈数：想跑够里程，但不要超过 3 圈（再多就明显是机器绕圈了）
    let laps = (want_m / one_lap).ceil().clamp(1.0, MAX_FENCE_LAPS);
    let mut points: Vec<(f64, f64)> = Vec::new();
    let mut acc = 0.0;
    for lap in 0..laps as usize {
        let mut step = ring.clone();
        // 偶数圈反向走，避免和上一圈完全重合
        if lap % 2 == 1 {
            step.reverse();
        }
        // 第一圈也要按目标截断——不然跑 1500m 的目标会走满整圈 3300m
        let skip = usize::from(!points.is_empty());
        for &p in step.iter().skip(skip) {
            if acc >= want_m {
                break;
            }
            if let Some(&last) = points.last() {
                acc += distance(last, p);
            }
            points.push(p);
        }
        if acc >= want_m {
            break;
        }
    }

    // 打卡点：环形路径上找最近的顶点插进去
    if !must.is_empty() {
        for &m in must {
            let mut best_i = 0;
            let mut bd = f64::MAX;
            for (i, &p) in points.iter().enumerate() {
                let d = distance(p, m);
                if d < bd {
                    bd = d;
                    best_i = i;
                }
            }
            // 只在内缩环附近生成支线，不硬跳过去
            if bd < 150.0 {
                points.insert(best_i + 1, m);
            }
        }
    }

    let length_m = path_len(&points);
    Ok(FenceRoute {
        points,
        length_m,
        lines: laps as usize,
    })
}

/// 按给定顺序穿过所有必经点，凑够里程。
///
/// 服务端判「按顺序通过所有点位」用的是点位数组顺序，而数组顺序不一定
/// 是地理上的环形顺序——实测某校的 5 个点是「东→西→更西→东→中间」的
/// 锯齿，绕圈永远对不上。所以骨架必须按顺序串。
///
/// 走法：每两个点之间走一条绕行弧（不是直线），弧朝围栏内侧鼓出，这样
/// 既按顺序经过，又不会横穿整个校区。里程不够就在最后两个点之间多绕。
#[expect(
    clippy::unwrap_used,
    reason = "non-empty is guaranteed by the guard above"
)]
pub fn route_through_in_order(
    fence: &[(f64, f64)],
    want_m: f64,
    must: &[(f64, f64)],
    seed: u64,
) -> Result<FenceRoute, Error> {
    if must.len() < 2 {
        return Err(ErrorKind::fence("至少两个必经点".into()));
    }
    if want_m <= 0.0 {
        return Err(ErrorKind::fence("目标里程必须为正".into()));
    }
    // 硬防护：必经点必须落在这个围栏附近。
    //
    // 踩过：CLI 没传中心点，锚点是 (0,0)，围栏兜底选了 2677 公里外的学校，
    // 这里照样往下算，鼓出量按段长放大，最后生成 7640 公里、152 万个点。
    for m in must {
        if !contains(fence, m.0, m.1) {
            let d = crate::track::geo::distance(*m, fence[0]);
            if d > 5000.0 {
                return Err(ErrorKind::fence(format!(
                    "必经点 ({:.5},{:.5}) 距围栏起点 {d:.0}m，不在同一个校区，拒绝规划",
                    m.0, m.1
                )));
            }
        }
    }
    // 目标里程上限：42 公里是项目硬上限
    if want_m > 42_000.0 {
        return Err(ErrorKind::fence(format!(
            "目标里程 {want_m:.0}m 超过 42000m 上限"
        )));
    }

    let mut rng = seed | 1;
    let mut next = || {
        rng ^= rng << 13;
        rng ^= rng >> 7;
        rng ^= rng << 17;
        rng
    };

    let mut points: Vec<(f64, f64)> = vec![must[0]];
    // 必经点按顺序串成**一个闭环**（末点回到首点）：补里程时绕这个圈跑，
    // 每圈都按同样的顺序再过一遍这些点（顺序闸只看首次经过）。
    let mut closed: Vec<(f64, f64)> = must.to_vec();
    closed.push(must[0]);
    let legs = closed.len() - 1;

    // 先按顺序把点串起来，每段用一条鼓出的弧
    for i in 0..legs {
        let (a, b) = (closed[i], closed[i + 1]);
        let d = distance(a, b);
        if d < 1.0 {
            points.push(b);
            continue;
        }
        // 弧的鼓出量。
        //
        // 原来是段长的 35%、夹在 30~180m。实测打卡点全是「某栋楼的某方位」
        // （秋实城东南、2 号楼西、杏林3栋北…），彼此隔着一两栋楼，
        // 180m 的鼓出量会让弧从校园正中兜过去，横穿整片建筑群。
        //
        // 压到段长的 18%、上限 60m：弧只做轻微避让，主体贴近两点连线，
        // 看起来像绕开一个花坛而不是从教学楼中间穿过去。
        // 想更直就设 PACE_BULGE_MAX=0（配置 run.bulge_max）；范围在加载时校验。
        let bulge_max = crate::config::global().run.bulge_max;
        let bulge = (d * 0.18).clamp(8.0, bulge_max.max(8.0));
        // 鼓向：朝围栏中心那一侧，别跑到围栏外面
        let cx = fence.iter().map(|p| p.0).sum::<f64>() / fence.len() as f64;
        let cy = fence.iter().map(|p| p.1).sum::<f64>() / fence.len() as f64;
        let mid = (f64::midpoint(a.0, b.0), f64::midpoint(a.1, b.1));
        let to_center = (cx - mid.0, cy - mid.1);
        let seg = (b.0 - a.0, b.1 - a.1);
        let mlat = m_per_deg_lat(a.0).max(1.0);
        let mlng = m_per_deg_lng(a.0).max(1.0);
        let cross = seg.0 * to_center.1 - seg.1 * to_center.0;
        let sign = if cross > 0.0 { 1.0 } else { -1.0 };
        // 段法向（米制），再乘上鼓出量和方向
        let (sy, sx) = (seg.0 * mlat, seg.1 * mlng);
        let slen = (sy * sy + sx * sx).sqrt().max(1e-9);
        let (ny, nx) = (-sx / slen * sign, sy / slen * sign);

        // 二次贝塞尔：控制点在弧顶
        let ctrl = (mid.0 + ny * bulge / mlat, mid.1 + nx * bulge / mlng);
        // 避让：这一段弧不能从「还没轮到」的点位旁边擦过去。
        //
        // 真实打卡点里 P1 和 P4 只隔 106m，第一段弧鼓出来就会从 P4 边上过，
        // 服务端按「按顺序通过所有点位」判定时会认为 P4 提前通过了，
        // 后面的顺序全乱。检测到就反向弯曲（换另一侧），仍冲突就压平。
        // 「后续点位」= 闭环里排在它后面的点；末尾那个重复的起点不算
        // （否则第一段弧会被迫绕开起点自己）。
        let later: Vec<(f64, f64)> = if i + 2 < closed.len() - 1 {
            closed[i + 2..closed.len() - 1].to_vec()
        } else {
            Vec::new()
        };
        let grazes = |c: (f64, f64)| -> bool {
            // 沿曲线采样看有没有蹭到后续点位
            for k in 1..12 {
                let t = f64::from(k) / 12.0;
                let u = 1.0 - t;
                let q = (
                    u * u * a.0 + 2.0 * u * t * c.0 + t * t * b.0,
                    u * u * a.1 + 2.0 * u * t * c.1 + t * t * b.1,
                );
                if later.iter().any(|m| distance(q, *m) < 30.0) {
                    return true;
                }
            }
            false
        };
        let mut ctrl = ctrl;
        if grazes(ctrl) {
            // 换到另一侧
            let alt = (mid.0 - ny * bulge / mlat, mid.1 - nx * bulge / mlng);
            ctrl = if grazes(alt) {
                // 两侧都蹭到，压平成直线
                mid
            } else {
                alt
            };
        }
        let steps = ((d / 8.0) as usize).clamp(8, 400);
        // 随机偏摆：调制的是**控制点相对中点的偏移量**，不是绝对坐标。
        //
        // 原来写成 `u²a + 2ut·wob·ctrl + t²b`——wob 乘在绝对坐标上，
        // 三个系数之和变成 u² + 2ut·wob + t²，t=0.5、wob=1.25 时是 1.1245，
        // 整个点被放大 12%。对 47.386° 的纬度就是 +5.9°，一步飘到 53°N。
        // 实测最终生成 7216 公里、49°N/129°E 的鬼轨迹。
        //
        // 正确做法：wob 只作用于 ctrl - mid，系数和恒为 1。
        let wob = 0.75 + (next() % 500) as f64 / 1000.0;
        let ctrl_lat = mid.0 + (ctrl.0 - mid.0) * wob;
        let ctrl_lng = mid.1 + (ctrl.1 - mid.1) * wob;
        for k in 1..=steps {
            let t = k as f64 / steps as f64;
            let u = 1.0 - t;
            let mut p = (
                u * u * a.0 + 2.0 * u * t * ctrl_lat + t * t * b.0,
                u * u * a.1 + 2.0 * u * t * ctrl_lng + t * t * b.1,
            );
            // 逐点避让后续打卡点。
            //
            // 上面那个 grazes() 只看 11 个采样点上的**未调制**控制点，而
            // 实际曲线被 wob 乘过（0.75~1.25），两者不是同一条线；压平
            // 成直线的兜底路径更是完全不查。结果就是某些段擦着后续点位
            // 过去，服务端按「按顺序通过所有点位」判定时认为那个点位提前
            // 通过了，顺序全乱——而日志里点位距离全是 0.1m、detect 满分区
            // 100%，看上去毫无问题。
            //
            // 改成逐点处理：每个生成出来的点，只要落在任一后续点位的
            // 安全半径内就沿径向推出去。形状会多出一处绕行，但那是真实
            // 跑者也会做的避让，比顺序判错好。
            for m in &later {
                let dd = distance(p, *m);
                if dd < 28.0 && dd > 1e-6 {
                    let scale = 28.0 / dd;
                    p.0 = m.0 + (p.0 - m.0) * scale;
                    p.1 = m.1 + (p.1 - m.1) * scale;
                }
            }
            points.push(p);
        }
        // 末端精确落在点位上
        if let Some(last) = points.last_mut() {
            *last = b;
        }
    }

    // 里程还不够：**绕这个闭环跑圈**补足。
    //
    // 原来是「在最后一点附近绕半径 45~85m 的小圈」。实测（2026-11-27，3km 目标、
    // 学校围栏 497×472m）：串完 5 个打卡点只有约 0.5km，剩下的 2.5km 全是小圈
    // 补的 —— 地图上是一团乱圈，绕行倍率 15.8×、转角 >25° 有 27 处。
    //
    // 真人跑完打卡点之后是**继续绕场地跑圈**：这里就绕着闭环跑，每圈按同样的
    // 顺序再过一遍这些点（顺序闸只看首次经过）。
    let mut total = path_len(&points);
    let mut guard = 0;
    // 总长一旦超过目标的 3 倍就停，防止补里程循环失控
    let hard_cap = want_m * 3.0 + 1000.0;
    // 补到「目标 - 容差」就收工。服务端只看点位顺序和最低里程，差 300 m 照收。
    let stop_at = (want_m - super::geo::length_tolerance(want_m)).max(want_m * 0.7);
    let lap_pts = points.clone();
    let lap_len = path_len(&lap_pts);
    if lap_len >= 20.0 {
        let cx = lap_pts.iter().map(|p| p.0).sum::<f64>() / lap_pts.len() as f64;
        let cy = lap_pts.iter().map(|p| p.1).sum::<f64>() / lap_pts.len() as f64;
        let mlat = m_per_deg_lat(cx).max(1.0);
        let mlng = m_per_deg_lng(cy).max(1.0);
        let mut lap = 0usize;
        while total < stop_at && guard < 200 && total < hard_cap {
            guard += 1;
            // 圈与圈之间横向挪几米（真人换道），免得完全重合。
            let off = (lap % 2) as f64 * 3.0;
            for &q in &lap_pts {
                let p = if off > 0.0 {
                    let dx = (q.0 - cx) / mlat;
                    let dy = (q.1 - cy) / mlng;
                    let d = (dx * dx + dy * dy).sqrt().max(1e-9);
                    (q.0 + (dx / d) * off / mlat, q.1 + (dy / d) * off / mlng)
                } else {
                    q
                };
                if !contains(fence, p.0, p.1) {
                    continue;
                }
                total += distance(*points.last().unwrap(), p);
                points.push(p);
                if total >= stop_at {
                    break;
                }
            }
            lap += 1;
        }
    }

    let length_m = path_len(&points);
    if crate::config::global().run.debug_order {
        eprintln!("[debug] 路线点数 {} 长 {:.0}m", points.len(), length_m);
        for (i, m) in must.iter().enumerate() {
            let hits: Vec<usize> = points
                .iter()
                .enumerate()
                .filter(|(_, p)| distance(**p, *m) < 5.0)
                .map(|(j, _)| j)
                .collect();
            eprintln!(
                "[debug] 打卡点{}: 命中下标 {:?}",
                i,
                &hits[..hits.len().min(8)]
            );
        }
    }
    Ok(FenceRoute {
        points,
        length_m,
        lines: must.len(),
    })
}

/// 把必经点「钉」进折线：找路径上离它最近的一段，用 A → m → B 替换 A → B。
///
/// 光靠重采样后吸附不行——吸附只能在已有采样点里挑一个最近的，采样间距 5m
/// 时最大偏差 2.5m，而服务端判定是「轨迹点离打卡点 ≤0.5m」。必须让路径真的
/// 从点位上穿过去。
#[must_use]
pub fn pin_checkpoints(path: &[(f64, f64)], must: &[(f64, f64)]) -> Vec<(f64, f64)> {
    if path.len() < 2 || must.is_empty() {
        return path.to_vec();
    }
    let mut out = path.to_vec();

    for &m in must {
        // 找最近的线段
        let (best_i, _) = nearest_segment(&out, 0, m);
        // 插在最近的段中间
        out.insert(best_i + 1, m);
    }
    out
}

/// 首个「自然命中」半径（米）。
///
/// 路线本来就是逐段穿过 `must` 串出来的，摆动（±6m）加重采样网格（半个
/// 步长 ≈2.5m）之后，真正的第一次经过仍落在点位 ~10m 内。按序回钉要找的
/// 是这次经过，而不是整条路线里离点位最近的那个顶点。
///
/// 踩过的坑：闭环路线（起点 → 各点 → 回起点）的收尾段偶尔会从靠前点位
/// 旁边擦过，加上摆动后比真正的第一次经过更近一两米（由 seed 决定）。
/// 旧实现按「全局最近」挑顶点，把 #2 钉到了收尾段（下标 396/404），
/// 之后 #3~#5 只能在剩余 7 个顶点里找，被 `nudge_to` 拽出 36~86m 的
/// 直线——地图上就是偶现的几条横跨校园的尖刺。
pub const PIN_FIRST_PASS_M: f64 = 12.0;

/// 有序回钉：按 `must` 的数组次序，依次只在上一个钉子的**之后**找最近段。
///
/// 无序遍历是所有点位各自找全程最近的那一段，于是「去 #2 的路上擦过 #4」
/// 会被优先钉在擦过的地方，#4 的首过索引就跑到 #2 前面——服务端按数组
/// 顺序判「按顺序通过所有点位」，直接失败（实测 5 个点位首过 1→4→3→2）。
///
/// 找的是 `from` 之后**第一次进入** [`PIN_FIRST_PASS_M`] 的顶点；没有自然
/// 命中才退回全程最近顶点并把距离报给调用方（距离过大说明这条路线在该
/// 次序下压根走不到那个点，调用方应当报警，而不是偷偷拉一条长直线）。
///
/// 返回 (路径, 每个点位钉上去时距路径的距离)。
#[must_use]
pub fn pin_checkpoints_in_order(
    path: &[(f64, f64)],
    must: &[(f64, f64)],
) -> (Vec<(f64, f64)>, Vec<f64>) {
    if path.len() < 2 || must.is_empty() {
        return (path.to_vec(), Vec::new());
    }
    let mut out = path.to_vec();
    let mut from = 0usize;
    let mut dists = Vec::with_capacity(must.len());
    for &m in must {
        // 找**顶点**里离它最近的那个（只找 `from` 之后的，保证次序单调）。
        //
        // 原来这里是「找最近的线段 → 把点位插进去」。路径本来就从点位上
        // 穿过时，插入等于**复制一个顶点**：相邻两点重合 ⇒ 那一处的转角
        // 算出来是 180°。实测 5 个打卡点处各有一处 >130° 的尖刺
        // （最大 152°），地图上就是几个尖刺。
        //
        // 现在改成「把最近的顶点挪到点位上，邻域按 1/(k+1) 跟着挪」：
        // 路径照样精确经过点位，但没有重复顶点，位移摊在 5 个点上就是
        // 一段平缓的弯。
        let start = from.min(out.len().saturating_sub(1));
        // 先找「第一次自然经过」：从 `start` 起第一段连续落在自然命中半径内的
        // 顶点里**最接近点位**的那个。收尾段可能更贴近靠前的点位，不能拿全局
        // 最近来定次序；也不能只取刚跨进半径的第一个顶点——那比点位早 10m
        // （实测 #0 就在路上却被记成 10m 并把前一个顶点拖过去，还多出 10m 位移）。
        let mut first_pass: Option<(usize, f64)> = None;
        let mut in_run = false;
        for (i, p) in out.iter().enumerate().skip(start) {
            let d = crate::track::geo::distance(*p, m);
            if d <= PIN_FIRST_PASS_M {
                in_run = true;
                if first_pass.is_none_or(|(_, bd)| d < bd) {
                    first_pass = Some((i, d));
                }
            } else if in_run {
                break;
            }
        }
        let (bi, bd) = match first_pass {
            Some(hit) => hit,
            None => {
                let mut bi = start;
                let mut bd = f64::MAX;
                for (i, p) in out.iter().enumerate().skip(start) {
                    let d = crate::track::geo::distance(*p, m);
                    if d < bd {
                        bd = d;
                        bi = i;
                    }
                }
                (bi, bd)
            }
        };
        if bd > 1e-3 {
            crate::track::geo::nudge_to(&mut out, bi, m, 2);
        }
        // 下一段从刚钉进去的点开始找：这样后面的点只可能钉得更晚
        from = bi.saturating_add(1);
        dists.push(bd);
    }
    (out, dists)
}

/// `from` 之后（含）最近的线段的 (下标, 距离)。
fn nearest_segment(path: &[(f64, f64)], from: usize, m: (f64, f64)) -> (usize, f64) {
    let mut best_i = from;
    let mut best_d = f64::MAX;
    for i in from..path.len().saturating_sub(1) {
        let (a, b) = (path[i], path[i + 1]);
        // 点到线段的距离
        let ay = (a.0 - m.0) * m_per_deg_lat(m.0);
        let ax = (a.1 - m.1) * m_per_deg_lng(m.0);
        let by = (b.0 - m.0) * m_per_deg_lat(m.0);
        let bx = (b.1 - m.1) * m_per_deg_lng(m.0);
        let (vy, vx) = (by - ay, bx - ax);
        let len2 = vy * vy + vx * vx;
        let t = if len2 < 1e-12 {
            0.0
        } else {
            (-(ay * vy + ax * vx) / len2).clamp(0.0, 1.0)
        };
        let py = ay + vy * t;
        let px = ax + vx * t;
        let d = (py * py + px * px).sqrt();
        if d < best_d {
            best_d = d;
            best_i = i;
        }
    }
    (best_i, best_d)
}

/// 把路径重采样成等间距点，并把必经打卡点插进去。
///
/// 打卡点不在路径上时，就近找路径上最近的位置替换——服务端只认「轨迹经过点位
/// 附近」，不要求精确重合。
#[must_use]
pub fn resample_with_checkpoints(
    path: &[(f64, f64)],
    step_m: f64,
    must: &[(f64, f64)],
    snap_m: f64,
) -> Vec<(f64, f64)> {
    let mut out = resample_plain(path, step_m);
    // 打卡点最后钉一次：前面的倒圆和摆动会把它们推走，
    // 光靠 snap 只要超过 snap_m 就吸附不上。
    if !must.is_empty() {
        out = pin_checkpoints(&out, must);
    }
    let _ = snap_m;
    out
}

/// 同 `resample_with_checkpoints`，但打卡点按数组次序回钉（服务端下发点位用这个）。
///
/// 返回 (重采样结果, 每个点位回钉时距路径的距离)。
#[must_use]
pub fn resample_with_checkpoints_in_order(
    path: &[(f64, f64)],
    step_m: f64,
    must: &[(f64, f64)],
    snap_m: f64,
) -> (Vec<(f64, f64)>, Vec<f64>) {
    let out = resample_plain(path, step_m);
    let _ = snap_m;
    if must.is_empty() {
        return (out, Vec::new());
    }
    pin_checkpoints_in_order(&out, must)
}

/// 只做等距重采样，不钉打卡点。
fn resample_plain(path: &[(f64, f64)], step_m: f64) -> Vec<(f64, f64)> {
    if path.len() < 2 || step_m <= 0.0 {
        return path.to_vec();
    }

    // 沿路径等距采样。
    //
    // 之前的写法用 `t = step_m - carry` 做段内偏移，但 carry 会累积成
    // 「整段长度」而不是「不到一步的余量」，下一段起步就变成负数，
    // while 循环把整段反复插点——一条 2km 的路径能采样出 73 万个点。
    let mut out = vec![path[0]];
    let mut carry = 0.0; // 距离下一个采样点还差多少
    for w in path.windows(2) {
        let d = distance(w[0], w[1]);
        if d < 1e-9 {
            continue;
        }
        // 段起点已经在上一次（或初始点）压进去了，本段第一个采样位置是
        // 「还差多少凑够一步」之后的那个点。写成 pos = carry 会在 carry == 0
        // 时把段起点再插一遍，产生 0 间距的重复点。
        let mut pos = step_m - carry;
        while pos <= d {
            let t = pos / d;
            out.push((
                w[0].0 + (w[1].0 - w[0].0) * t,
                w[0].1 + (w[1].1 - w[0].1) * t,
            ));
            pos += step_m;
        }
        // 本段走完后离下一个采样点还差多少（落在 [0, step_m)）
        carry = d - (pos - step_m);
    }
    out
}

#[cfg(test)]
mod tests {
    use super::*;

    /// 一个 400m × 300m 的矩形围栏（约 12 公顷）。
    fn rect_fence() -> Vec<(f64, f64)> {
        let lat0 = 31.2300;
        let lng0 = 101.4700;
        let dlat = 400.0 / m_per_deg_lat(lat0);
        let dlng = 300.0 / m_per_deg_lng(lat0);
        vec![
            (lat0, lng0),
            (lat0, lng0 + dlng),
            (lat0 + dlat, lng0 + dlng),
            (lat0 + dlat, lng0),
        ]
    }

    /// 三套坐标系混在一个平面上，避让等于白做。
    ///
    /// 河源那组实测：GCJ-02 圈出来的禁区，如果不转 BD-09 直接拿去和轨迹
    /// （BD-09）比，位置会偏 950 米——避让一直在跑，绕的是几百米外另一块地，
    /// 用户看到的就是「禁区完全没用，挪走也不变」。
    #[test]
    fn blockers_must_be_normalized_to_bd09() {
        use crate::api::coord::gcj02_to_bd09;
        let gcj = (23.754_392f64, 114.739_237f64);
        let bd = gcj02_to_bd09(gcj.0, gcj.1);
        let shift = crate::track::geo::distance(gcj, bd);
        assert!(
            shift > 500.0,
            "华南一带 GCJ-02 → BD-09 应该有几百米偏移，实测 {shift:.0}m"
        );
        // 用 GCJ 坐标当禁区、BD 坐标当轨迹点时，点根本不在多边形里；
        // 转过来之后才落进去。这条就是「不转换 = 绕错了地方」的最小复现。
        let d = 20.0 / m_per_deg_lat(gcj.0);
        let poly_gcj = vec![
            (gcj.0 - d, gcj.1 - d),
            (gcj.0 - d, gcj.1 + d),
            (gcj.0 + d, gcj.1 + d),
            (gcj.0 + d, gcj.1 - d),
        ];
        let poly_bd: Vec<(f64, f64)> = poly_gcj.iter().map(|&(a, b)| gcj02_to_bd09(a, b)).collect();
        assert!(
            !contains(&poly_gcj, bd.0, bd.1),
            "BD 点不该落在未转换的 GCJ 多边形里"
        );
        assert!(contains(&poly_bd, bd.0, bd.1), "转换之后才落进去");
    }

    /// `nudge_outside` 只推点、不增删，点数必须保持不变。
    ///
    /// 它跑在等时间采样之后，后面还有一段「按索引把时间戳贴回点位」的映射；
    /// 一旦点数变了，时间轴就对不上了。
    #[test]
    fn nudge_outside_keeps_point_count() {
        let lat0 = 31.2300f64;
        let lng0 = 101.4700f64;
        let d = 12.0 / m_per_deg_lat(lat0);
        let clamp_lng = 20.0 / m_per_deg_lng(lat0);
        let poly = vec![
            (lat0 - d, lng0 - clamp_lng),
            (lat0 - d, lng0 + clamp_lng),
            (lat0 + d, lng0 + clamp_lng),
            (lat0 + d, lng0 - clamp_lng),
        ];
        let mut pts: Vec<(f64, f64)> = (0..=10)
            .map(|i| (lat0, lng0 - clamp_lng + f64::from(i) * clamp_lng / 5.0))
            .collect();
        let before_len = pts.len();
        let moved = super::nudge_outside(&mut pts, std::slice::from_ref(&poly), 2.0);
        assert_eq!(pts.len(), before_len, "点数必须不变，否则时间戳映射会错位");
        assert!(moved > 0, "穿过去的点应该被推动");
        let still_in = pts.iter().filter(|p| contains(&poly, p.0, p.1)).count();
        assert_eq!(still_in, 0, "推完之后不该还有点在禁区里");
    }

    /// 打卡点回钉会撤销避让——这条钉住顺序问题，防止以后有人以为
    /// 「先避让再重采样」就够了。
    ///
    /// 实测：`avoid_blockers` 之后 0 个点在楼里，`resample_with_checkpoints`
    /// 打完打卡点变回 6 个。`pin_checkpoints` 是无条件 `insert`，不看禁区。
    /// 所以 `flow` 那边在重采样前先把「禁区盖住打卡点」这件事喊出来。
    #[test]
    fn ordered_pin_keeps_array_order() {
        // 一条正东向的直线路（0→400m）。数组次序是 #0 在 300m 处、#1 在
        // 100m 处偏北 8m（路线只是「擦过」它，并没有真的经过）。服务端下发
        // 的点位经常是这种锯齿序，实测 5 点就是 1→4→3→2。
        let lat0 = 31.2300f64;
        let lng0 = 101.4700f64;
        let mlat = m_per_deg_lat(lat0);
        let mlng = m_per_deg_lng(lat0);
        let path: Vec<(f64, f64)> = (0..=80)
            .map(|i| (lat0, lng0 + (f64::from(i) * 5.0) / mlng))
            .collect();
        let on_line = |east_m: f64| (lat0, lng0 + east_m / mlng);
        let must = vec![on_line(300.0), (lat0 + 8.0 / mlat, lng0 + 100.0 / mlng)];

        // 首过 = 路径点里第一次真正等于该点的下标（回钉插的是精确坐标）
        let first_pass = |track: &[(f64, f64)], p: (f64, f64)| -> i64 {
            track
                .iter()
                .position(|q| distance(*q, p) < 1e-9)
                .map(|x| x as i64)
                .unwrap_or(-1)
        };

        // 无序：各自找全程最近段，#1 被钉在 #0 前面
        let naive = pin_checkpoints(&path, &must);
        let unordered: Vec<i64> = must.iter().map(|p| first_pass(&naive, *p)).collect();
        assert!(
            unordered[1] < unordered[0],
            "前提：无序回钉会把数组次序钉反，实测 {unordered:?}"
        );

        // 有序：后面的点只可能钉得更晚
        let (ordered_path, dists) = pin_checkpoints_in_order(&path, &must);
        let ordered: Vec<i64> = must.iter().map(|p| first_pass(&ordered_path, *p)).collect();
        assert!(
            ordered.windows(2).all(|w| w[0] < w[1]),
            "有序回钉后首过次序必须等于数组次序，实测 {ordered:?}"
        );
        assert_eq!(dists.len(), 2);
        assert!(dists[0] < 1.0, "#0 本来就在路上");
        assert!(
            dists[1] > 30.0,
            "这条路线按数组次序走不到 #1，必须如实报距离（调用方据此报警），实测 {:.1}m",
            dists[1]
        );
    }

    #[test]
    fn pin_checkpoints_overrides_blocker_avoidance() {
        let lat0 = 31.2300f64;
        let lng0 = 101.4700f64;
        let mlat = m_per_deg_lat(lat0);
        let mlng = m_per_deg_lng(lat0);

        let path: Vec<(f64, f64)> = (0..=40)
            .map(|i| (lat0, lng0 + (f64::from(i) * 5.0) / mlng))
            .collect();

        let (b0, b1) = (lng0 + 100.0 / mlng, lng0 + 140.0 / mlng);
        let d = 12.0 / mlat;
        let blocker = vec![
            (lat0 - d, b0),
            (lat0 - d, b1),
            (lat0 + d, b1),
            (lat0 + d, b0),
        ];
        // 打卡点正好被禁区盖住
        let must = vec![(lat0, lng0 + 120.0 / mlng)];

        let in_block = |p: &&(f64, f64)| p.0 > lat0 - d && p.0 < lat0 + d && p.1 > b0 && p.1 < b1;

        let avoided = avoid_blockers(&path, &[blocker], 3.0);
        assert_eq!(avoided.iter().filter(in_block).count(), 0, "避让本身有效");

        let sampled = resample_with_checkpoints(&avoided, 5.0, &must, 15.0);
        let back = sampled.iter().filter(in_block).count();
        assert!(
            back > 0,
            "打卡点回钉必然把轨迹拖回禁区；哪天这里变成 0，说明 pin_checkpoints \\
         开始考虑禁区了，flow 里那条警告可以改回「已绕行」"
        );
        // 而且被拖回去的必须包含打卡点本身
        assert!(
            sampled
                .iter()
                .any(|p| (p.0 - must[0].0).abs() < 1e-9 && (p.1 - must[0].1).abs() < 1e-9),
            "打卡点必须真的在结果里，否则打卡会失败"
        );
    }

    #[test]
    fn shrink_pulls_inward() {
        let f = rect_fence();
        let inner = shrink(&f, 20.0);
        assert_eq!(inner.len(), 4);
        // 内缩后面积一定更小
        assert!(polygon_area(&inner) < polygon_area(&f));
        // 中心点仍在内部
        let cy = inner.iter().map(|p| p.0).sum::<f64>() / 4.0;
        let cx = inner.iter().map(|p| p.1).sum::<f64>() / 4.0;
        assert!(contains(&inner, cy, cx));
    }

    #[test]
    fn contains_works() {
        let f = rect_fence();
        let cy = f.iter().map(|p| p.0).sum::<f64>() / 4.0;
        let cx = f.iter().map(|p| p.1).sum::<f64>() / 4.0;
        assert!(contains(&f, cy, cx), "中心在内部");
        assert!(!contains(&f, cy + 1.0, cx), "远处在外面");
    }

    #[test]
    fn scan_gives_paired_intersections() {
        let f = rect_fence();
        let lat = f.iter().map(|p| p.0).sum::<f64>() / 4.0;
        let xs = scan_intersections(&f, lat);
        assert_eq!(xs.len() % 2, 0, "交点必须成对");
        assert!(!xs.is_empty());
    }

    #[test]
    fn route_stays_inside_fence() {
        let f = rect_fence();
        let r = route_in_fence(&f, 2000.0).unwrap();
        // 折线只存转弯顶点，重采样后才是密集轨迹
        assert!(r.points.len() >= 2, "至少要有起终点");

        let dense = resample_with_checkpoints(&r.points, 5.0, &[], 15.0);
        assert!(
            dense.len() > 300,
            "2000m / 5m 应有 400 点左右，实际 {}",
            dense.len()
        );

        // 每个采样点都必须在围栏内
        for p in &dense {
            assert!(contains(&f, p.0, p.1), "轨迹点 {:?} 跑到围栏外了", p);
        }
    }

    #[test]
    fn route_length_close_to_target() {
        let f = rect_fence();
        for want in [800.0, 1500.0, 2000.0, 3000.0] {
            let r = route_in_fence(&f, want).unwrap();
            let err = (r.length_m - want).abs() / want;
            // 闭合回起点的距离要靠迭代收敛，实测能稳定在 2% 以内
            assert!(
                err < 0.06,
                "目标 {want}m 实际 {:.1}m，偏差 {:.1}%",
                r.length_m,
                err * 100.0
            );
        }
    }

    /// 蛇形换行必须垂直连接，不能斜穿。
    ///
    /// 之前的连接点判断只比较经度（换行时经度本来就相同），导致上一行末端
    /// 直接连到本行起点，斜穿整个围栏，总长也全乱。这个 bug 让 1500m 的目标
    /// 只能跑出 1329m。
    #[test]
    fn scan_lines_connect_vertically() {
        let f = rect_fence();
        let inner = shrink(&f, 20.0);
        let (dense, lines) = boustrophedon(&inner, 20.0);
        assert!(lines >= 5, "至少要有几条扫描线");

        // 相邻点要么在同一纬度（同一行内），要么同经度（换行连接）
        for w in dense.windows(2) {
            let dlat = (w[0].0 - w[1].0).abs();
            let dlng = (w[0].1 - w[1].1).abs();
            let same_row = dlat < 1e-9;
            let same_col = dlng < 1e-9 || dlng < 20.0 / m_per_deg_lng(w[0].0) * 2.0;
            assert!(
                same_row || same_col,
                "相邻点既不在同一行也不在同一列，说明斜穿了: {:?} → {:?}",
                w[0],
                w[1]
            );
        }
    }

    /// 摆动必须在米制下算，不能拿「度」当向量。
    ///
    /// 纬度和经度的度长差 1.65 倍，混着算会把法向指歪——实测把采样点
    /// 推到 108km 外，采样点数从 463 炸到 73 万。
    #[test]
    fn wander_stays_near_path() {
        let path: Vec<(f64, f64)> = (0..=60)
            .map(|i| (31.23, 121.47 + f64::from(i) * 10.0 / m_per_deg_lng(31.23)))
            .collect();
        let w = add_wander(&path, 20.0, 100.0, 7);
        assert_eq!(w.len(), path.len());
        for (a, b) in path.iter().zip(w.iter()) {
            let d = distance(*a, *b);
            assert!(d < 40.0, "摆动把点推了 {d:.0}m，超出振幅量级");
        }
    }

    /// 重采样不得产生重复点或漏采样。
    #[test]
    fn resample_has_no_duplicates() {
        let path: Vec<(f64, f64)> = (0..=50)
            .map(|i| (31.23, 121.47 + f64::from(i) * 7.0 / m_per_deg_lng(31.23)))
            .collect();
        let pts = resample_with_checkpoints(&path, 5.0, &[], 15.0);
        assert!(pts.len() > 50, "350m / 5m 至少 70 点，实际 {}", pts.len());
        for w in pts.windows(2) {
            let d = distance(w[0], w[1]);
            assert!(d > 2.0, "出现 {d:.2}m 的重复点");
            assert!(d < 8.0, "间距 {d:.2}m 偏离 5m 太多");
        }
    }

    /// 沿边界跑必须打卡全中，且里程不能超目标太多。
    #[test]
    fn lap_route_hits_all_checkpoints() {
        // 400m × 300m 的矩形围栏，周长约 1400m
        let mlat = m_per_deg_lat(31.23);
        let mlng = m_per_deg_lng(31.23);
        let (lat0, lon0) = (31.2304, 101.4737);
        let ring: Vec<(f64, f64)> = vec![
            (lat0, lon0),
            (lat0, lon0 + 400.0 / mlng),
            (lat0 + 300.0 / mlat, lon0 + 400.0 / mlng),
            (lat0 + 300.0 / mlat, lon0),
        ];
        let cps = vec![
            (lat0, lon0 + 200.0 / mlng),
            (lat0 + 300.0 / mlat, lon0 + 200.0 / mlng),
        ];
        let r = route_along_fence(&ring, 1000.0, 20.0, &cps).unwrap();
        assert!(
            r.length_m > 800.0 && r.length_m < 1500.0,
            "长度 {:.0}m 不合理",
            r.length_m
        );
        let dense = resample_with_checkpoints(&r.points, 5.0, &cps, 15.0);
        for c in &cps {
            let near = dense
                .iter()
                .map(|p| distance(*p, *c))
                .fold(f64::MAX, f64::min);
            assert!(near < 0.5, "打卡点离最近轨迹 {near:.2}m");
        }
    }

    /// 目标超出「3 圈上限」时，报出来的上限必须与实际能生成的长度对得上（#21）。
    ///
    /// 400×300 的矩形内缩 25m 后一圈约 0.9km，3 圈 ≈ 2.7km；目标 15km
    /// 无论怎么生成都到不了，日志里那个数就是用户该调到的目标。
    #[test]
    fn along_fence_capacity_matches_generated_length() {
        let ring = rect_fence();
        let (one_lap, cap) = along_fence_capacity(&ring, 25.0);
        assert!(one_lap > 800.0 && one_lap < 1000.0, "一圈 {one_lap:.0}m");
        assert!((cap - one_lap * MAX_FENCE_LAPS).abs() < 1e-6);
        let r = route_along_fence(&ring, 15_000.0, 25.0, &[]).unwrap();
        assert!(
            r.length_m <= cap * 1.02,
            "实际 {:.0}m 超过报出来的上限 {cap:.0}m",
            r.length_m
        );
        assert!(
            r.length_m > cap * 0.8,
            "实际 {:.0}m 远低于上限 {cap:.0}m，上限报大了",
            r.length_m
        );
    }

    /// 骨架必须按给定顺序穿过点位——服务端判「按顺序通过所有点位」。
    #[test]
    fn in_order_route_preserves_sequence() {
        let mlat = m_per_deg_lat(31.23);
        let mlng = m_per_deg_lng(31.23);
        let (lat0, lon0) = (31.2304, 101.4737);
        let fence: Vec<(f64, f64)> = vec![
            (lat0, lon0),
            (lat0, lon0 + 800.0 / mlng),
            (lat0 + 800.0 / mlat, lon0 + 800.0 / mlng),
            (lat0 + 800.0 / mlat, lon0),
        ];
        // 锯齿顺序，不是环形顺序
        let must = vec![
            (lat0 + 600.0 / mlat, lon0 + 700.0 / mlng),
            (lat0 + 500.0 / mlat, lon0 + 200.0 / mlng),
            (lat0 + 300.0 / mlat, lon0 + 100.0 / mlng),
            (lat0 + 550.0 / mlat, lon0 + 650.0 / mlng),
        ];
        let r = route_through_in_order(&fence, 1500.0, &must, 11).unwrap();
        assert!(r.length_m > 1000.0, "长度 {:.0}m 太短", r.length_m);

        // 每个打卡点在路径上的「首次到达索引」必须严格递增
        let mut first_idx = Vec::new();
        for m in &must {
            let idx = r
                .points
                .iter()
                .position(|p| distance(*p, *m) < 5.0)
                .unwrap_or_else(|| panic!("点位 {m:?} 没被穿过"));
            first_idx.push(idx);
        }
        for w in first_idx.windows(2) {
            assert!(w[0] < w[1], "经过顺序错了: {first_idx:?}");
        }
    }

    #[test]
    fn narrow_fence_is_rejected() {
        let lat0 = 31.23;
        let lng0 = 121.47;
        // 5m 宽的窄条
        let f = vec![
            (lat0, lng0),
            (lat0, lng0 + 100.0 / m_per_deg_lng(lat0)),
            (
                lat0 + 5.0 / m_per_deg_lat(lat0),
                lng0 + 100.0 / m_per_deg_lng(lat0),
            ),
            (lat0 + 5.0 / m_per_deg_lat(lat0), lng0),
        ];
        assert!(route_in_fence(&f, 2000.0).is_err(), "太窄应该报错");
    }

    #[test]
    fn resample_keeps_spacing() {
        let path: Vec<(f64, f64)> = (0..=100)
            .map(|i| (31.23, 121.47 + f64::from(i) * 10.0 / m_per_deg_lng(31.23)))
            .collect();
        let pts = resample_with_checkpoints(&path, 5.0, &[], 15.0);
        // 1000m 路径 5m 间隔 → 约 200 点
        assert!((190..=210).contains(&pts.len()), "实际 {} 点", pts.len());
        // 相邻间距应接近 5m
        for w in pts.windows(2) {
            let d = distance(w[0], w[1]);
            assert!((3.0..=7.5).contains(&d), "间距 {d:.1}m 偏离 5m");
        }
    }

    /// 钉入的打卡点必须精确落在路径上（服务端要求 ≤0.5m）。
    #[test]
    fn pinned_checkpoints_are_exact() {
        let path: Vec<(f64, f64)> = (0..=100)
            .map(|i| (31.23, 121.47 + f64::from(i) * 10.0 / m_per_deg_lng(31.23)))
            .collect();
        // 三个偏离路径 5~20m 的点
        let cps = vec![
            (
                31.23 + 5.0 / m_per_deg_lat(31.23),
                121.47 + 200.0 / m_per_deg_lng(31.23),
            ),
            (
                31.23 - 20.0 / m_per_deg_lat(31.23),
                121.47 + 600.0 / m_per_deg_lng(31.23),
            ),
            (
                31.23 + 12.0 / m_per_deg_lat(31.23),
                121.47 + 900.0 / m_per_deg_lng(31.23),
            ),
        ];
        let pinned = pin_checkpoints(&path, &cps);
        for cp in &cps {
            let hit = pinned.iter().any(|p| distance(*p, *cp) < 0.01);
            assert!(hit, "打卡点 {cp:?} 没被钉进路径");
        }
        // 原有路径点不能丢
        assert_eq!(pinned.len(), path.len() + cps.len());
    }

    #[test]
    fn checkpoints_get_snapped_onto_path() {
        let path: Vec<(f64, f64)> = (0..=100)
            .map(|i| (31.23, 121.47 + f64::from(i) * 10.0 / m_per_deg_lng(31.23)))
            .collect();
        // 故意放一个偏 8m 的点
        let cp = (
            31.23 + 8.0 / m_per_deg_lat(31.23),
            121.47 + 500.0 / m_per_deg_lng(31.23),
        );
        let pts = resample_with_checkpoints(&path, 5.0, &[cp], 15.0);
        let hit = pts.iter().any(|p| distance(*p, cp) < 0.1);
        assert!(hit, "打卡点应该被吸附到路径上");
    }

    // ---- merged from former `mod order_debug_tests` ----

    /// 真实校区尺度下，按序串点不该产出公里级以外的长度。
    #[test]
    fn in_order_route_is_sane_for_campus_scale() {
        let mlat = m_per_deg_lat(47.38);
        let mlng = m_per_deg_lng(47.38);
        let (lat0, lon0) = (47.37962, 103.95140);
        // 1020 × 883 m 的围栏
        let fence = vec![
            (lat0, lon0),
            (lat0, lon0 + 1020.0 / mlng),
            (lat0 + 883.0 / mlat, lon0 + 1020.0 / mlng),
            (lat0 + 883.0 / mlat, lon0),
        ];
        // 真实打卡点（相对围栏起点）
        let must = vec![
            (lat0 + 760.0 / mlat, lon0 + 730.0 / mlng),
            (lat0 + 700.0 / mlat, lon0 + 300.0 / mlng),
            (lat0 + 640.0 / mlat, lon0 + 200.0 / mlng),
            (lat0 + 700.0 / mlat, lon0 + 720.0 / mlng),
            (lat0 + 640.0 / mlat, lon0 + 600.0 / mlng),
        ];
        let r = route_through_in_order(&fence, 2000.0, &must, 42).unwrap();
        println!("长度 {:.0}m 点数 {}", r.length_m, r.points.len());
        assert!(
            r.length_m < 8000.0,
            "长度 {:.0}m 明显异常（应为 2000m 量级）",
            r.length_m
        );
        // 每个点都该在围栏附近
        for p in &r.points {
            let d = distance(*p, fence[0]);
            assert!(d < 3000.0, "点 ({:.5},{:.5}) 距围栏 {d:.0}m", p.0, p.1);
        }
    }

    /// 一个 33m × 33m 的矩形，当作一栋楼（纬度 0 附近，1° ≈ 110574m）。
    fn building() -> Vec<(f64, f64)> {
        vec![(0.0, 0.0), (0.0, 0.0003), (0.0003, 0.0003), (0.0003, 0.0)]
    }

    #[test]
    fn point_in_poly_works() {
        let b = building();
        assert!(point_in_poly(&b, (0.00015, 0.00015)), "中心点应在楼内");
        assert!(!point_in_poly(&b, (0.0009, 0.00015)), "楼外点不该判成在内");
        assert!(!point_in_poly(&b, (-0.0001, 0.0)), "边界外不该判成在内");
    }

    #[test]
    fn segment_through_building_is_detected() {
        let b = building();
        // 从左往右横穿
        assert!(seg_crosses_poly((0.00015, -0.0005), (0.00015, 0.0008), &b));
        // 完全在楼外
        assert!(!seg_crosses_poly((0.0009, -0.0005), (0.0009, 0.0008), &b));
    }

    #[test]
    fn avoid_blockers_detours_around_building() {
        let b = building();
        let line = vec![(0.00015, -0.0005), (0.00015, 0.0008)];
        let out = avoid_blockers(&line, std::slice::from_ref(&b), 3.0);
        assert!(
            out.len() > 2,
            "横穿楼体应插入绕行点，实际只有 {} 点",
            out.len()
        );
        // 绕行之后任何一段都不能再穿墙
        for w in out.windows(2) {
            assert!(
                !seg_crosses_poly(w[0], w[1], &b),
                "绕行后仍在穿楼: ({:.6},{:.6}) → ({:.6},{:.6})",
                w[0].0,
                w[0].1,
                w[1].0,
                w[1].1
            );
        }
        // 也不该把点留在楼里
        for p in &out {
            assert!(
                !point_in_poly(&b, *p),
                "点 ({:.6},{:.6}) 仍在楼里",
                p.0,
                p.1
            );
        }
        // 起点终点不能被挪走
        assert_eq!(out.first().unwrap(), line.first().unwrap());
        assert_eq!(out.last().unwrap(), line.last().unwrap());
    }

    #[test]
    fn avoid_blockers_pushes_out_interior_points() {
        let b = building();
        let inside = vec![(0.00012, 0.00012), (0.00018, 0.00018)];
        assert!(point_in_poly(&b, inside[0]));
        let out = avoid_blockers(&inside, std::slice::from_ref(&b), 3.0);
        for p in &out {
            assert!(
                !point_in_poly(&b, *p),
                "点 ({:.6},{:.6}) 没被推出去",
                p.0,
                p.1
            );
        }
        // 推出去的距离不应夸张
        for p in &out {
            let d = distance(*p, (0.00015, 0.00015));
            assert!(d < 200.0, "推得太远 {d:.0}m，可能坐标算错了");
        }
    }

    #[test]
    fn avoid_blockers_is_noop_without_blockers() {
        let line = vec![(0.0, 0.0), (0.001, 0.001)];
        let out = avoid_blockers(&line, &[], 3.0);
        assert_eq!(out, line, "没有障碍时应原样返回");
    }

    #[test]
    fn tiny_degenerate_polys_are_ignored() {
        // Overpass 里很多 way 退化成一个点或一条线，不该参与避让
        let degenerate = vec![vec![(0.0, 0.0), (0.0, 0.000_001), (0.0, 0.000_002)]];
        let line = vec![(0.0, 0.0), (0.001, 0.001)];
        let out = avoid_blockers(&line, &degenerate, 3.0);
        assert_eq!(out, line, "退化多边形应被跳过");
    }

    #[test]
    fn detour_debug_real_coords() {
        // 东北某平原校区校区真实纬度上，一个 30m × 30m 的矩形
        let lat = 47.38255;
        let lng = 103.96670;
        let dy = 15.0 / 111_000.0;
        let dx = 15.0 / (111_000.0 * 0.677); // cos(47.38°) ≈ 0.677
        let poly = vec![
            (lat - dy, lng - dx),
            (lat - dy, lng + dx),
            (lat + dy, lng + dx),
            (lat + dy, lng - dx),
        ];
        // 东西向横穿
        let a = (lat, lng - dx * 3.0);
        let b = (lat, lng + dx * 3.0);
        assert!(seg_crosses_poly(a, b, &poly), "应判定为穿过");
        let r = detour_around(a, b, &poly, 3.0);
        println!("detour 结果 = {:?}", r);
        let out = avoid_blockers(&[a, b], std::slice::from_ref(&poly), 3.0);
        println!("avoid_blockers 输出 {} 点: {:?}", out.len(), out);
        let inside = out.iter().filter(|p| point_in_poly(&poly, **p)).count();
        println!("落在矩形内的点 = {inside}");
        assert!(r.is_some(), "detour_around 返回 None，绕行没生成");
        assert!(out.len() > 2, "avoid_blockers 没插点");
        assert_eq!(inside, 0, "仍有 {inside} 个点落在矩形内");
    }

    /// 蛇形扫描填充多边形，返回折线点（无障碍版本的薄封装）。
    fn boustrophedon(poly: &[(f64, f64)], spacing_m: f64) -> (Vec<(f64, f64)>, usize) {
        boustrophedon_avoiding(poly, spacing_m, &[])
    }

    /// 闭环路线的收尾段可能比「第一次经过」更贴近靠前的点位（加摆动后由
    /// seed 决定）。按序回钉必须取**第一次经过**那条顶点，不能按全程最近
    /// 跳到收尾段——否则后面几个点位全被挤到路线末端，拉出几十米的直线。
    ///
    /// 夹具：`campus_fixture.json` + seed 1_700_000_000_000，目标 2490m。
    /// 旧实现把 #2 钉在 396/404（回起点的收尾段擦过 #2，#3~#5 只能钉到
    /// 37/86/76m 外）。
    #[test]
    fn sequential_pin_takes_first_pass_not_closing_leg() {
        let fx: serde_json::Value =
            serde_json::from_str(include_str!("campus_fixture.json")).expect("夹具 JSON");
        let nums = |k: &str| -> Vec<(f64, f64)> {
            fx[k]
                .as_array()
                .unwrap_or_else(|| panic!("夹具缺 {k}"))
                .iter()
                .map(|v| {
                    (
                        v["lat"].as_f64().expect("lat"),
                        v["lng"].as_f64().expect("lng"),
                    )
                })
                .collect()
        };
        let fence = nums("fence");
        let cps = nums("checkpoints");
        let seed = 1_700_000_000_000u64;
        let route = route_through_in_order(&fence, 2490.0, &cps, seed).expect("串点");
        let wandered = add_wander(&route.points, 6.0, 120.0, seed);
        let (pinned, dists) = resample_with_checkpoints_in_order(&wandered, 5.0, &cps, 15.0);
        assert!(
            dists.iter().all(|d| *d <= PIN_FIRST_PASS_M),
            "每个点位都该在第一次经过处回钉（≤{PIN_FIRST_PASS_M}m），实际 {dists:?}"
        );
        let max_gap = pinned
            .windows(2)
            .map(|w| distance(w[0], w[1]))
            .fold(0.0f64, f64::max);
        assert!(
            max_gap < 15.0,
            "回钉把折线拉出 {max_gap:.1}m 的直线（5m 重采样网格不该有这种间距）"
        );
        // 首次经过顺序必须等于数组序，且每个点位都精确命中。
        let mut from = 0usize;
        for (i, &m) in cps.iter().enumerate() {
            let hit = pinned
                .iter()
                .enumerate()
                .skip(from)
                .find(|(_, p)| distance(**p, m) <= 0.05);
            let (bi, _) = hit.unwrap_or_else(|| panic!("P{} 没有按序命中", i + 1));
            from = bi + 1;
        }
    }
    /// 「莫比乌斯环」护栏：横跨几十公里的错闭合河道不得把路线甩出去。
    ///
    /// 旧行为（未清洗/未护栏）：一段 20m 的直线横穿这个巨面，`detour_around`
    /// 会把巨面一侧的全部顶点按投影串进路线，返回一条几十公里的绕行；若路线
    /// 落在巨面内部，`push_out` 会把每个点甩到远处的边界。现在两种都必须保持
    /// 原样，不能出现远超轨迹尺度的绕行。
    #[test]
    fn giant_misclosed_river_does_not_throw_route_far_away() {
        let lat0 = 29.5600f64;
        let lng0 = 106.4700f64;
        let mlat = m_per_deg_lat(lat0);
        let mlng = m_per_deg_lng(lat0);
        // 轨迹：校园尺度 200m 的直线，向北
        let route: Vec<(f64, f64)> = (0..=40)
            .map(|i| {
                let t = f64::from(i) * 5.0;
                (lat0 + t / mlat, lng0 + t / mlng)
            })
            .collect();
        // 一条东西向 60km 长、20m 宽的「河」（横在轨迹北端 50~70m 处）：
        // 只有 5/41 个点在面内（不是「整体盖住」），只能靠尺寸护栏拦下
        let far = 0.35f64;
        let (a, b) = (lat0 + 50.0 / mlat, lat0 + 70.0 / mlat);
        let river = vec![
            (a, lng0 - far),
            (a, lng0 + far),
            (b, lng0 + far),
            (b, lng0 - far),
            (a, lng0 - far),
        ];
        let out = avoid_blockers(&route, std::slice::from_ref(&river), 3.0);
        let far_out = out
            .iter()
            .map(|&q| distance(q, (lat0, lng0)))
            .fold(0.0f64, f64::max);
        assert!(
            far_out < 1000.0,
            "巨面把路线甩到 {far_out:.0}m 外，绕成了大环（{} 点）",
            out.len()
        );

        // 路线整体落在巨面内部：也不能被推去边界
        let huge = vec![
            (lat0 - far, lng0 - far),
            (lat0 - far, lng0 + far),
            (lat0 + far, lng0 + far),
            (lat0 + far, lng0 - far),
            (lat0 - far, lng0 - far),
        ];
        let mut pts = route.clone();
        let moved = nudge_outside(&mut pts, std::slice::from_ref(&huge), 2.0);
        assert_eq!(moved, 0, "整条路线都在巨面内时应整体忽略该障碍");
        assert_eq!(pts, route);
    }

}
