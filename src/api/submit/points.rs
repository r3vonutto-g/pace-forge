//! 逐点报文构造。
//!
//! 单个采样点如何变成 `allLocJson` 里的一条记录，以及由点集合拼出的
//! 分段、圈与累计里程。

use serde_json::{Value, json};

use super::speed::{
    MAX_POINT_SPEED_MPS, MIN_REPORTED_SPEED_MPS, MIN_SEGMENT_SEC, almost_still_speed_mps,
};
use super::{MetersPerSec, PointWire, R2, R4, SpeedFields};
use super::{bearing_deg, fmt_run_time};
use crate::track::TrackPoint;

/// `stepDistance` 的整场常量（语义未定，取值形态与真机一致）。
///
/// 真机 114 点的 `stepDistance` 唯一值集合只有 `{0.0, 3.7468809127807674}`：
/// 起步窗口 0，其余**全点同一个值**。这个 3.7469 与 670 步 / 1683.83m /
/// 449.4 都构不成简单关系（`docs/audit/AUDIT-round.md` C4），既不是单步步幅
/// （真机 m/步 = 1683.83/670 = 2.51）也不是累计均值，所以只能照抄**形态**：
///
/// - 整场一个常量（不是逐点的「本段位移/本段步数」——那个形态就不对，
///   逐点在 0~3.9 之间来回跳）；
/// - 量级落在真机同带（3.62~3.88，真机 3.7469 在带的中间）。
///
/// 用 `start_ms` 派生而不是 `seed`：点位此前有两条构造链、seed 各不相同
/// （`docs/audit/AUDIT-round.md` A4），而 `start_ms` 在两条链上是同一个值——那时靠它
/// 才没让 `stepDistance` 也分成两套。点位现在已收敛到 [`super::build_points`]
/// 单一来源（两条链同一个 seed），但 `start_ms` 与「本场」的关联更直接，
/// 保持不变。
pub(super) fn step_distance_const(start_ms: i64) -> f64 {
    let h = (start_ms as u64)
        .wrapping_mul(0x9E37_79B9_7F4A_7C15)
        .wrapping_add(0x2545_F491_4F6C_DD1D);
    let f = (h >> 40) as f64 / 16_777_216.0; // [0, 1)
    ((3.62 + f * 0.26) * 10_000.0).round() / 10_000.0
}

/// 单个轨迹点在 `allLocJson` 里的完整结构。
///
/// 字段名与语义对齐服务端：`lat`/`lng` 是**占位**（固定 -1.0），真实坐标走
/// `gLat`/`gLng` 且必须是 gcj02。
///
/// 三个速度字段的口径由真机 114 点逐点反推（见 `docs/fix/FIX-A2-SPEED-UNITS.md`）：
/// - `speed` 是**配速 min/km**（不是 km/h），恒满足 `speed × avgSpeed = 1000/60`；
/// - `avgSpeed` 是**点间速度 m/s**（本点到上一点），不是累计均值；
/// - `bdS` 是**低通后的点间速度 m/s**（比 `avgSpeed` 慢一拍），不是 `speed/3.6`。
///
/// 逐字段取值以真机样本 `evidence/obs_real_20261002.json`（114 点 / 555 秒 /
/// 1683.8m）为准：`flag` 全点同值、`lat`/`lng` 恒 -1.0、`state` 是
/// 运动/暂停/收尾三态（1/2/3）、`type` 含 -1 灰点、`count` 40~53、
/// `radius` 1.4~2.3、`queueNum` 0..24、没有 `steps` 字段。
///
/// 采样点 `type` 用哪套口径。
///
/// 两份真机样本对不上，是因为它们**不是同一种跑法**：
///
/// - 10-02 那份（114 点）：`{0: 89, -1: 17, 2: 5, 5: 1, 6: 1, 7: 1}`，带 5 个
///   `type=2` ——正好等于 5 个必到点，是**计分跑**；
/// - 11-14 那份（104 点）：`{0: 101, 3: 1, 5: 1, 6: 1}`，一个 `type=2` 都没有
///   ——没有打卡点的跑法（户外跑/自由跑）。
///
/// v0.1.5 把 `type=2` 撤掉时把两份样本当成了同一种跑法的新旧口径，结果
/// 计分跑的报文里没有任何「经过打卡点」的标记：issue #8 实测，提交后整条
/// 记录被判成自由跑、不计成绩。App 的 `isValidPoint`（libswsport.so 反汇编，
/// isvalidpoint.py:130-181）给 `type=2` 打 20 分（其余 15 分、及格线 65），
/// 撤掉标记等于把「这一段算不算经过打卡点」的判据拆了。
///
/// 所以按跑法分流：**带必到点（计分跑）用打卡标记那套**；没有必到点的跑法
/// 保留新口径。`PACE_PT_SCHEME=old|new` 可强制指定，做对照实验用。
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum PointTypeScheme {
    /// 老样本口径：起点 7、第二个点 5、起步灰段 -1、打卡命中 2、终点 6。
    WithCheckpointMarks,
    /// 11-14 样本口径：起点 5、倒数第二 3、终点 6、其余全 0。
    NewDeviceShape,
}

pub(super) fn point_type_scheme(has_fixed: bool) -> PointTypeScheme {
    match crate::config::global().run.pt_scheme {
        crate::config::PtScheme::Old => PointTypeScheme::WithCheckpointMarks,
        crate::config::PtScheme::New => PointTypeScheme::NewDeviceShape,
        crate::config::PtScheme::Auto if has_fixed => PointTypeScheme::WithCheckpointMarks,
        crate::config::PtScheme::Auto => PointTypeScheme::NewDeviceShape,
    }
}

/// 逐点构造报文时的**整场不变量**（#38 收参）：同一条链上的每个采样点共享，
/// 放一个结构体里，而不是在调用链上散成十几个位置参数。
#[derive(Debug, Clone, Copy)]
pub struct PointRunCtx {
    /// 起跑时间（毫秒）。
    pub start_ms: i64,
    /// 采样点总数。
    pub n: usize,
    /// 起步窗口点数（按时间戳数，与 `startup_point_count` 同口径）。
    pub startup: usize,
    /// 抖动用的随机种子。
    pub seed: u64,
    /// 点位类型分配方案。
    pub scheme: PointTypeScheme,
    /// 海拔区间 `(最低, 最高)`，米；`None` 用默认。
    pub alt_range: Option<(f64, f64)>,
    /// 海拔噪声的点距缩放（1.0 = 真机标定点距）。
    pub alt_scale: f64,
    /// 全程时长（秒）：海拔回放时间轴用（短于模板时长按真实速率走模板前段）。
    pub total_sec: f64,
}

/// 逐点推进的**游标状态**（#38 收参）：原来以 4 个 `&mut` 隐式穿过调用链，
/// 现在收成一个对象，「三条链共享同一 startup 窗口」从注释约定变成类型保证。
#[derive(Debug, Clone, Copy, Default)]
pub struct PointCursor {
    /// 上一个采样点 `(lat, lon)`。
    pub prev: (f64, f64),
    /// 累计 `(位移 m, 时长 s, 步数)`。
    pub cum: (f64, i64, i64),
    /// 上一个采样点的时间戳（毫秒）。
    pub last_time: i64,
    /// 到上一点的速度（m/s）。
    pub prev_v: f64,
}

impl PointCursor {
    /// 以首点初始化游标（首点没有「前一点」，累计从 0 起）。
    #[must_use]
    pub fn new(first: &TrackPoint) -> Self {
        PointCursor {
            prev: (first.lat, first.lon),
            ..Default::default()
        }
    }
}

/// 构造第 `idx` 个采样点的完整报文对象，并推进游标 `cur`。
pub fn point_json_full(
    p: &TrackPoint,
    idx: usize,
    ctx: &PointRunCtx,
    cur: &mut PointCursor,
    checkpoint_idxs: &[usize],
) -> Value {
    // #38 收参：整场不变量来自 `ctx`，游标状态来自 `cur`。
    let PointRunCtx {
        start_ms,
        n,
        startup,
        seed,
        scheme,
        alt_range,
        alt_scale,
        total_sec,
    } = *ctx;
    let PointCursor {
        prev,
        cum,
        last_time,
        prev_v,
    } = cur;
    let (prev, cum, last_time, prev_v): (
        &mut (f64, f64),
        &mut (f64, i64, i64),
        &mut i64,
        &mut f64,
    ) = (prev, cum, last_time, prev_v);
    // BD-09 → GCJ-02（原点是 BD-09，服务端要 gcj02）
    let (glat, glng) = crate::api::coord::bd09_to_gcj02(p.lat, p.lon);

    // 累计量
    let prev_pt = *prev; // 上一点坐标，算航向用（下面 *prev 会被覆盖）
    let step_m = if idx == 0 {
        0.0
    } else {
        crate::track::geo::distance(*prev, (p.lat, p.lon))
    };
    cum.0 += step_m;
    cum.1 = (p.time_ms - start_ms) / 1000;
    *prev = (p.lat, p.lon);

    // 瞬时速度用真实采样间隔，不是固定 5 秒
    let gap_sec = if idx == 0 {
        0.0
    } else {
        ((p.time_ms - *last_time) as f64 / 1000.0).max(0.1)
    };
    *last_time = p.time_ms;

    // 起步窗口（GPS 刚锁定、位移被过滤的那 15%）。
    //
    // `startup` 由调用方按**时间戳**数出来（`track::startup_point_count`），
    // 与几何压缩、`segment_json` 首段用同一个窗口；这里不再自己按点数比例
    // 估一遍，否则三条链会各切各的。
    //
    // **窗口内 `speed` / `avgSpeed` / `bdS` 一律写死 0**（只有 idx 0 的 0 是
    // 「没有前一个点」的算不出，其余是明确的口径）。
    //
    // 依据是 evidence 主校准样本（rrid 1328288734，2026-10-02，114 点）：
    // 前 18 点三项全 0——GPS 刚锁定、还没进测速窗口，不是「速度为 0」。
    // 真机 9/16 那条（19:20 / 6'08"）窗口内确实有 ~91 分/km 的起笔，说明
    // 设备端行为有差异；但选哪条都不能两全，而**按几何小速度上送**实测
    // 更糟：0.15 m/s 折成 110 分/km 级的配速，App 配速图纵轴跟着极值走，
    // 整张图被顶到 156'~160'/km，主体曲线压成底部一条线（#3/#4 反馈截图
    // 实测）。断线只影响窗口那 ~90 秒且真机记录同样断；纵轴爆表让**整张
    // 图**不可读。两害取其轻，回到主校准样本的口径。
    let in_startup = idx < startup;

    // ── speed / avgSpeed / bdS 的口径 ───────────────────────────────────────
    //
    // 三个字段的口径是拿真机 114 点逐点反推出来的（`docs/fix/FIX-A2-SPEED-UNITS.md`
    // 有残差表），不是照抄谁的注释：
    //
    //   v        = ΔtotalDis / ΔtotalTime              （点间速度，m/s）
    //   avgSpeed = v                                   （中位残差 0.0007，n=88）
    //   speed    = 1000 / (60·v)                        （配速 min/km：把 v 代回
    //                                                     这条式子，88 个点的
    //                                                     中位残差 0.049%）
    //   bdS      = 设备端低通后的 v（m/s；残差与 Δv 的相关系数 −0.94，
    //             也就是它比 avgSpeed 慢一拍，不是另一个量纲）
    //
    // 旧实现三处都错，一起改：
    //   ① `speed` 发的是 `v × 3.6`（km/h）。真机是配速：idx60 v=3.28m/s、
    //      真机 speed=5.08，而 `v*3.6`=11.81 —— 差 2.3 倍且方向相反
    //      （越慢配速越大）。注意「speed × avgSpeed ≈ 16.667」只在两边都
    //      不四舍五入时成立：真机发布值是 2 位小数，乘积会散到 15.6~17.0，
    //      所以判据要用 `speed ?= 1000/(60·avgSpeed)` 而不是乘积。
    //   ② `avgSpeed` 发的是 `cum.0/dt`（累计均值），全程被压成 ≈3.0 一条
    //      直线；真机是逐点起伏的点间速度（idx42 = 0.38，同一时刻累计均值
    //      是 2.5，两者差 6 倍）。
    //   ③ `bdS == speed/3.6` 这个「天然不变量」是把①的错口径写成了定理。
    //
    // 起步窗口（真机前 18 点）服务端发的是**硬 0**。窗口内 Δdis 确实仍有
    // 0.16~0.8 m/s 的 GPS 漂移（真机 idx5/idx11/idx14 都非零），但真机仍
    // 写 0 —— 是「还没进测速窗口」，不是「配速无穷大被截断成 0」。
    // 之前试过「照几何算」，窗口内配速顶到 110 分/km 以上，把 App 配速图
    // 纵轴拉到 156'~160'/km（#3/#4 截图实测），已回退。
    let v_mps = if idx == 0 || in_startup {
        0.0
    } else if step_m <= 0.0 || step_m / gap_sec < MIN_REPORTED_SPEED_MPS {
        // **GPS 掉点或几乎不动**：位移恰好 0（真机 113 段里有 12 段这样），
        // 或者小到算出来的速度低于真机实测最慢档。后者此前漏掉了——只判
        // `step_m <= 0.0`，于是 0.2m/5s 这种「极小非零」位移会按普通公式
        // 算出 600 分/公里以上，把 App 配速图纵轴拉高到不可读（真机最慢 364）。
        // 这类点统一走真机实测的「几乎静止」档，按点序号散开（常数本身又是指纹）。
        // 见 [`MIN_REPORTED_SPEED_MPS`]。
        almost_still_speed_mps(idx)
    } else {
        // 上限 6.3 m/s 只兜 GPS 抖动（世界纪录配速的两倍还多）；下限即真机
        // 最慢档，保证任何分支都不会发出超过真机实测范围的配速。
        (step_m / gap_sec).clamp(MIN_REPORTED_SPEED_MPS, MAX_POINT_SPEED_MPS)
    };
    // 三个速度字段统一走 typed 的 `SpeedFields`（配速 = 1000/(60·v)、
    // bdS = 两拍低通），两处发射点共享同一套换算，口径不会再分叉（#38）。
    let sp = SpeedFields::from_mps(MetersPerSec(v_mps), MetersPerSec(*prev_v));
    *prev_v = v_mps;

    // 点位类型是有语义的，不是装饰。
    //
    // 真机的 isValidPoint（libswsport.so@0x10e84，XXXXBully 反汇编还原成
    // isvalidpoint.py:130-181）对它打分：type=1 得 30 分、type=2 得 20 分、
    // 其他得 15 分，及格线 65。也就是说「这个采样点算不算有效打卡点」直接
    // 由 type 决定，瞎填等于每个点都拿不到类型分。
    //
    // 计分跑（带必到点）走老样本那套，撤掉 type=2 会让整条记录被服务端判成
    // 自由跑不计成绩（issue #8，见 `PointTypeScheme` 的注释）：
    //
    //   7  起点（灰点，真机首点）
    //   5  第二个点
    //   -1 起步灰段（GPS 刚锁定、位移被过滤，真机第 3~18 点）
    //   2  打卡命中：**只标命中的那一个采样点**，一点一个。真机 114 点里
    //      type=2 恰好 5 个 = 5 个必到点，没有 ±2 那种撒窗口（早先撒窗口
    //      5 个点能撒出 31 个 type=2，是真机的 6 倍）。
    //   6  终点
    //   0  其余
    //
    // 没有必到点的跑法（户外跑/自由跑）走 11-14 样本那套 `{0: 101, 3: 1,
    // 5: 1, 6: 1}`：起点 5、倒数第二 3、终点 6、其余 0。
    let ptype = match scheme {
        PointTypeScheme::WithCheckpointMarks => {
            if idx == 0 {
                7
            } else if idx + 1 == n {
                6
            } else if idx == 1 {
                5
            } else if idx < startup {
                // 起步灰点：真机第 3~18 个点全是 -1，对应 86 秒 GPS 漂移段
                -1
            } else if checkpoint_idxs.contains(&idx) {
                2
            } else {
                0
            }
        }
        PointTypeScheme::NewDeviceShape => {
            if idx == 0 {
                5
            } else if idx + 1 == n {
                6
            } else if idx + 2 == n {
                3
            } else {
                0
            }
        }
    };
    // GPS 精度半径：真机 1.4~2.3m（众数 1.5~2.0）。早先按 3.6~4.3 生成，
    // 等于「每次定位都差四米」，是明显的机器指纹。
    //
    // 哈希里必须带 idx：只用 lon 的话，一条南北向轨迹全程经度不变，
    // radius 就成了常量（实测整条 2.3 一个值），反而更好认。
    let h2 = ((p.lon.to_bits() ^ seed)
        .wrapping_add((idx as u64).wrapping_mul(0x9E37_79B9_7F4A_7C15)))
    .wrapping_mul(6_364_136_223_846_793_005);
    let radius = ((1.4 + ((h2 >> 40) % 10) as f64 * 0.1) * 100.0).round() / 100.0;

    // 卫星数：真机 40~53（众数 46~49）。早先 10~34 整体偏小，等于「只锁定
    // 十几颗星」，而这条真机记录在开阔校园里一直在 46 颗上下。
    // 逐点按序号伪随机，同 seed 可复现。
    let h3 = (idx as u64).wrapping_mul(0x2545_F491_4F6C_DD1D) ^ seed;
    let count = 40 + ((h3 >> 32) % 13) as i64;

    // 航向角：首点没有上一点，记 0；其余按大圆方位角算真实朝向。
    let bearing = if idx == 0 {
        0.0
    } else {
        bearing_deg(prev_pt, (p.lat, p.lon))
    };

    // 定位时刻（可读串）。恒空串等于「这些点没有定位时间」。
    let gain_time = fmt_run_time(p.time_ms);

    // 海拔。
    //
    // 真机这条记录（东北某平原校区）的 `bdA` 实测 142.4~158.5m，首点
    // 158.0、末点 156.3，全程起伏 ±8m——是气压计/GPS 高程的传感器噪声，
    // 不是地形。所以在 145m 量级的基准上叠多倍频平滑值噪声（见下）。
    //
    // 早先的默认基准是 42±21m（沿海取值），而调用方一旦按别处的海拔传一个
    // 区间进来（比如 2502~2640），整条轨迹的 `bdA` 就飞到两千米以上，和
    // 坐标所在的东北某平原校区差一个数量级，`laps_json` 的 `endAltAbs` 也跟着错。
    // 现在默认值改成真机实测区间。
    //
    // 幅值分配的真实依据（`evidence/obs_real_20261002.json` 逐点算出来的）：
    // 相邻点 |ΔbdA| 均值 1.13m、中位 0.8m、p90 2.9m、最大 4.7m，全程累计
    // 爬升 62.99m / 下降 64.69m，也就是**每公里约 37m 爬升**。早先按「相邻点
    // 只能动几十厘米」估的（那相对我们是 6.7m/km），爬升只有真机的 1/5，
    // 圈数据的 `elevationGain` 跟着偏小 4 倍。
    //
    // 现在按同一组统计量配：慢项管整条十几米的漂移，中项给 0.3rad/点的
    // 起伏，快项给接近 1rad/点的高频抖动——三项叠加后相邻点平均变化
    // ≈1.2m、最大 ≈2.5m，累计爬升 ≈38m/km，与真机同量级。
    // 相位由 seed 定，同 seed 可复现。
    // 现在按同一组统计量配，但**地形形态换成多倍频平滑值噪声**（余弦插值）：
    // 2026-12 真机对照（海拔 245.6~305.9m 那条）的地形是无周期的宽幅起伏
    // ——大尺度地形漂移 + 中尺度丘陵。正弦叠加会出现明显的周期感，一眼假；
    // 值噪声的每个倍频是一段随机的丘陵，没有周期。传感器高频项保留正弦
    // （它的相邻点统计量 mean|Δ|≈1.2 / max≈1.9 就是按真机标定的），
    // 另加极小的逐点白噪声做 GPS 抖动纹理。
    // 统计口径：相邻点 |Δ| 均值 ≈1.3m、最大 ≈2.3m（标定点距下），
    // 累计爬升 ≈40m/km，全程值域落在 (lo, hi) 内。相位由 seed 定，同 seed 可复现。
    let ph = |k: u64| {
        ((seed ^ k).wrapping_mul(0x9E37_79B9_7F4A_7C15) >> 40) as f64 / 16_777_216.0
            * std::f64::consts::TAU
    };
    let fi = idx as f64;
    let n_pts = ctx.n as f64;
    // 控制点哈希：seed + 倍频标签 + 控制点序号 → [-1, 1)
    let ctrl = |tag: u64, k: u64| -> f64 {
        let h = (seed ^ tag.wrapping_mul(0x9E37_79B9_7F4A_7C15))
            .wrapping_add(k.wrapping_mul(0xC2B2_AE3D_27D4_EB4F));
        ((h >> 40) as f64 / 8_388_608.0) - 1.0
    };
    // 一倍频值噪声：控制点间距 `spacing` 个采样点，控制点间余弦插值，
    // 幅度 `amp`。地形倍频的间距按**全程点数**取（n/3、n/9）：控制点间距
    // × 点距 = 全程周长的固定比例，采样密度变化时每公里的起伏频率不变。
    let octave = |tag: u64, spacing: f64, amp: f64| -> f64 {
        if spacing < 0.5 || amp <= 0.0 {
            return 0.0;
        }
        let x = fi / spacing;
        let k = x.floor();
        let frac = x - k;
        let a = ctrl(tag, k as u64);
        let b = ctrl(tag, k as u64 + 1);
        let w = (1.0 - (frac * std::f64::consts::PI).cos()) * 0.5;
        (a + (b - a) * w) * amp
    };
    let (base, half, lo, hi) = match alt_range {
        Some((lo, hi)) if hi > lo + 1.0 => (f64::midpoint(lo, hi), (hi - lo) / 2.0, lo, hi),
        // 默认：真机 `bdA` 实测 142.4~158.5，取 150 ± 8
        _ => (150.0, 8.0, 142.0, 158.0),
    };
    // 噪声项是**传感器噪声**，绝对量级，不随海拔区间放大：
    // 传一个 200~260m 的高原区间进去时，地形漂移该变大，但气压计抖动不会
    // 跟着变成 ±8m——那会让相邻点跳近 20 米，比真机假得多。
    // 量程很小（half < 8m）时按量程收缩，保证地形两项（0.67×half）+ 噪声
    // 峰值仍落在区间内——clamp 一旦触发会在边界压出一排平点，那才是明显的假。
    // 点距缩放：高频正弦的相位速率（rad/点）和噪声幅度都是对着真机
    // 标定记录（1683.83m / 114 点 ≈ 14.9m 点距）配的。慢跑的点距缩到
    // 6~7m 后逐点频率不变，等于同样的噪声每公里多抖 2 倍（issue #7 实测
    // 28m vs 真机 5m）。`alt_scale` 由 `build_points` 按点距算好传进来：
    // 标定点距（≥14.9m）时恒为 1.0；点距越密噪声越温和。
    // 地形倍频不缩——海拔区间是调用方给的真实地形，慢跑也该走完这个区间。
    let fast_amp = 1.8f64.min(half * 0.25) * alt_scale;
    let white_amp = 0.2f64.min(half * 0.04) * alt_scale;
    let altitude = if crate::track::replay::replay_enabled() {
        // 第五代：地形 = 真机海拔**原曲线**（`track::replay_data::ALT_SHAPE`，
        // 2026-12-14 真机 245.6~305.9m，600 点 / 2.5 秒一点，未平滑未限幅），
        // 按时间轴回放后映射到调用方的海拔区间（`replay::altitude_seeded_at`：
        // 长于模板拉伸铺满，短于模板按真实速率走前段）。在该函数里叠 seed
        // 驱动的随机变形：时间轴 ±1.8% 漂移、基线 ±7% 量程、中尺度起伏
        // ±3.5% 量程、逐点相关抖动 ±0.5m×alt_scale（不同记录形状不同，
        // 跨记录不再逐点相关）。
        //
        // 这里**不叠周期正弦**：真机曲线本身就带全程的不规则锯齿（相邻 2.5s
        // 采样 |Δ| 均值 0.82m、最大 8.66m），再叠一项周期 6.6 点的正弦会在
        // 图上画出等间距的梳齿——真机没有这种纹理。只留极小逐点白噪当 GPS
        // 抖动纹理（±0.2m 量级，防止采样点完美共线）。
        let t_sec = (p.time_ms - start_ms) as f64 / 1000.0;
        let span_m = hi - lo;
        lo + span_m
            * crate::track::replay::altitude_seeded_at(
                seed, t_sec, total_sec, span_m, alt_scale,
            )
            + ctrl(0xD4, idx as u64) * white_amp // 逐点 GPS 白噪声
    } else {
        base
            + octave(0xA1, (n_pts / 3.0).max(10.0), half * 0.45) // 大尺度地形漂移
            + octave(0xB2, (n_pts / 9.0).max(4.0), half * 0.22) // 中尺度丘陵
            + fast_amp * (fi * 0.95 * alt_scale + ph(3)).sin() // 传感器高频
            + ctrl(0xD4, idx as u64) * white_amp // 逐点 GPS 白噪声
    }
    .clamp(lo, hi);

    // `stepDistance`：真机是**整场一个常量**（唯一值集合
    // `{0.0, 3.7468809127807674}`：起步窗口 0、其余全点同值）。
    //
    // 早先这里发 `d_seg / seg_steps`（本段位移 / 本段步数），理由是「真机
    // 这是局部量」——凭形态猜语义，猜反了：逐点 0~3.9 来回跳的锯齿本身就是
    // 真机里不存在的形态。真机那个常量的语义没有证据（取值与步数、里程都
    // 不构成简单关系），只能照抄形态，见 [`step_distance_const`]。
    let step_distance = if in_startup {
        0.0 // 真机起步窗口 stepDistance 恒 0（位移被过滤，没有步幅可算）
    } else {
        step_distance_const(start_ms)
    };

    // 收尾段起点：真机第 83 个点（totalTime 408s，占全程 73%）起 state 变成 3
    let tail = if n >= 20 {
        ((n as f64) * 0.73) as usize
    } else {
        n
    };
    // 自动暂停点：真机是收尾转折点前连着的几个点（第 75~78、82 个点）
    let paused = n >= 20 && idx + 4 >= tail && idx < tail;

    PointWire {
        // 点间速度（m/s）：本点到上一点的位移 / 采样间隔。真机就是这么算的
        // （触类：idx42 真机 0.38 = 1.884m/5s），不是累计均值。
        avg_speed: R4::from(sp.avg_speed),
        // 海拔三兄弟不能是 0：服务端按它们算累计爬升，全 0 等于「在海底跑」
        bd_a: (altitude * 10.0).round() / 10.0,
        bd_d: (bearing * 10.0).round() / 10.0,
        bd_g: 1,
        // 低通后的点间速度（m/s），两拍均值。真机 2 位小数，且**恒不等于**
        // `speed/3.6`（那是把配速当 km/h 的错口径）。
        bd_s: R2::from(sp.bd_s),
        coor_type: "gcj02",
        count,
        dtr: 0.0,
        // flag 是**整场跑步的起始毫秒戳**，不是每个采样点各自的定位时刻；
        // 时间进度另外由 totalTime / gainTime / beginTime/endTime 表达。
        // 逐点递增反而是指纹，真机 114 个点全部相等。
        flag: start_ms,
        g_lat: (glat * 1e7).round() / 1e7,
        g_lng: (glng * 1e7).round() / 1e7,
        gain_time,
        // 服务端自增 id 的量级：真机这条记录的点是 3516~3629，连续递增。
        id: id_base(seed, 1200) + 3000 + idx as i64,
        // lat/lng 是**占位 -1.0**，真实坐标只走 gLat/gLng（GCJ-02）。
        // 真机 114 个点无一例外都是 -1.0 / -1.0；判点位的坐标取 gLat/gLng。
        lat: -1.0,
        lng: -1.0,
        loc_type: 1,
        location_id: "",
        // 排队序号：起步段全 0，之后**每 4 个点 +1** 的等宽台阶到 24
        // （`19→1、23→2、…、103→22`），不是按位置比例插值。
        queue_num: crate::track::queue_num(idx, n, startup),
        radius: (radius * 100.0).round() / 100.0,
        // **配速 min/km**，不是 km/h。真机 114/114 点满足
        // `speed × avgSpeed = 1000/60 = 16.6667`，这是判「单位有没有认反」
        // 唯一可靠的等式。
        speed: R4::from(sp.speed),
        // 三态：1 运动中、2 自动暂停、3 收尾。真机实测 {1: 78, 2: 5, 3: 31}，
        // 31 个 3 从第 83 个点覆盖到最后，5 个 2 紧挨在转折点之前。
        state: if idx >= tail {
            3
        } else if paused {
            2
        } else {
            1
        },
        // 局部步幅 = 本段位移 / 本段步数，不是「累计里程 / 全程步数」那种
        // 单调增长的累积平均值。
        step_distance,
        total_dis: (cum.0 * 10000.0).round() / 10000.0,
        total_time: cum.1,
        point_type: ptype,
        valid_dis: (cum.0 * 10000.0).round() / 10000.0,
        valid_time: cum.1,
    }
    // 真机点里**没有** steps 字段（步数只出现在 segment_json 的 avgStep /
    // laps_json 的 step 里），结构定义里也不再留位。
    .to_value()
}

/// 服务端自增 id 的起点。
///
/// 真机这条记录：点 3516~3629、段 733~757、速度/步频桶 1628~1682，都是
/// 服务端 DB 的连续自增列，客户端不参与发号。我们发出去的值只要落在同一
/// 量级、且同一条记录内连续递增就不会显眼，所以按起始时间派生一个稳定
/// 偏移（同一条记录内确定、不同记录不撞）。
pub(super) fn id_base(seed: u64, span: i64) -> i64 {
    let span = span.max(1) as u64;
    ((seed ^ seed.rotate_left(17)) % span) as i64
}

/// 从已组装好的点位数组切圈（每 1000m 一圈，末圈 `isFullLap=false`）。
///
/// 结构对齐真机 OBS `laps_json`（14 个字段）：
/// `avgPace` 用**分/公里**（十进制浮点，5'50"/km = 5.8333）、`avgStride` 用厘米、
/// `elevationGain` 按圈内正增量累计、`endAltRel` 相对首点海拔。
///
/// `avgPace` 的单位（2026-12-16 实测定死）：真机验收记录（Yaw-World-Android
/// 2026-11-30 实机）里详情 `speed` 是「分/公里」浮点，客户端 **×60** 归一成
/// 秒/公里再格式化成 `分'秒"`；OBS `laps_json` 的 `avgPace` 同单位。
///
/// v0.1.16 曾按参考实现注释把这里改成秒/公里（`436` 表示 7'16"）。实测提交后
/// App「每公里数据」把 8'02" 的圈（482 秒）显示成 `482'00"`——客户端把 482 当
/// 分/公里 ×60 = 482 分钟 0 秒。所以这里发十进制分钟/公里（`r4`），App 才会
/// 把 8.0333 渲染回 `8'02"`。
///
/// pace 原来发空数组。真机跑 2 公里必有 2 圈，空数组等于「这条轨迹没有
/// 分段信息」，而服务端的分段审核、圈配速展示都读这一列。
///
/// `total_steps` 是全程步数：真机点位里**没有** `steps` 字段，所以圈步数
/// 不能再从点位反解，改成按「圈内里程 / 全程里程 × 全程步数」分配，
/// 这样各圈 `step` 之和仍然精确等于 `totalSteps`（`audit_derived` 会核对）。
#[must_use]
pub fn build_laps_from_points(pts: &[Value], start_ms: i64, total_steps: i64) -> Vec<Value> {
    let mut laps: Vec<Value> = Vec::new();
    let Some(last) = pts.last() else { return laps };
    let last_dis = last
        .get("totalDis")
        .and_then(serde_json::Value::as_f64)
        .unwrap_or(0.0);
    let alt0 = pts
        .first()
        .and_then(|p| p.get("bdA"))
        .and_then(serde_json::Value::as_f64)
        .unwrap_or(0.0);
    if pts.len() < 2 || last_dis <= 0.0 {
        return laps;
    }

    let num = |q: &Value, k: &str| q.get(k).and_then(serde_json::Value::as_f64).unwrap_or(0.0);
    let r2 = |x: f64| (x * 100.0).round() / 100.0;
    let r4 = |x: f64| (x * 10000.0).round() / 10000.0;
    // 截至里程 d 的累计步数（按里程比例分配，全程末值正好等于 total_steps）
    let steps_at =
        |d: f64| -> i64 { ((total_steps as f64) * (d / last_dis).clamp(0.0, 1.0)).round() as i64 };

    let (mut last_d, mut last_t, mut last_steps, mut last_gain) = (0.0f64, 0i64, 0i64, 0.0f64);
    // 上限防止异常数据把循环卡死（每圈至少 1m 才继续）
    let mut guard = 0usize;
    while last_d < last_dis && guard < 10_000 {
        guard += 1;
        let d_now = (last_d + 1000.0).min(last_dis);
        let (mut t_now, mut altitude) = (num(last, "totalTime") as i64, num(last, "bdA"));
        let mut gain = 0.0f64;
        for pair in pts.windows(2) {
            let (a, b) = (&pair[0], &pair[1]);
            let climb = (num(b, "bdA") - num(a, "bdA")).max(0.0);
            let (da, db) = (num(a, "totalDis"), num(b, "totalDis"));
            if d_now < last_dis && db >= d_now && db > da {
                let k = (d_now - da) / (db - da);
                t_now = (num(a, "totalTime") + (num(b, "totalTime") - num(a, "totalTime")) * k)
                    .round() as i64;
                altitude = num(a, "bdA") + (num(b, "bdA") - num(a, "bdA")) * k;
                gain += climb * k;
                break;
            }
            gain += climb;
        }
        let steps = steps_at(d_now);
        let lap_d = d_now - last_d;
        let lap_t = t_now - last_t;
        let lap_steps = steps - last_steps;
        let idx = laps.len() as i64 + 1;
        laps.push(json!({
            "avgCadence": if lap_t > 0 { json!(r2(lap_steps as f64 / (lap_t as f64 / 60.0))) } else { Value::Null },
            "avgPace": if lap_t > 0 && lap_d > 0.0 { json!(r4(lap_t as f64 / 60.0 / (lap_d / 1000.0))) } else { Value::Null },
            "avgStride": if lap_steps > 0 { json!(r2(lap_d / lap_steps as f64 * 100.0)) } else { Value::Null },
            "cumulativeDuration": t_now,
            "distance": r4(lap_d),
            "duration": lap_t,
            "elevationGain": r2(gain - last_gain),
            "endAltAbs": r2(altitude),
            "endAltRel": r2(altitude - alt0),
            "flag": start_ms,
            "id": idx,
            "isFullLap": lap_d >= 1000.0,
            "lapIndex": idx,
            "step": lap_steps,
        }));
        last_d = d_now;
        last_t = t_now;
        last_steps = steps;
        last_gain = gain;
        // 末圈已到终点，避免 last_dis 恰好是整数倍时再切一个 0 长度圈
        if d_now >= last_dis {
            break;
        }
    }
    laps
}

/// 构造 OBS `segment_json`：真机那套「起步段 + 20 秒窗口 + 收尾段」的分段配速。
///
/// 真机依据（`evidence/obs_real_20261002.json`，555 秒 / 1683.83m，25 段，
/// id 733~757）：
///
/// - **首段特殊**：86 秒、`state=131072`(0x20000)、`distance` 只有 18.4m
///   —— 起步 GPS 漂移被过滤，不是真跑了 86 秒 18 米；
/// - **中间段严格 20 秒**、首尾相接无空洞（734~754 共 21 段）；
/// - **尾部不硬凑 20 秒**：真机倒数第二段 25s、末段 10s；
/// - `avgSpeed` 是**配速（分/公里）**不是 m/s：743 段 113.286m / 20s
///   → (20/60) 分 ÷ 0.113286 km = 2.94 分/公里，与该段 `avgSpeed`
///   2.9414 精确吻合；按 m/s 算会得到 5.66，差一倍；
/// - 25 段 `distance` 之和 = 1683.83m = `totalDis`；
/// - `speedStandard` 恒 900、`intervalStepModel` 恒 0、`avgStep == originAvgStep`；
/// - `flag` 全是整场起始戳，`id` 连续递增。
///
/// 我们这边比真机多两条保证，都是为了「三处口径一致」：
///
/// 1. 段时长之和**精确等于** `totalTime`：首段之后每段严格 20 秒，末段吃
///    余数（0 < 末段 ≤ 20 秒）。旧实现把末段钉死 10 秒、让倒数第二段吸收
///    20~39 秒的余数，结果中间会出现一个 35 秒的段，与「中间段严格 20 秒」
///    自相矛盾。
/// 2. `Σ段distance` **精确等于**末点的 `totalDis`：窗口两端插值理论上能
///    望远镜相消，但只要首段边界或末点时间戳有一处对不上（点的时间戳来自
///    秒级取整），差出来的里程就会凭空消失。这里按比例补回去，任何缝隙都
///    不会让段里程和少于 `totalDis`。
///
/// `total_steps` 按里程比例分摊到各段，段 `avgStep` 之和 ≈ `totalSteps`。
#[must_use]
pub fn build_segments_from_points(pts: &[Value], start_ms: i64, total_steps: i64) -> Vec<Value> {
    let mut segs: Vec<Value> = Vec::new();
    let Some(last) = pts.last() else { return segs };
    let total_sec = last
        .get("totalTime")
        .and_then(serde_json::Value::as_i64)
        .unwrap_or(0);
    let total_dis = last
        .get("totalDis")
        .and_then(serde_json::Value::as_f64)
        .unwrap_or(0.0);
    if pts.len() < 2 || total_sec <= 0 || total_dis <= 0.0 {
        return segs;
    }

    // ① 时间窗口：[起步段] [20s × n] [末段 = 余数]
    let first = crate::track::startup_sec(total_sec);
    let mut windows: Vec<(i64, i64)> = Vec::with_capacity(total_sec as usize / 20 + 2);
    // 起步段单独成一段（真机首段 86 秒、state=0x20000）
    if first > 0 {
        windows.push((0, first));
    }
    let mut t = first.max(0).min(total_sec);
    while total_sec - t > 20 {
        windows.push((t, t + 20));
        t += 20;
    }
    if t < total_sec {
        windows.push((t, total_sec));
    }
    // 末段不足 MIN_SEGMENT_SEC：从上一窗借几秒，别在报文尾部留一个 1 秒段。
    //
    // 真机的时间轴是 25 秒一段（首段 86 秒是起步段），最短的非末段也是 20 秒；
    // 但 `(total - 起步段) % 20 == 1` 时会切出一个 1 秒的末段（实测 5km/1800s
    // 就是 `1.0s / 3.8m`），服务端一看段表就知道这一段是拼出来的。
    if windows.len() >= 2 {
        let last = windows.len() - 1;
        let tail = windows[last].1 - windows[last].0;
        if tail < MIN_SEGMENT_SEC {
            let prev = windows[last - 1];
            let borrow = MIN_SEGMENT_SEC - tail;
            if (prev.1 - prev.0) - borrow >= MIN_SEGMENT_SEC {
                windows[last - 1].1 -= borrow;
                windows[last].0 -= borrow;
            }
        }
    }

    // ② 每个窗口的位移 = 窗口两端累计里程之差（插值），天然首尾相接
    let dis_at = |sec: i64| -> f64 { cumulative_dis_at(pts, sec) };
    let r2 = |x: f64| (x * 100.0).round() / 100.0;
    let idb = id_base(start_ms as u64, 300) + 700;

    // ③ 归一化：Σ窗内位移按比例铺回末点里程。
    //
    // 理论上 Σ(dis_at(we)-dis_at(ws)) 望远镜相消等于 dis_at(末点时间)，
    // 也就是末点的 totalDis。但窗口边界与点时间戳都是**秒级取整**出来的，
    // 首段边界一旦落在两个点之间偏一点、或者末点时间戳与 totalTime 差 1 秒，
    // 差额就是几十上百米地从段表里消失——表现是「Σ段距离 1559.8m，而
    // totalDis 1833.5m」这种段表和点集各说各话。
    //
    // 这里不猜差额怎么来的，直接按里程比例把它摊到每一段上：段表总和从
    // 构造上等于 totalDis，服务端拿段表逐段加也加不出第二个数字。
    let raw: Vec<f64> = windows
        .iter()
        .map(|&(ws, we)| (dis_at(we) - dis_at(ws)).max(0.0))
        .collect();
    let raw_sum: f64 = raw.iter().sum();
    let scale = if raw_sum > 1e-6 {
        total_dis / raw_sum
    } else {
        1.0
    };

    // 累计步数：按「到这一秒为止的累计里程占末点累计里程的比例」分配。
    // 分母取段表最后一个窗口的右端（而不是末点 totalDis），这样
    // `steps_at(末段右端) == total_steps` 恒成立，Σ段步数 == 报文总步数。
    let steps_end = windows.last().map_or(total_sec, |w| w.1);
    let steps_denom = (dis_at(steps_end)).max(1e-6);
    let steps_at = |sec: i64| -> i64 {
        (((total_steps as f64) * dis_at(sec) / steps_denom).round() as i64).clamp(0, total_steps)
    };

    for (i, &(ws, we)) in windows.iter().enumerate() {
        let dur = (we - ws).max(1);
        let dist = raw[i] * scale;
        // avgSpeed 是配速（分/公里），不是速度。位移过小（<5cm）时真机会
        // 报一个几千的分/公里天文数字，我们没有原始噪声可凑，记 0 表示
        // 「这一段没有有效位移」。
        let pace = if dist > 0.005 {
            (dur as f64 / 60.0) / (dist / 1000.0)
        } else {
            0.0
        };
        // 步数用**累计差值**分配，不用逐段独立 round：
        // 逐段 round 会让 Σ段步数 和报文里的 totalSteps 差几步（实测 1920 vs 1922），
        // 而服务端把段表加一遍就能对上总步数。累计差值天然望远镜相消，
        // Σ == totalSteps 是构造出来的，不是碰出来的。
        let steps = steps_at(we) - steps_at(ws);
        // 起步段 state=131072（0x20000）是真机给起步段的标记，其余段是 0。
        // 注意 `first == 0`（≤20 秒的短跑）时压根没有起步段，
        // 第一段就是普通 20 秒段，不能跟着标。
        let state: i64 = if first > 0 && i == 0 { 131_072 } else { 0 };
        segs.push(json!({
            "avgSpeed": (pace * 10000.0).round() / 10000.0,
            "avgStep": steps,
            "distance": r2(dist),
            "endTime": start_ms + we * 1000,
            "flag": start_ms,
            "id": idb + i as i64,
            "intervalStepModel": 0,
            "originAvgStep": steps,
            "speedStandard": 900,
            "startTime": start_ms + ws * 1000,
            "state": state,
        }));
    }
    segs
}

/// 累计里程在 `sec`（相对起跑，秒）处的值：点位按 totalTime 升序，线性插值。
pub(super) fn cumulative_dis_at(pts: &[Value], sec: i64) -> f64 {
    let num = |q: &Value, k: &str| q.get(k).and_then(serde_json::Value::as_f64).unwrap_or(0.0);
    if pts.is_empty() {
        return 0.0;
    }
    let mut prev = (0i64, num(&pts[0], "totalDis"));
    if sec <= prev.0 {
        return prev.1;
    }
    for q in &pts[1..] {
        let cur = (
            q.get("totalTime")
                .and_then(serde_json::Value::as_i64)
                .unwrap_or(0),
            num(q, "totalDis"),
        );
        if cur.0 >= sec {
            if cur.0 == prev.0 {
                return cur.1;
            }
            let k = (sec - prev.0) as f64 / (cur.0 - prev.0) as f64;
            return prev.1 + (cur.1 - prev.1) * k;
        }
        prev = cur;
    }
    prev.1
}
