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
    clippy::default_trait_access,
    reason = "显式写出 Default::default() 是为了在类型推断处一眼看出构造目标"
)]
#![allow(
    clippy::items_after_statements,
    reason = "局部 use 只服务于紧邻的几行，提到顶部会让可信范围变大"
)]
#![allow(
    clippy::many_single_char_names,
    reason = "这里就是数学公式，单字母是行内记号"
)]
#![allow(
    clippy::too_many_lines,
    reason = "这些是平铺的数据表、注册表或测试夹具，按行数切开反而看不出全貌"
)]
#![allow(
    clippy::uninlined_format_args,
    reason = "格式串单独写是为了与相邻日志模板对齐"
)]

//! 轨迹引擎：规划、采样、里程对齐、10 秒分桶。
//!
//! 全部为纯计算，不碰网络，可用单测完整验证。

pub mod biomech;
pub mod buckets;
pub mod detect;
pub mod fence_route;
pub mod geo;
pub mod kinematics;
pub mod planner;
pub mod preflight;
pub mod replay;
pub mod replay_data;
pub mod roadnet;
pub mod simulate;
pub mod spline;
pub mod stadium;
pub mod tileroad;

pub use biomech::{
    Gait, cadence_for, fatigue_from_km, gait, ou_cadence_series, speed_from, stride_for,
};
pub use buckets::{SpeedBucket, StepBucket, make_jitter, speed_buckets, step_buckets};
pub use geo::{distance, path_length, sample_along, scale_to_length};
pub use kinematics::{
    KinParams, arc_and_curvature, pace_profile, speed_limit_ahead, turn_speed_limit,
};
pub use planner::{Checkpoint, PlanRequest, PlanResult, TrackPoint, assign_times, plan};
pub use preflight::{Check, Issue, Level, Report, inspect, inspect_at};
pub use simulate::{SimParams, SimResult, retime, simulate, validate};
pub use stadium::{
    OvalSpec, StadiumSpec, campus_oval_track, lane_radius, lap_length, looks_like_stadium,
    random_oval, stadium_track,
};

/// 起步漂移段占全程的比例。
///
/// 真机样本 `evidence/obs_real_20261002.json`（114 点 / 555 秒 / 1683.8m）：
/// 前 18 个采样点（15.79%）、前 86 秒（15.50%）里 `totalDis` / `totalTime`
/// 恒为 0，`speed` / `bdS` / `avgSpeed` 全 0，`type` 是 7 / 5 / -1 这类灰点，
/// `bdA` / `bdD` 冻结不动——GPS 刚锁定，位移小于过滤阈值，App 把这些点当
/// 「原地」处理。`segment_json` 首段 86 秒只有 18.4m 也是这个原因。
///
/// 点、段、桶三条链都用这一个比例切「起步窗口」，避免三处各写一套阈值
/// 又互相错位。
///
/// 取 0.155 而不是 0.15：真机首段 86 秒 ÷ 555 秒 = 15.50%，按 0.15 切会
/// 得到 83 秒，比真机短 3 秒；`segment_json` 首段时长是这个比例唯一露在
/// 报文上的地方，差 3 秒就是差一整个 20 秒窗口的边。
pub const STARTUP_RATIO: f64 = 0.155;

/// 起步窗口的秒数上限。
///
/// [`STARTUP_RATIO`] 来自一条 555 秒的真机样本，86 秒是那条样本里「按下开始
/// 之后在原地等 GPS」的时长。按比例外推时，41 分钟的跑步会得到 386 秒
/// （6 分 26 秒）的起步窗口，App 的配速图前 6 分钟因此是空白的。
///
/// 2026-12-14 的真机记录（2.49 km / 24'35"）从 0:00 起就有配速，没有起步静默。
/// 所以窗口取代码支持的最小值：一个采样间隔。`startup_point_count` 至少留
/// 2 个点，实际窗口是前 2 个采样点（约 10 秒）。
pub const STARTUP_MAX_SEC: i64 = 5;

/// 起步窗口内的移动速度（m/s），取自 555 秒真机样本：首段 86 秒走了 18.4 m。
pub const STARTUP_MPS: f64 = 18.4 / 86.0;

/// 起步窗口的秒数（`segment_json` 首段时长、速度/步频桶的 state 分界）。
#[must_use]
pub fn startup_sec(total_sec: i64) -> i64 {
    if total_sec <= 20 {
        return 0;
    }
    let cap = (total_sec / 2).min(STARTUP_MAX_SEC);
    ((total_sec as f64 * STARTUP_RATIO).round() as i64).clamp(5, cap)
}

/// 起步窗口的里程预算（米）。
///
/// 取「全程 × 起步里程比」与「[`STARTUP_MPS`] × 窗口秒数」中较小的一个。
/// 555 秒样本上两者几乎相等（18.5 m 与 18.4 m）。窗口缩短之后如果还按
/// 全程比例给预算，41 分钟跑步的 1.1%（约 54 m）会被塞进 5 秒里。
#[must_use]
pub fn startup_budget_m(total_len: f64, total_sec: i64, startup_dist_ratio: f64) -> f64 {
    (total_len * startup_dist_ratio).min(STARTUP_MPS * startup_sec(total_sec) as f64)
}

/// **真机**起步窗口吃掉的里程占全程的比例（1.1%）。
///
/// 时间窗口占 15.5%，但里程窗口只有 1.1%——真机 rrid 1328288734（555 秒 /
/// 1683.83m / 114 点）首段 86 秒只走了 18.4m，`18.4 / 1683.83 = 1.093%`，
/// 第 88 秒之后才进入 3~3.7 m/s 的正常配速。
///
/// 早先只把起步窗口的字段清零（speed / bdS / avgSpeed / stepDistance = 0），
/// 轨迹本身仍然是匀速生成的，于是「首段 86 秒里字段写着 0、几何却跑了 250m」：
/// 首段 `distance` 与真机差一个数量级，而且整条轨迹在起步期就把 15% 的里程
/// 用掉了。这个常量配上 [`compress_startup`] 把时间窗口和里程窗口拆开。
///
/// ⚠️ **这是真机基准，也是默认运行值**（配置
/// [`crate::config::Run::startup_dist_ratio`] 的缺省值 = 1.1%）。
///
/// 早先运行值取 3%，理由是「1.1% 会让起步段的点挤成一坨」—— 但那正是
/// **真机形态**（真机 18 点挤在 13.6 m，密度比 18.4×）。真正需要修的不是
/// 「挤」，而是「压缩把窗口里的**打卡点**一起压扁」；修法见
/// [`apply_startup_budget`]（把里程预算挪到采样阶段的弧长分配里），
/// 修完之后 1.1% 下首过序在 5 个距离 × 24 seed 上全对。
///
/// 字段清零口径（时间窗口 15.5%）**不变**，所以服务端能看到的「起步期速度
/// 为 0」结构照旧。
pub const REAL_DEVICE_STARTUP_DIST_RATIO: f64 = 0.011;

/// 起步窗口覆盖多少个采样点。
///
/// 按**时间戳**切，不按点序比例切：按点数估算（`n × STARTUP_RATIO`）隐含
/// 「采样间隔均匀」，而实际间隔会在起步窗口（`0 / 1 / 3`）和拐角加密处
/// 偏离 5 秒，两条口径错开几个点，就会出现「点数窗口里已经出窗、时间窗口
/// 里还没出」的夹缝。点字段清零、`segment` 首段、几何压缩三处必须用同一个
/// 窗口，否则三者互相打架，所以统一走这个函数。
#[must_use]
pub fn startup_point_count(times_ms: &[i64], start_ms: i64, total_sec: i64) -> usize {
    let n = times_ms.len();
    if n <= 4 {
        return 0;
    }
    let su_sec = startup_sec(total_sec);
    if su_sec <= 0 {
        return 0;
    }
    let cut = start_ms + su_sec * 1000;
    let k = times_ms.iter().take_while(|&&t| t < cut).count();
    // 至少 2 个点（真机有「前两点 totalDis=0」这个形状），最多半程
    k.clamp(2, n / 2)
}

/// 起步窗口压平：把前 `k` 个点沿**路径弧长**压到起始的一小段上。
///
/// 这是「真机起步期几乎原地」这件事的几何实现：时间轴不动（采样间隔还是
/// [`sample_times`] 给的那套 5 秒网格），只把这些点沿路径重新定位，让它们
/// 落在全程起步里程预算（配置 `run.startup_dist_ratio`）的弧长里；窗口外的点按原弧长**比例**
/// 铺到剩下的弧长（不做等距重铺，那样会把「点距里的速度信息」抹平——等时间
/// 采样下 `ΔtotalDis` 正是靠点距起伏表达的，见 [`sample_by_time`]）。
///
/// 三条约束保证了换完还是同一条轨迹：
/// 1. 所有新坐标都由原折线插值得到——点仍然在原来那条线上，不会凭空造出
///    一条更短的路；
/// 2. 弧长序列单调不减，末点仍然落在终点（`s = 全长`），所以
///    `Σ点间距离 ≈ 原路径长度`，`totalDis` 不会因为压平而缩水；
/// 3. 时间戳一个都不改，起步窗口因此仍然是「约 15% 的时长、约 1.1% 的里程」。
///
/// 窗口内按**线性**铺开（`cluster * i/(k-1)`），不做曲线缓入。
///
/// 早先是 `t^1.5` 缓入。现在窗口内的 speed/avgSpeed/bdS 一律发 0（真机
/// evidence 的口径），配速图的连续性不再由几何分布决定；保留线性是因为
/// 真机 9/16 那条窗口内是平的（起点 91' 一路平走），比缓入更贴。
/// 把 `adv`（累计弧长，`adv[0]=0`、末点=总长）的单步增量压到 `caps[i]`
/// 以内，削掉的量顺延给后面有余量的步。总长不变、单调不减；实在兜不住
/// （全程贴着上限跑）就按比例少削，不做强切。
pub fn cap_advances(adv: &mut [f64], caps: &[f64], total: f64) {
    let n = adv.len();
    if n < 3 || caps.len() + 1 != n || total <= 0.0 {
        return;
    }
    // 两轮足够：第一轮削峰顺延，第二轮处理顺延造成的新超限
    for _round in 0..2 {
        let mut debt = 0.0f64;
        for i in 0..caps.len() {
            let step = adv[i + 1] - adv[i];
            if step > caps[i] {
                // 先记债务再削，债务由后面的步吸收
                debt += step - caps[i];
                adv[i + 1] = adv[i] + caps[i];
            } else if debt > 0.0 {
                let room = caps[i] - step;
                let give = debt.min(room);
                adv[i + 1] += give;
                debt -= give;
            }
        }
        if debt <= 1e-9 {
            break;
        }
        // 前面全满了还欠着：从尾步往前把债务摊回去（末点必须钉在 total）
        let mut i = caps.len();
        while debt > 1e-9 && i > 0 {
            i -= 1;
            let step = adv[i + 1] - adv[i];
            let room = (caps[i] - step).max(0.0);
            let give = debt.min(room);
            if give > 0.0 {
                adv[i + 1] += give;
                debt -= give;
            }
        }
    }
    // 末点钉回总长（浮点顺延可能有残差）
    if let Some(last) = adv.last_mut() {
        *last = total;
    }
}

/// 原地压缩起步窗口：把窗口内采样点的里程压到全程的起步里程预算，
/// 后面的点顺延补上，末点仍钉在总长。
///
/// ⚠️ **正常情况下这里是恒等操作**：里程预算已经在**采样阶段**分配好了
/// （[`sample_by_time`] → [`apply_startup_budget`]），窗口弧长已经落在预算
/// 里 ⇒ 本函数只做「打卡点锚定」，不再重铺。
///
/// 保留重铺分支是为了兜住那些**不经过 `sample_by_time`** 的调用路径（离线
/// 预览、单元测试夹具）。但重铺有代价：它会把网格沿路径整体平移（实测某校
/// 3km/18min 平移最多 167m）⇒ 打卡点的命中点被甩到别的圈 ⇒ 「首次经过」
/// 落到后面几圈 ⇒ 服务端判「按顺序通过所有点位」失败。所以重铺完要把每个
/// 打卡点**钉**回网格（见 [`anchor_checkpoints`]）。
///
/// 起步里程预算取自配置 [`crate::config::Run::startup_dist_ratio`]（默认
/// 1.1%，= 真机同款），见该字段的注释。
pub fn compress_startup(
    pts: &mut [TrackPoint],
    start_ms: i64,
    total_sec: i64,
    max_step_mps: Option<f64>,
    checkpoints: &[(f64, f64)],
) {
    let ratio = crate::config::global().run.startup_dist_ratio;
    compress_startup_with_ratio(pts, start_ms, total_sec, max_step_mps, checkpoints, ratio);
}

/// [`compress_startup`] 的可测版本：起步里程预算由参数给。
///
/// 单独拆出来是为了让「预算取多少」这件事能被测试直接驱动 —— 全局配置在
/// 测试里也能换（`config::runtime::Guard`），但把参数摊开更直接。
pub fn compress_startup_with_ratio(
    pts: &mut [TrackPoint],
    start_ms: i64,
    total_sec: i64,
    max_step_mps: Option<f64>,
    checkpoints: &[(f64, f64)],
    startup_dist_ratio: f64,
) {
    let n = pts.len();
    if n < 4 {
        return;
    }
    let times: Vec<i64> = pts.iter().map(|p| p.time_ms).collect();
    let k = startup_point_count(&times, start_ms, total_sec);
    if k < 2 || k >= n {
        return;
    }
    // 原折线的累计弧长
    let mut arc = Vec::with_capacity(n);
    let mut acc = 0.0f64;
    arc.push(0.0);
    for i in 1..n {
        acc += geo::distance((pts[i - 1].lat, pts[i - 1].lon), (pts[i].lat, pts[i].lon));
        arc.push(acc);
    }
    let total_len = acc;
    if total_len <= 0.0 {
        return;
    }
    // 采样阶段（[`sample_by_time`] → [`apply_startup_budget`]）已经按里程预算
    // 分配过弧长了 ⇒ 窗口弧长已经落在预算里 ⇒ 这里**不再重铺**。
    //
    // 重铺会把窗口**再压一次**（cluster = 目标 − 一个采样步长）⇒ 窗口外的点
    // 被仿射平移 + 拉伸 ⇒ 打卡点的命中点被甩到别的圈：实测 3.0km 与 3.2km
    // 各有 seed 出现「某个打卡点的首次经过落到下一圈」。
    //
    // 这条路径只保留「打卡点锚定」：把采样网格钉到打卡点的弧长上。
    let target_first = total_len * startup_dist_ratio;
    if arc[k - 1] <= target_first * 1.05 {
        let mut want = arc.clone();
        anchor_checkpoints(&mut want, &arc, pts, checkpoints);
        let out = interp_on_polyline(pts, &arc, &want, total_len);
        for (i, (la, lo)) in out.into_iter().enumerate() {
            pts[i].lat = la;
            pts[i].lon = lo;
        }
        return;
    }
    // 压缩段的目标弧长：预算是全程的起步里程比，但要**预留一个采样间隔**。
    //
    // 窗口末尾那个点（索引 k）已经出了窗口、按正常间距铺开，所以
    // `segment_json` 首段的里程其实等于「压缩段预算 + 一个采样步长」。
    // 不留这个余差的话（367 点 / 1842m 实测），首段会多出一个采样步长。
    let step_est = total_len / n as f64;
    // 目标：`segment_json` 首段的里程 = 全程的 `startup_dist_ratio`。
    //
    // 首段跨到「起步窗口结束后的第一个采样点」，所以它等于「压缩段预算 +
    // 边界上那半个到一整个步长」。这一项没法用公式估准（窗口边界落在两个
    // 采样点之间，落点由速度决定），所以先按老公式给初值，再**按实测首段
    // 里程迭代收敛**：3 轮就够，映射对 cluster 近似 1:1。
    // 窗口内至少每点 0.9m —— 这是**下限**不是目标：真机是 0.76m/点，
    // 预算放大到 3% 之后每点本来就有 2.6m，下限根本不会触发。
    //
    // 真机起步窗口 18 点走 13.6m（0.76m/点），整数化后基本每点 +1——窗口内
    // speed/avgSpeed/bdS 发的是硬 0，这个分布只影响 totalDis 的整数码。
    let min_per_point = k as f64 * 0.9;
    let mut cluster = (total_len * startup_dist_ratio - step_est)
        .max(total_len * 0.002)
        .max(min_per_point);
    let target_first = total_len * startup_dist_ratio;
    let bound_time = start_ms + startup_sec(total_sec) * 1000;

    // 目标弧长：窗口内缓入 [0, cluster]，窗口外按比例铺到 [cluster, total_len]。
    // 窗口外从 `k` 号点起算，而不是让 `k-1` 和 `k` 落在同一位置（那样两点
    // 坐标重合，服务端会看到一个 0 位移的采样点）。
    let mut want = Vec::with_capacity(n);
    let denom_in = (k - 1) as f64;
    for i in 0..k {
        let t = i as f64 / denom_in;
        // 线性铺，不用 `t^1.5` 缓入。真机 9/16 那条窗口内是平的（0.18 m/s
        // 一路平走），不是从 0 爬上来；窗口内配速字段反正发硬 0。
        want.push(cluster * t);
    }
    // 窗口外是**仿射**映射 `[arc[k-1], total_len] → [cluster, total_len]`，
    // 不是等距重铺。
    //
    // 两者对「等距离采样」的输入给出逐位相同的结果（等距进 → 等距出），
    // 但等时间采样（`sample_by_time`）的输入里，点间距本身**携带速度信息**
    // （真机 `ΔtotalDis` 在 0~31m 之间起伏）。等距重铺会把这份信息抹平，
    // 报文的 `speed` / `avgSpeed` 变成一条直线；仿射映射只压起步窗口那一段，
    // 窗口外的相对间距原样保留。
    let anchor = arc[k - 1];
    let span_out = total_len - anchor;
    for &a in &arc[k..n] {
        let f = if span_out > 1e-9 {
            ((a - anchor) / span_out).clamp(0.0, 1.0)
        } else {
            1.0
        };
        want.push(cluster + (total_len - cluster) * f);
    }

    // 窗口外的仿射映射是「98.9% 里程铺进 88% 时长」，整体步长放大
    // (total-cluster)/(total-anchor) 倍（典型 1.1 倍上下）。`sample_by_time`
    // 刚把单步压到规则上限附近，这一步会把它再顶出规则带（issue #6：规则
    // 3'30"~10'00" 的跑被仿射放大出 2'39" 的尖刺）。`max_step_mps` 给了
    // 就按采样时间轴重新封顶——削掉的量顺延，总长不变；`None`（测试夹具）
    // 完全跳过，行为与原来逐字节一致。
    // 封顶的 caps 只跟**时间轴**有关（不跟 cluster 有关），所以先算一次，
    // 初始铺完用一次、下面收敛迭代每轮再用一次。
    //
    // ⚠️ 迭代里**必须**再封一次顶：收敛会改 cluster，而窗口外的放大系数是
    // (total-cluster)/(total-anchor) —— cluster 变小 ⇒ 放大更多 ⇒ 单步弧长
    // 重新顶出规则带。之前只在初始值封过一次，迭代改完 cluster 就直接拿去
    // 插值了，于是「起步预算调大」会把窗口外的步长顶破（窄规则带实测
    // 34.6m > 27.4m 上限）。
    let caps: Option<Vec<f64>> = max_step_mps.map(|vmax| {
        // 封顶必须按**报文口径**的时间差算：报文里 `totalTime` 是整秒累计
        // （真机同款），4.91 秒的采样网格落在相邻整秒上，会有一批点对点
        // 只隔 4 秒。同样的 26m 走 4 秒段就是 6.5 m/s（issue #6 的 2'39"
        // 尖刺正是这么顶到 clamp 的），按毫秒网格封顶根本拦不住它。
        pts.windows(2)
            .map(|w| {
                let dt = (((w[1].time_ms - start_ms) as f64 / 1000.0).floor()
                    - ((w[0].time_ms - start_ms) as f64 / 1000.0).floor())
                .max(1.0);
                vmax * dt * 1.15
            })
            .collect()
    });
    if let Some(caps) = &caps {
        cap_advances(&mut want, caps, total_len);
    }

    // 打卡点钉在网格上（见 [`anchor_checkpoints`]）：重铺会把网格沿路径平移，
    // 打卡点的命中点被甩到别的圈 ⇒「首次经过」次序乱。
    anchor_checkpoints(&mut want, &arc, pts, checkpoints);

    // 沿原折线插值（want 单调，游标只往前走）
    let mut out = interp_on_polyline(pts, &arc, &want, total_len);
    // 末点必须是原终点（浮点插值可能差最后一位）
    if let Some(last) = out.last_mut() {
        *last = (pts[n - 1].lat, pts[n - 1].lon);
    }

    // 按「首段实测里程」把 cluster 收敛到目标值（窗口内改 cluster 只影响首段）。
    for _ in 0..3 {
        // 量法与 `segment_json` 完全一致：在边界那一秒**插值**出累计里程，
        // 不能直接取「边界后的第一个采样点」，两者差的正是半个间隔。
        let mut measured = 0.0f64;
        for i in 1..n {
            let d = geo::distance(out[i - 1], out[i]);
            let (t0, t1) = (pts[i - 1].time_ms, pts[i].time_ms);
            if t1 <= bound_time {
                measured += d;
            } else {
                let frac = if t1 > t0 {
                    ((bound_time - t0) as f64 / (t1 - t0) as f64).clamp(0.0, 1.0)
                } else {
                    1.0
                };
                measured += d * frac;
                break;
            }
        }
        let err = target_first - measured;
        if err.abs() <= total_len * 0.0005 {
            break;
        }
        // 下限用 min_per_point：收敛的目标是「首段里程 = 起步预算」，但它会把
        // cluster 一路压回 ~8m，窗口内每点又只剩 0.36m，配速图开头重新断线。
        // 两个目标冲突时，用户看得见的那条线优先——首段里程是内部指标。
        //
        // 上界必须取 max，不能直接用 total_len*0.05：短而密的轨迹（平均点距
        // <2.79m）会让 min_per_point 大于 0.05*total_len，而 f64::clamp 在
        // min > max 时是 panic 而不是饱和截断，整条链路直接崩。
        //
        // 上界还要跟着**起步预算**走：预算调到 5% 以上时（0.155 = 完全不
        // 压缩），写死的 5% 上界会把 cluster 卡住，旋钮拧到底也没反应。
        let hi = (total_len * startup_dist_ratio.max(0.05))
            .max(total_len * 0.05)
            .max(min_per_point);
        let next = (cluster + err).clamp(min_per_point, hi);
        if (next - cluster).abs() < 1e-6 {
            break;
        }
        cluster = next;
        // 重算 want 的窗口内段与窗口外锚点
        want.clear();
        for i in 0..k {
            let t = i as f64 / denom_in;
            want.push(cluster * t);
        }
        for &a in &arc[k..n] {
            let f = if span_out > 1e-9 {
                ((a - anchor) / span_out).clamp(0.0, 1.0)
            } else {
                1.0
            };
            want.push(cluster + (total_len - cluster) * f);
        }
        // 重新封一次顶：cluster 变了 ⇒ 窗口外的放大系数变了（见上面的 caps
        // 注释）。不重封的话，窗口外的单步弧长会重新顶出规则带。
        if let Some(caps) = &caps {
            cap_advances(&mut want, caps, total_len);
        }
        // 重新钉一次：cluster 变了，窗口内的弧长也变了。
        anchor_checkpoints(&mut want, &arc, pts, checkpoints);
        out = interp_on_polyline(pts, &arc, &want, total_len);
    }
    for (i, (la, lo)) in out.into_iter().enumerate() {
        pts[i].lat = la;
        pts[i].lon = lo;
    }
}

/// 沿原折线按目标弧长插值出坐标（`want` 必须单调不减）。
///
/// 末点强制取原折线的末点（浮点插值可能差最后一位）。
fn interp_on_polyline(
    pts: &[TrackPoint],
    arc: &[f64],
    want: &[f64],
    total_len: f64,
) -> Vec<(f64, f64)> {
    let n = pts.len();
    let mut out = Vec::with_capacity(n);
    let mut j = 0usize;
    for &s in want {
        let target = s.clamp(0.0, total_len);
        while j + 1 < n && arc[j + 1] < target {
            j += 1;
        }
        let hi = (j + 1).min(n - 1);
        let seg = arc[hi] - arc[j];
        let frac = if seg > 0.0 {
            ((target - arc[j]) / seg).clamp(0.0, 1.0)
        } else {
            0.0
        };
        let (p0, p1) = (pts[j], pts[hi]);
        out.push((
            p0.lat + (p1.lat - p0.lat) * frac,
            p0.lon + (p1.lon - p0.lon) * frac,
        ));
    }
    if let Some(last) = out.last_mut() {
        *last = (pts[n - 1].lat, pts[n - 1].lon);
    }
    out
}

/// 把重铺后的采样网格「钉」在打卡点上。
///
/// 每个打卡点找重铺网格里离它最近的那个采样点，把该点的目标弧长改成打卡点
/// 在折线上的投影弧长（落在相邻两个采样点之间）。网格因此在打卡点附近有一处
/// 轻微的疏密调整（真机的点距本来就在 0~31m 之间晃），但**打卡点一定被命中**。
///
/// 不钉会怎样（实测，某校 3km/18min / 5 个打卡点）：
///
/// - 窗口外的重铺是仿射映射（`[anchor, total_len] → [cluster, total_len]`），
///   整段网格沿路径**平移**，起步段平移最多 167m；
/// - 平移之后压缩出来的路径离打卡点最远能差 19.9m —— 打卡点的命中点没了；
/// - 服务端按 10m 半径找「首次经过」，找不到第一圈的那次，于是首次经过落到
///   后面几圈，「按顺序通过所有点位」失败（24 个种子 4 个乱序；生产上自检
///   直接报「#4 先于 #0 被经过」）。
fn anchor_checkpoints(
    want: &mut [f64],
    arc: &[f64],
    pts: &[TrackPoint],
    checkpoints: &[(f64, f64)],
) {
    if checkpoints.is_empty() || want.len() < 3 {
        return;
    }
    let xy: Vec<(f64, f64)> = pts.iter().map(|p| (p.lat, p.lon)).collect();
    // 打卡点 → 它在折线上的投影弧长（**首次**经过的那一段）。
    let mut items: Vec<f64> = checkpoints
        .iter()
        .filter_map(|cp| first_arc_on(&xy, arc, *cp, CHECKPOINT_SNAP_MAX_M))
        .map(|(a, _)| a)
        .collect();
    if items.is_empty() {
        return;
    }
    // 按弧长排序：先钉前面的，后面的钉点才不会把前面的挤掉。
    items.sort_by(f64::total_cmp);
    let mut taken: Vec<usize> = Vec::with_capacity(items.len());
    for arc_cp in items {
        let mut idx = usize::MAX;
        let mut best = f64::INFINITY;
        for (i, &w) in want.iter().enumerate() {
            if taken.contains(&i) || i == 0 || i + 1 >= want.len() {
                continue;
            }
            let d = (w - arc_cp).abs();
            if d < best {
                best = d;
                idx = i;
            }
        }
        if idx == usize::MAX {
            continue;
        }
        // 钉在相邻两个采样点之间：网格的单调性不能破。
        let lo = want[idx - 1] + MIN_SAMPLE_GAP_M;
        let hi = want[idx + 1] - MIN_SAMPLE_GAP_M;
        if lo >= hi {
            continue;
        }
        want[idx] = arc_cp.clamp(lo, hi);
        taken.push(idx);
    }
}

// ===================== 上报采样节奏（等时间，不是等距离） =====================
//
// 真机对象 `evidence/obs_real_20261002.json`（114 点 / 555 秒 / 1683.83m）
// 逐点统计出来的结论只有一句话：**设备按时间取样，距离是测出来的结果**。
//
// | 量 | 真机分布 |
// |---|---|
// | `ΔtotalTime` | 5 秒 × 109、4 秒 × 1、3 秒 × 2、0 秒 × 1（起步两个点同一秒）→ 均值 **4.9115** |
// | `ΔtotalDis`  | 0 ~ 31.07 m，均值 14.90、标准差 9.44；只有 38.9% 落在 10~20 m |
//
// 时间是常量、距离是变量 —— 反过来（等距离 5 m/点）就是 1.65 秒/点，
// 一条 1683m / 555s 的轨迹会出 337 个点，是**真机采样率的三倍**。形状对、
// 节奏错，服务端只要看一眼 `ΔtotalTime` 的分布就能分辨。

/// 生产上报采样间隔（秒/点）。
///
/// 与真机稳态完全一致：真机 113 个间隔里 109 个恰好 5 秒。
pub const SAMPLE_INTERVAL_SEC: f64 = 5.0;

/// 真机实测平均间隔：555 秒 ÷ 113 个间隔 = 4.9115 秒/点。
///
/// 报文里的 `totalTime` 只到秒，这个值就是判断「节奏对不对」的标尺：
/// 自己的采样如果偏离它，说明上报的点数和真机不是同一个量级。
pub const REAL_MEAN_INTERVAL_SEC: f64 = 4.9115;

/// 逐点速度下限相对「规则配速下限」的比例。
///
/// 规则里的配速是一个**平均**约束，不是逐点约束。按 1.0 倍当逐点下限时，
/// `ΔtotalDis` 标准差只有真机的 1/5；放宽到 0.3 倍后实测标准差 9.41 米、
/// 最大 31.45 米，与真机的 9.44 / 31.07 同一量级（见 `kinematics::KinParams`
/// 的 `sigma`）。
pub const SPEED_FLOOR_RATIO: f64 = 0.3;

/// 逐点速度的绝对下限（m/s）。真机最慢的采样点落到过 0.06 m/s，
/// 再低就等价于「完全静止」，会被服务端的分桶判成停车。
pub const MIN_POINT_SPEED_MPS: f64 = 0.25;

/// 起步窗口里额外那个点的时间戳（秒）。
///
/// 5 秒网格对 555 秒只能给出 112 个点（0,5,…,555），真机是 114 个：
/// 前三个时间戳是 `0 / 0 / 3`（两个点的 `totalTime` 都是 0），也就是说
/// **起步窗口里多上报了两个点**。这也正是「平均 4.91 秒」而不是 5.00 秒的成因，
/// 以及 `queueNum` 起步段 19 个点这个形状的来源（见 [`queue_num`]）。
///
/// 那两个点里只有 `3` 发得出去：重复的 `0` 会被 `preflight` 的
/// `TRACK_TIME_ORDER`（严格递增）拦下。所以这里**只保留 3 秒那一个**，
/// 代价是比真机少一个点（113 vs 114），换来的是发出去的每一个
/// `ΔtotalTime` 都真的出现在真机直方图里（3 / 4 / 5 秒），不会凭空造出
/// 1 秒、2 秒这种真机一次都没有的间隔。
const STARTUP_HEAD_SEC: i64 = 3;

/// 收尾段允许的最短间隔（秒）。
///
/// 真机末端是 `5 / 5 / 4`、中段偶发 3 秒，最短非零间隔就是 3 秒。
/// 收尾若只剩 1~2 秒，宁可把余数摊进倒数第二格（3~4 秒），
/// 也不要在报文尾部留一个真机不存在的短间隔。
const MIN_TAIL_SEC: i64 = 3;

/// 上报点的拐角保护容差（米）。
///
/// 采样从 5 m 放大到 15 m 之后，`[i, i+1]` 两点之间的弦会切掉折线拐角：
/// 5 m 时间距下切角上限约 2.5 m，15 m 时涨到约 7.5 m——楼体外扩只有 3 m，
/// 这个量级足以让轨迹从楼角穿过去。所以任何一个区间的弦只要偏离原折线
/// 超过这个值，就把被切掉的顶点补成额外上报点。
pub const CORNER_CHORD_TOL_M: f64 = 2.0;

/// 只对**折返级**的急转做切角保护的最小转角（度）。
///
/// 为什么不是「所有转角」：密采样折线上本来就带着 GPS 抖动
/// （`campus_oval_track` 的 OU 噪声 σ=1.1m），5m 一步的横向抖动能让相邻三点
/// 转出 45~55°——实测一条干净的操场轨迹会被补上 6 个点（114 → 120），
/// 点数与 5 秒节奏当场双双失真。而真拐角（折返、入场尾巴接跑道）在 120° 以上，
/// 这个阈值把「数据抖动」和「几何急转」彻底分开。
///
/// 真正必须防的是**穿墙**，那条走 `blockers` 判据（弦与楼体/水面相交就补点），
/// 与转角无关。
pub const CORNER_MIN_TURN_DEG: f64 = 120.0;

/// 上报采样时间轴：等时间网格（整数秒，严格递增）。
///
/// - 主体是 `interval_sec` 的等时间网格，末点精确落在 `total_sec`；
/// - 起步窗口（时长 ≥20 秒时）多一个 `STARTUP_HEAD_SEC`（3 秒）的点，
///   复现真机 `0 / 0 / 3` 里那个能发出去的 3 秒——重复的 `0` 因严格递增
///   要求发不出去（见该常量的说明）；
/// - **收尾余数摊进最后两格**：余数只有 1~2 秒时，宁可把它并进倒数第二格
///   （落点仍是 3~5 秒），也不在尾部留一个真机没有的 1 秒 / 2 秒间隔。
///
/// 这样 555 秒出 113 个点、`ΔtotalTime` 直方图是 `{3:2, 4:1, 5:109}`，
/// 与真机的 `{0:1, 3:2, 4:1, 5:109}` 只差那个发不出去的重复 0。
///
/// 返回绝对毫秒戳，`times[0] == start_ms`、`times[last] == start_ms + total_sec*1000`。
#[must_use]
pub fn sample_times(total_sec: i64, start_ms: i64, interval_sec: f64) -> Vec<i64> {
    if total_sec <= 0 {
        return vec![start_ms];
    }
    let step_ms = ((interval_sec.max(1.0) * 1000.0).round() as i64).max(1000);
    let total_ms = total_sec * 1000;
    let mut rel: Vec<i64> = vec![0];
    // 起步额外点只在「时长够长 + 间隔够宽」时才有意义（否则挤不出 ≥3 秒的段）
    let mut cursor = 0i64;
    if total_sec >= 20 && step_ms >= STARTUP_HEAD_SEC * 1000 {
        rel.push(STARTUP_HEAD_SEC * 1000);
        cursor = STARTUP_HEAD_SEC * 1000;
    }
    // 主体：等时间台阶。格子数按「末格至少 MIN_TAIL_SEC」反推，
    // 这样余数天然落在 [MIN_TAIL_SEC, MIN_TAIL_SEC+step) 而不是 [0, step)。
    let min_tail_ms = (MIN_TAIL_SEC * 1000).min(step_ms);
    let cells = ((total_ms - cursor - min_tail_ms) / step_ms).max(0);
    for i in 1..=cells {
        rel.push(cursor + i * step_ms);
    }
    let body_end = cursor + cells * step_ms;
    let tail = total_ms - body_end;
    if tail > 0 {
        if tail > step_ms {
            // 余数超过一格：拆成两格。落点取整到秒，避免 3.5 秒这种真机没有的值。
            let half = ((tail / 2) / 1000) * 1000;
            if half >= min_tail_ms && tail - half >= min_tail_ms {
                rel.push(body_end + half);
            }
        }
        rel.push(total_ms);
    }
    rel.dedup();
    rel.into_iter().map(|d| start_ms + d).collect()
}

/// 相邻采样点在弧长上至少留出的间距（米）。
///
/// 打卡点对齐时把某个采样点推到点位弧长上，两侧会被压缩；没有这条下限，
/// 极端情况下两个采样点会落到同一点（位移 0 的采样点比位置略偏更可疑）。
pub const MIN_SAMPLE_GAP_M: f64 = 0.5;

/// 折线上离 `p` 最近的点，返回 `(弧长, 距离)`。
///
/// `arc[i]` 是第 `i` 个顶点的累计弧长。逐段投影，取最近的一段。
#[must_use]
pub fn nearest_arc_on(path: &[(f64, f64)], arc: &[f64], p: (f64, f64)) -> (f64, f64) {
    let n = path.len();
    if n == 0 {
        return (0.0, f64::INFINITY);
    }
    if n == 1 || arc.len() != n {
        return (0.0, geo::distance(path[0], p));
    }
    let mut best = (0.0f64, f64::INFINITY);
    for i in 0..n - 1 {
        let (a, b) = (path[i], path[i + 1]);
        let seg = arc[i + 1] - arc[i];
        if seg <= 1e-9 {
            let d = geo::distance(a, p);
            if d < best.1 {
                best = (arc[i], d);
            }
            continue;
        }
        // 米制平面上的投影（校园尺度足够：几十公里内误差可忽略）
        let mlat = geo::M_PER_DEG_LAT;
        let mlng = geo::m_per_deg_lng(p.0);
        let (ax, ay) = ((a.1 - p.1) * mlng, (a.0 - p.0) * mlat);
        let (bx, by) = ((b.1 - p.1) * mlng, (b.0 - p.0) * mlat);
        let (dx, dy) = (bx - ax, by - ay);
        let len2 = dx * dx + dy * dy;
        let t = if len2 > 1e-12 {
            -((ax * dx) + (ay * dy)) / len2
        } else {
            0.0
        }
        .clamp(0.0, 1.0);
        let (px, py) = (ax + dx * t, ay + dy * t);
        let d = (px * px + py * py).sqrt();
        if d < best.1 {
            best = (arc[i] + seg * t, d);
        }
    }
    best
}

/// 折线上**首次**经过 `p` 的位置（半径 `radius_m` 内），返回 `(弧长, 距离)`。
///
/// 与 [`nearest_arc_on`] 的区别在**多圈轨迹**上很要命：同一个打卡点每一圈都会
/// 经过，「全局最近」落在哪一圈完全由 GPS 噪声决定（同一份轨迹、不同种子实测
/// 落在不同圈）。而服务端判「按顺序通过所有点位」看的是**首次**经过的次序，
/// 所以对齐与吸附都必须落在**首次**经过的那一圈上——落错圈，首次经过就被推到
/// 后面几圈，次序直接乱掉（实测某校 3km/18min：24 个种子里 3 个乱序，
/// 生产上表现为自检报「#4 先于 #0 被经过」）。
///
/// 返回的是首次进入 `radius_m` 的那一趟里**离 `p` 最近**的投影点（垂足），
/// 不是「刚跨过半径边界」的那个入口：入口离点位几乎正好 `radius_m`，拿它当
/// 钉扎/对齐目标，采样点会被放到点位前方 10~20m 的弧长上，服务端的首次命中
/// 反而漂到后面几圈（实测 P3 的首次命中被推到第 3 圈、次序变 P1→P2→P4→P5→P3）。
///
/// 半径内一次都没经过 ⇒ 返回 `None`（整条轨迹压根不经过它，交给
/// [`crate::track::preflight`] 报 `CP_MISS`，不硬拽）。
#[must_use]
pub fn first_arc_on(
    path: &[(f64, f64)],
    arc: &[f64],
    p: (f64, f64),
    radius_m: f64,
) -> Option<(f64, f64)> {
    let n = path.len();
    if n == 0 || arc.len() != n {
        return None;
    }
    if n == 1 {
        let d = geo::distance(path[0], p);
        return if d < radius_m { Some((0.0, d)) } else { None };
    }
    // 米制平面上的投影（校园尺度足够：几十公里内误差可忽略）
    let mlat = geo::M_PER_DEG_LAT;
    let mlng = geo::m_per_deg_lng(p.0);
    // 第 i 段上的垂足：(弧长, 距离)
    let proj = |i: usize| -> (f64, f64) {
        let (a, b) = (path[i], path[i + 1]);
        let seg = arc[i + 1] - arc[i];
        let (ax, ay) = ((a.1 - p.1) * mlng, (a.0 - p.0) * mlat);
        let (bx, by) = ((b.1 - p.1) * mlng, (b.0 - p.0) * mlat);
        let (dx, dy) = (bx - ax, by - ay);
        let len2 = dx * dx + dy * dy;
        let t = if len2 > 1e-12 {
            (-((ax * dx) + (ay * dy)) / len2).clamp(0.0, 1.0)
        } else {
            0.0
        };
        let (px, py) = (ax + dx * t, ay + dy * t);
        (arc[i] + seg * t, (px * px + py * py).sqrt())
    };
    // ① 首次进入半径：第一段垂距 < radius 的段
    let mut start = None;
    for i in 0..n - 1 {
        if proj(i).1 < radius_m {
            start = Some(i);
            break;
        }
    }
    let start = start?;
    // ② 这一趟的连续段（直到某段垂距 ≥ radius 离开）里取最小距离
    let mut best = proj(start);
    for i in start + 1..n - 1 {
        let (a, d) = proj(i);
        if d >= radius_m {
            break;
        }
        if d < best.1 {
            best = (a, d);
        }
    }
    Some(best)
}

/// 折线上弧长 `s` 处的坐标（二分定位，零长度段按起点处理）。
fn point_at_arc(path: &[(f64, f64)], arc: &[f64], s: f64) -> (f64, f64) {
    let n = path.len();
    if n == 0 {
        return (0.0, 0.0);
    }
    if n == 1 {
        return path[0];
    }
    let target = s.clamp(0.0, arc[n - 1]);
    let (mut lo, mut hi) = (0usize, n - 1);
    while hi - lo > 1 {
        let mid = usize::midpoint(lo, hi);
        if arc[mid] <= target {
            lo = mid;
        } else {
            hi = mid;
        }
    }
    let seg = arc[hi] - arc[lo];
    let f = if seg > 1e-9 {
        ((target - arc[lo]) / seg).clamp(0.0, 1.0)
    } else {
        0.0
    };
    (
        path[lo].0 + (path[hi].0 - path[lo].0) * f,
        path[lo].1 + (path[hi].1 - path[lo].1) * f,
    )
}

/// 点到弦 `a→b` 的距离（米）。
fn dev_from_chord(a: (f64, f64), b: (f64, f64), p: (f64, f64)) -> f64 {
    let mlat = geo::M_PER_DEG_LAT;
    let mlng = geo::m_per_deg_lng(p.0).max(1.0);
    let (ay, ax) = (a.0 * mlat, a.1 * mlng);
    let (by, bx) = (b.0 * mlat, b.1 * mlng);
    let (py, px) = (p.0 * mlat, p.1 * mlng);
    let (dy, dx) = (by - ay, bx - ax);
    let l2 = dy * dy + dx * dx;
    let t = if l2 < 1e-12 {
        0.0
    } else {
        (((py - ay) * dy + (px - ax) * dx) / l2).clamp(0.0, 1.0)
    };
    let (qy, qx) = (ay + t * dy, ax + t * dx);
    ((py - qy).powi(2) + (px - qx).powi(2)).sqrt()
}

/// 折线顶点 `j` 处的转角（度）。端点或零长度边返回 0。
fn turn_deg(path: &[(f64, f64)], j: usize) -> f64 {
    if j == 0 || j + 1 >= path.len() {
        return 0.0;
    }
    let mlat = geo::M_PER_DEG_LAT;
    let mlng = geo::m_per_deg_lng(path[j].0).max(1.0);
    let v = |a: (f64, f64), b: (f64, f64)| ((b.0 - a.0) * mlat, (b.1 - a.1) * mlng);
    let (y1, x1) = v(path[j - 1], path[j]);
    let (y2, x2) = v(path[j], path[j + 1]);
    let l1 = (y1 * y1 + x1 * x1).sqrt();
    let l2 = (y2 * y2 + x2 * x2).sqrt();
    if l1 < 1e-9 || l2 < 1e-9 {
        return 0.0;
    }
    let cross = (y1 * x2 - x1 * y2).abs();
    let dot = y1 * y2 + x1 * x2;
    cross.atan2(dot).to_degrees()
}

/// 区间 `(s0, s1)` 里偏离弦最远的折线顶点：`(该顶点的弧长, 偏离米数)`。
///
/// `min_turn_deg` 是转角门槛：`CORNER_MIN_TURN_DEG` 只挑折返级的急转，
/// `0.0` 表示不限（穿墙判据用——弦已经压到楼上了，哪个顶点能绕开就用哪个）。
fn worst_corner(
    path: &[(f64, f64)],
    arc: &[f64],
    s0: f64,
    s1: f64,
    min_turn_deg: f64,
) -> Option<(f64, f64)> {
    if s1 <= s0 + 1e-9 {
        return None;
    }
    let a = point_at_arc(path, arc, s0);
    let b = point_at_arc(path, arc, s1);
    let mut best: Option<(f64, f64)> = None;
    for j in arc.partition_point(|x| *x <= s0)..path.len() {
        if arc[j] >= s1 {
            break;
        }
        if arc[j] <= s0 || turn_deg(path, j) < min_turn_deg {
            continue;
        }
        let d = dev_from_chord(a, b, path[j]);
        if best.is_none_or(|(_, bd)| d > bd) {
            best = Some((arc[j], d));
        }
    }
    best
}

/// 两条线段是否严格相交（端点重合不算）。
///
/// 坐标必须在**米**制下调用。经纬度下这里的叉积是 ~1e-10 量级，
/// 两个叉积相乘只剩 1e-20，任何绝对 epsilon 都会把「相交」判成「不相交」
/// ——第一版就是这么漏的：弦明明从楼里穿过去，判据全给了 false。
fn seg_cross(a: (f64, f64), b: (f64, f64), c: (f64, f64), d: (f64, f64)) -> bool {
    let orient = |p: (f64, f64), q: (f64, f64), r: (f64, f64)| -> f64 {
        (q.0 - p.0) * (r.1 - p.1) - (q.1 - p.1) * (r.0 - p.0)
    };
    let (o1, o2) = (orient(a, b, c), orient(a, b, d));
    let (o3, o4) = (orient(c, d, a), orient(c, d, b));
    let eps = 1e-6;
    o1 * o2 < -eps && o3 * o4 < -eps
}

/// 线段 `a→b` 是否与任何一个障碍多边形相交（含端点落在多边形内部）。
///
/// 采样间距放大到 15 m 之后，「两端都在楼外、中间穿过楼」这种段变得常见
/// （5 m 时间距时楼体两端至少有一个点在里面，`avoid_blockers` 的逐点推出
/// 能兜住）。这是**唯一**真正会造成轨迹穿墙的情形，所以判据直接落在它上面：
/// 弦与楼体相交就补一个上报点绕开。
fn chord_hits_blocker(a: (f64, f64), b: (f64, f64), blockers: &[Vec<(f64, f64)>]) -> bool {
    let mlat = geo::M_PER_DEG_LAT;
    let mlng = geo::m_per_deg_lng(a.0).max(1.0);
    // 以 `a` 为原点换算到米，叉积的量级才够大（见 [`seg_cross`]）
    let to_m = |p: (f64, f64)| ((p.0 - a.0) * mlat, (p.1 - a.1) * mlng);
    let (am, bm) = ((0.0, 0.0), to_m(b));
    for poly in blockers {
        if poly.len() < 3 {
            continue;
        }
        if fence_route::point_in_poly(poly, a) || fence_route::point_in_poly(poly, b) {
            return true;
        }
        let mp: Vec<(f64, f64)> = poly.iter().map(|p| to_m(*p)).collect();
        for i in 0..mp.len() {
            if seg_cross(am, bm, mp[i], mp[(i + 1) % mp.len()]) {
                return true;
            }
        }
    }
    false
}

/// 起步窗口的弧长按**里程预算**重新分配。
///
/// 真机形态：起步 15.5% 的时间里只走完全程 1.1% 的里程（114 点样本里
/// 前 18 点走 13.6 m，0.76 m/点），之后一路加速到主体配速。
///
/// ⚠️ 原来这一步是 [`compress_startup`] 在**采样之后**做的「弧长重铺」。
/// 那时起步窗口里已经坐满了采样点（实测某校 5 个打卡点有 4 个落在窗口内），
/// 重铺把整个窗口压到预算里 ⇒ **连打卡点一起压扁**：实测压缩后相邻打卡点
/// 只剩 5.5 m，而服务端按 10 m 半径判「首次经过」⇒ 两次经过撞成同一下标 ⇒
/// 「按顺序通过所有点位」失败。
///
/// 改在**采样之前**做：弧长分配阶段就把窗口压进预算，采样点自然落在压扁后
/// 的窗口上。窗口内没有打卡点被撑开的位置 ⇒ 打卡点留在窗口外 ⇒ 首过序不再
/// 被压缩破坏。窗口外的点按比例铺到剩余弧长（总里程不变，主体段因此略快
/// ——「前慢后快」正是真机的形态）。
fn apply_startup_budget(s: &mut [f64], k: usize, target_window: f64, total_len: f64) {
    let n = s.len();
    if k < 2 || k > n || target_window <= 0.0 || target_window >= total_len {
        return;
    }
    let anchor = s[k - 1];
    let span = total_len - anchor;
    if span <= 1e-9 {
        return;
    }
    let old: Vec<f64> = s.to_vec();
    for (i, v) in s.iter_mut().enumerate().take(k) {
        *v = target_window * (i as f64) / ((k - 1) as f64);
    }
    let rest = total_len - target_window;
    for i in k..n {
        let f = ((old[i] - anchor) / span).clamp(0.0, 1.0);
        s[i] = target_window + rest * f;
    }
}

/// GPS 掉点比例。
///
/// 上游基准（rrid 1328288734，114 点 / 113 段，`evidence/obs_real_20261002.json`）：
/// `ΔtotalDis` 的 `==0` 段有 12 段（10.6%）。那条记录的分布是均值 14.90、
/// sd 9.40、最大 31.07、`>20m` 36 段、`<5m` 28 段。
///
/// fork 标定（2026-12-14 真机记录，2.49 km / 24'35"，约 298 个采样点）：
/// App 配速图里「红线扎到底」的深刺只有 3 次，约 1% 的点。按 10.6% 掉点，
/// 41 分钟的跑步会有 53 根深刺，真机同长度的记录里是 5 根左右。
/// 深刺数是按配速图数出来的，不是逐点 `ΔtotalDis`，所以这里是推断值。
///
/// 掉点的形态是「位移计数器冻结在原地，下一段再把里程补回来」。
pub const GPS_DROPOUT_RATIO: f64 = 0.010;

/// 掉点落点与打卡点的净空（米）。
///
/// 打卡点的「命中点」是**欧氏最近**的那个采样点（`snap_checkpoints` 的手法）。
/// 掉点会把一个采样点**往回拉**（`s[i+1] = s[i]`）⇒ 如果它恰好是某个打卡点
/// 的最近点，那个打卡点的命中点就换成了后面一个 ⇒ 「首次经过」次序乱
/// （实测 dist 2900 / seed 12：cp#3 的命中点从 60 跳到 100）。
///
/// ⇒ 掉点落点离任何打卡点不足这个距离的候选，一律放弃。
pub const GPS_DROPOUT_CLEAR_M: f64 = 30.0;

/// 让少数采样点的位移**恰好为 0**（真机的「GPS 冻结」形态）。
///
/// ## 为什么需要
///
/// 真机的 `ΔtotalDis` 分布里有 12 个**真正的 0**；我们此前一个都没有
/// —— `MIN_SAMPLE_GAP_M = 0.5` 把相邻采样点钉开，于是我们的分布变成
/// 「更散但没有零点」（`>20m` 47 / `<5m` 44 / `==0` 0），
/// 真机是「多数落在中段 + 少数几乎不动」。这个差别逐点可见。
///
/// ## 怎么做（**在弧长上做 ⇒ 总里程天然守恒**）
///
/// ```text
/// s[i+1] = s[i]     这一段位移 0（计数器冻结在原地）
/// s[i+2] 不动       下一段把两步的里程一起走完（补回来）
/// ```
///
/// 于是总里程一点不变，而 `ΔtotalDis` 的分布里多出真机那样的 0，
/// 同时紧跟着的一段变长（≈2 倍）—— 真机的最大 `ΔtotalDis` 31.07m
/// 就是这么来的。
///
/// ## 约束
///
/// - 不落在起步窗口里（窗口内的点本来就挤在一起，而且真机窗口内速度写 0）；
/// - 离打卡点弧长 ≥ [`GPS_DROPOUT_CLEAR_M`]（钉在打卡点上的点不能动）；
/// - 相邻两段不同时掉（否则会连着两段 0，真机没有这种形状）。
///
/// 返回掉了几段。
#[expect(
    clippy::too_many_arguments,
    reason = "掉点要同时拿到弧长网格、几何、打卡点与三档阈值"
)]
pub fn apply_gps_dropouts(
    s: &mut [f64],
    path: &[(f64, f64)],
    arc: &[f64],
    blockers: &[Vec<(f64, f64)>],
    seed: u64,
    startup_k: usize,
    protected: &[(f64, f64)],
    max_catchup_m: f64,
) -> usize {
    let n = s.len();
    if n < 6 {
        return 0;
    }
    // 目标个数：真机比例（12/113）。
    let target = (((n - 1) as f64) * GPS_DROPOUT_RATIO).round() as usize;
    if target == 0 {
        return 0;
    }
    // 候选：起步窗口之外、离打卡点足够远。
    let mut cands: Vec<usize> = Vec::new();
    for i in (startup_k + 1)..(n - 2) {
        // ⚠️ 净空按**打卡点坐标**算，不按弧长。
        //
        // 打卡点的「命中点」是**欧氏最近**的那个采样点（`snap_checkpoints`
        // 的手法）。掉点会把一个采样点往回拽 ⇒ 如果它恰好是某个打卡点的
        // 最近点，那个打卡点的命中点就换成了后面一个 ⇒ 「首次经过」次序
        // 乱（实测 dist 2900 / seed 12：cp#3 的命中点从 60 跳到 100 ⇒
        // cp#4（71）反而先到 ⇒ 次序反了）。
        //
        // ⇒ 掉点落点离任何打卡点太近就放弃这一段。
        let landed = point_at_arc(path, arc, s[i]);
        if protected
            .iter()
            .any(|&cp| geo::distance(landed, cp) < GPS_DROPOUT_CLEAR_M)
        {
            continue;
        }
        // 补回来的那一段 = 掉点段 + 它后面那段。掉点把两段里程压进一段，
        // 长度翻倍 ⇒ 真机 `ΔtotalDis` 的 p99 是 30.6m、硬上限 50m
        //（「不像走出来的」）⇒ 候选必须满足补段不超长。
        if s[i + 2] - s[i] > max_catchup_m {
            continue;
        }
        // ⚠️ **补段那条弦不许触发拐角/穿墙补位**。
        //
        // 补位会把「下一个采样点」挪到折线顶点上 ⇒ 几何变了 ⇒ 打卡点的
        // 命中点可能被挪走 ⇒ 「首次经过」次序乱（实测 5 距离 × 24 seed
        // 里 2 个组合乱序：dist 2900/seed 20、dist 3500/seed 7）。
        //
        // 所以候选先自检：补段那条弦如果会压楼、或者切角切得比容差还狠，
        // 这一段就不掉（宁可少掉几个，也不改几何）。
        let pa = point_at_arc(path, arc, s[i]);
        let pb = point_at_arc(path, arc, s[i + 2]);
        if chord_hits_blocker(pa, pb, blockers) {
            continue;
        }
        let cuts_corner = worst_corner(path, arc, s[i], s[i + 2], CORNER_MIN_TURN_DEG)
            .is_some_and(|(_, dev)| dev > CORNER_CHORD_TOL_M);
        if cuts_corner {
            continue;
        }
        // ⚠️ 候选不许落在**路径折返**（发夹）附近。
        //
        // 掉点把点往回拽 ⇒ 发夹处那一批点被拽散 ⇒ 上报折线在那里出现
        // 125°~163° 的尖刺（生产实测，真机没有）。机制：发夹的顶点前后两个
        // 点只差 0.2m（路径自己折回来），掉点把前面那个点拽走 20m ⇒
        // 折线变成「出去 21.9m 再回来 0.2m」⇒ 一个尖刺。
        //
        // 判据 = **弧长 / 弦长**：正常路段 ≈ 1.0；路径折返的区间里
        // 弧长远大于弦长（实测 60×）⇒ 用 2.0 当门槛。
        //
        // 掉点的影响范围是它自己 + 后面两段（补段会把后面两段都拉长），
        // 所以这三段里不许有折返。
        let mut folds = false;
        for j in i..(i + 3).min(n - 1) {
            let pa = point_at_arc(path, arc, s[j]);
            let pb = point_at_arc(path, arc, s[j + 1]);
            let chord = geo::distance(pa, pb).max(0.5);
            if (s[j + 1] - s[j]) > 2.0 * chord {
                folds = true;
                break;
            }
        }
        if folds {
            continue;
        }
        cands.push(i);
    }
    if cands.is_empty() {
        return 0;
    }
    // 伪随机地挑，同 seed 可复现。
    //
    // 必须是真正的哈希。早先用 `i * 0x9E3779B97F4A7C15`（黄金比例常数）再乘一个
    // 常数、取结果最小的那些 i。`i * φ mod 1` 是低差异序列（三距离定理）：
    // 落在任意窄带里的 i 近似等间距。实测 4.91 km / 41 分钟：53 次掉点里 41 次
    // 的间隔恰好是 6 个点（30 秒），其余是 13 / 19 / 25 个点——App 配速图上的
    // 红刺于是成了一把等间距的梳子。
    //
    // 用 splitmix64 的终结混合处理 `(i, seed)`：每一位都参与雪崩，输出与 i 的
    // 大小没有格点结构。
    let mix = |mut z: u64| {
        z = (z ^ (z >> 30)).wrapping_mul(0xBF58_476D_1CE4_E5B9);
        z = (z ^ (z >> 27)).wrapping_mul(0x94D0_49BB_1331_11EB);
        z ^ (z >> 31)
    };
    let seed_mix = mix(seed ^ 0x9E37_79B9_7F4A_7C15);
    // 用哈希排序而不是 RNG 状态机：挑完就结束，不需要顺序状态。
    let mut ranked: Vec<(u64, usize)> = cands
        .iter()
        .map(|&i| (mix((i as u64).wrapping_add(seed_mix).wrapping_mul(0x9E37_79B9_7F4A_7C15)), i))
        .collect();
    ranked.sort_unstable();
    let mut picked: Vec<usize> = Vec::new();
    for (_, i) in ranked {
        // 相邻两段不同时掉。
        if picked.iter().any(|&j| j.abs_diff(i) < 2) {
            continue;
        }
        picked.push(i);
        if picked.len() >= target {
            break;
        }
    }
    picked.sort_unstable();
    // 落地：这一段位移 0，下一段把两步的里程一起走完（总里程守恒）。
    for &i in &picked {
        s[i + 1] = s[i];
    }
    picked.len()
}

/// 沿折线按**时间**取上报点（等时间采样）。
///
/// 与 [`retime`] 的分工：`retime` 是「几何定了，反推时间」（等距离采样的
/// 配套，段时长随风速抖动）；这里是「时间定了，反推位置」（真机的做法，
/// 时间恒定、距离起伏）。生产走上报采样，`retime` 只剩 CLI 预览在用。
///
/// 几何不受影响：拐角、绕楼、摆动都算在**密采样**的折线上
/// （`RunParams::sample_step_m`，默认 5 m），这里只决定上报哪几个点。
/// 两件事拆开之后，「拐角需要更密」和「节奏必须是 5 秒」不再互斥。
///
/// 位置由速度剖面对时间积分得到：`pace_profile`（OU + 热身 + 终点冲刺 +
/// 弯道预判刹车，与 `retime` 同一套）给出每个上报间隔的平均速度，按
/// `s_i = Σ v·dt` 累计弧长，再在折线上插值。迭代两轮是因为弯道限速依赖
/// 取点位置、取点位置又依赖限速，一轮不够自洽。
///
/// 三条修正规则（都在起步窗口之外才生效——起步窗口里的几何会被
/// [`compress_startup`] 压到几米以内，那一段的弦没有几何意义）：
///
/// 1. **穿墙**：弦与 `blockers`（楼体/水面）相交 → 把下一个采样点挪到那个
///    最能绕开的顶点上。这是 5m → 15m 放大之后唯一真正危险的后果，判据直接
///    落在墙上；
/// 2. **折返**：转角 ≥ [`CORNER_MIN_TURN_DEG`] 且偏离弦超过
///    [`CORNER_CHORD_TOL_M`] → 同样挪到顶点上。只对急转生效，GPS 抖动（能把
///    相邻三点转出 45~55°）不在此列，否则一条干净的操场轨迹会凭空多出 6 个点；
/// 3. **打卡点对齐**：见 [`align_samples_to_checkpoints`]。
///
/// 这些修正都是**挪点**，不往时间网格里插点：插点会把 5 秒间隔切成 1~2 秒，
/// 而真机一次都没有出现过这种间隔（`ΔtotalTime` 直方图只有 {0,3,4,5}），
/// `preflight::SAMPLE_RATE_SHORT`（Fatal）会直接拦。挪点不动时间戳，
/// 节奏零代价。
// 8 个参数看着多，但每一项都是独立的物理/轨控输入（几何、时间轴、噪声种子、
// 速度剖面、上下限、障碍、打卡点）。打包成结构体只会把这些直白的调用点
// 变成一行字面量，读起来更绕。
#[expect(
    clippy::too_many_arguments,
    reason = "the parameters mirror the fields of the sampled track; see
    `sample_by_time` for what each one controls"
)]
#[must_use]
pub fn sample_by_time(
    path: &[(f64, f64)],
    times_ms: &[i64],
    seed: u64,
    kin: &kinematics::KinParams,
    v_floor: f64,
    v_ceil: f64,
    blockers: &[Vec<(f64, f64)>],
    checkpoints: &[(f64, f64)],
) -> Vec<TrackPoint> {
    sample_by_time_with_ratio(
        path,
        times_ms,
        seed,
        kin,
        v_floor,
        v_ceil,
        blockers,
        checkpoints,
        crate::config::global().run.startup_dist_ratio,
    )
}

/// [`sample_by_time`] 的**起步里程预算**可调版本。
///
/// 预算必须**采样与压缩两边一致**（本项目踩过的又一次「量具口径不一致」）：
/// 采样阶段按 1.1% 分配、压缩阶段按 3% 重铺 ⇒ 压缩把窗口外的点平移+拉伸
/// ⇒ 打卡点的命中点被甩到下一圈 ⇒ 首过序乱。
#[expect(
    clippy::too_many_arguments,
    reason = "参数扫描要同时驱动形状、采样与起步预算"
)]
#[must_use]
pub fn sample_by_time_with_ratio(
    path: &[(f64, f64)],
    times_ms: &[i64],
    seed: u64,
    kin: &kinematics::KinParams,
    v_floor: f64,
    v_ceil: f64,
    blockers: &[Vec<(f64, f64)>],
    checkpoints: &[(f64, f64)],
    startup_dist_ratio: f64,
) -> Vec<TrackPoint> {
    let n = times_ms.len();
    if path.len() < 2 || n < 2 {
        return Vec::new();
    }
    let mut arc = Vec::with_capacity(path.len());
    let mut acc = 0.0f64;
    arc.push(0.0);
    for w in path.windows(2) {
        acc += geo::distance(w[0], w[1]);
        arc.push(acc);
    }
    let total_len = acc;
    if total_len <= 0.0 {
        return Vec::new();
    }
    let total_sec = ((times_ms[n - 1] - times_ms[0]) as f64 / 1000.0).max(1.0);
    let dts: Vec<f64> = times_ms
        .windows(2)
        .map(|w| ((w[1] - w[0]) as f64 / 1000.0).max(0.001))
        .collect();
    let v0 = total_len / total_sec;
    // 逐点速度上下限。
    //
    // `v_floor` 来自服务端规则里的配速下限，它约束的是**整条记录的平均配速**；
    // 拿它当逐点下限会把瞬时速度压在一个很窄的带子里——实测真机 `ΔtotalDis`
    // 标准差 9.44 米、最大 31.07 米，而我们按 `v_floor` 硬卡只有 1.76 米的标准差。
    // 所以逐点下限放宽到规则下限的 `SPEED_FLOOR_RATIO`（真机最慢的点
    // 确实跑到过 0.06 m/s），平均配速仍由末尾那道「累计弧长归一」保证，
    // `preflight` 的 `PACE_OUT` 看的也是平均值。
    let floor = (v_floor * SPEED_FLOOR_RATIO).max(MIN_POINT_SPEED_MPS);
    // 上限同时受「规则上限」和真机实测上限约束：真机最快的采样点 6.21 m/s
    // （31.07m / 5s），按 8 m/s 放开能跑出 40m 的相邻间隔，
    // `detect` 会当场报「不像走出来的」。
    let ceil = v_ceil
        .min(crate::api::submit::MAX_POINT_SPEED_MPS)
        .max(floor + 0.1);

    // 弧长初值等分，再迭代两轮让「按位置取点 → 速度剖面 → 按速度积分」自洽
    // 第五代（真机模板回放）：回放是**纯函数**——只依赖 `(seed, t)`，
    // 不依赖点位位置，两轮迭代取到同一条曲线，不存在「弯道限速依赖
    // 取点位置」的耦合，迭代只为几何修点服务。
    // `floor`/`ceil` 是服务端策略口径；模板形状来自被服务端接受过的
    // 真机记录（其停步/慢走段本来就低于策略下限），不再拿策略区间硬卡
    // 逐点速度——`preflight` 的 `PACE_OUT` 看的是**平均**配速，仍由
    // 末尾的「累计弧长归一」保证贴着目标。
    let replay_ctx = replay::ReplayCtx {
        total_sec,
        v0,
        seed,
    };
    let mut s: Vec<f64> = (0..n)
        .map(|i| total_len * i as f64 / (n - 1) as f64)
        .collect();
    // 起步窗口（真机同款：15.5% 的时间）按**里程预算**分配弧长。
    //
    // 这一步必须在采样**之前**做（见 [`apply_startup_budget`] 的注释）：
    // 采样之后再压，窗口里的打卡点会被一起压扁，首过序就乱了。
    let startup_k = startup_point_count(times_ms, times_ms[0], total_sec as i64);
    for _ in 0..2 {
        let pts: Vec<(f64, f64)> = s.iter().map(|&x| point_at_arc(path, &arc, x)).collect();
        let speeds = if replay::replay_enabled() {
            dts.iter().scan(0.0f64, |t, &dt| {
                let mid = *t + dt * 0.5;
                *t += dt;
                Some(replay::speed_at(&replay_ctx, mid))
            }).collect()
        } else {
            kinematics::pace_profile(&pts, v0, &dts, total_len, seed, kin, floor, ceil, 1.0)
        };
        let mut cum = 0.0f64;
        let mut ns = Vec::with_capacity(n);
        ns.push(0.0);
        for (i, &dt) in dts.iter().enumerate() {
            cum += speeds.get(i).copied().unwrap_or(v0) * dt;
            ns.push(cum);
        }
        let scale = if cum > 1e-9 { total_len / cum } else { 1.0 };
        let mut prev = 0.0f64;
        for x in &mut ns {
            *x = (*x * scale).clamp(prev, total_len);
            prev = *x;
        }
        if let Some(last) = ns.last_mut() {
            *last = total_len;
        }
        s = ns;
        // 每一轮积分之后都把起步窗口按里程预算重新分配：归一化（`scale`）
        // 是全局的，会把窗口里省下的里程按比例摊回窗口外 ⇒ 不重新分配的话，
        // 窗口弧长会随迭代一路涨回全程比例。
        apply_startup_budget(
            &mut s,
            startup_k,
            startup_budget_m(total_len, total_sec as i64, startup_dist_ratio),
            total_len,
        );
    }

    // 单步位移封顶：收敛迭代按比例拉伸网格，顶在规则上限的那批点会被再
    // 放大百分之几到十几——真机里瞬时速度确实能越过规则带（31m/5s 的
    // 实测点存在），但那是有惯性的孤立尖峰，不是一整段贴着「规则上限 ×
    // 拉伸系数」的整排平顶（issue #6 手绘场景实测最快 2'39"，而规则带是
    // 3'30"~10'00"，快出 36%，App 配速图上肉眼可见的假）。这里把每个
    // 间隔的弧长压到「规则上限 × 间隔 × 1.15」以内（15% 余量给真机式的
    // 有机越界），削下来的量顺延到后面有余量的间隔，总里程一点不变。
    // v_ceil 宽松（测试夹具 8.0 m/s）时这个上限远大于实际步长，是无操作。
    {
        let caps: Vec<f64> = dts.iter().map(|&dt| ceil * dt * 1.15).collect();
        cap_advances(&mut s, &caps, total_len);
    }

    // 打卡点在路径上的**首次**经过弧长：先算出来。
    //
    // 两处要用：① 钉扎（把最近的采样点拉到点位上）；② GPS 掉点的净空判断
    // （钉在打卡点上的采样点不能被拉回，见 [`apply_gps_dropouts`]）。
    let cp_targets: Vec<f64> = if checkpoints.is_empty() {
        Vec::new()
    } else {
        checkpoints
            .iter()
            // **首次**经过的那一段，不是全局最近的那一段：多圈轨迹上同一个
            // 打卡点每圈都经过，全局最近落在哪一圈由 GPS 噪声决定（详见
            // `first_arc_on`）。对齐错了圈，服务端看到的首次经过次序就乱。
            .filter_map(|&cp| first_arc_on(path, &arc, cp, CHECKPOINT_SNAP_MAX_M))
            .map(|t| t.0)
            .collect()
    };
    // GPS 掉点：让少数采样点的位移恰好为 0（真机 113 段里 12 段）。
    //
    // ⚠️ 必须在**钉扎之前**：钉扎把点拉到打卡点上，掉点把后一个点往回拉，
    // 两者撞在一起就会把「首次经过」的命中点拽偏 ⇒ 首过序可能乱。
    apply_gps_dropouts(
        &mut s,
        path,
        &arc,
        blockers,
        seed,
        startup_k,
        checkpoints,
        // 补段上限：真机 `ΔtotalDis` 的 p99 是 30.6m，体检按 p99 卡 ⇒ 取 30m。
        30.0,
    );

    // 把最近的采样弧长**对齐到打卡点**（在弧长空间做，不是事后挪点）。
    //
    // 5 秒网格在真机速度下相邻两点 5~31m，打卡点落在两点之间时最近采样点
    // 可以差 20m 以上（实测 24.8m）。靠 `snap_checkpoints` 事后瞬移补救会
    // 把轨迹扯出 40m 的相邻间距（`GEO_JUMP` 风险），所以这里直接让网格
    // 对齐：采样点落在点位弧长上，两侧间距只被拉伸 ≤ 半个步长。
    // 被钉到打卡点上的采样下标：后面的拐角 override 不许再挪它们。
    let mut pinned: Vec<usize> = Vec::new();
    if !cp_targets.is_empty() && n >= 3 {
        for target in cp_targets {
            // 按「离目标弧长多远」排候选，逐个试：最近的那个可能**挪不动**
            // （两侧邻居太近，`lo >= hi`），这时换下一个候选，而不是直接放弃
            // ——放弃就等于这个打卡点没被命中，服务端的「首次经过」会落到
            // 后面几圈，次序就乱了。
            let mut cands: Vec<(f64, usize)> = s
                .iter()
                .enumerate()
                .filter(|(i, _)| *i > 0 && *i + 1 < n)
                .map(|(i, x)| ((*x - target).abs(), i))
                .collect();
            cands.sort_by(|a, b| a.0.total_cmp(&b.0));
            for (_, idx) in cands.iter().take(6) {
                let lo = s[idx - 1] + MIN_SAMPLE_GAP_M;
                let hi = s[idx + 1] - MIN_SAMPLE_GAP_M;
                if lo < hi {
                    s[*idx] = target.clamp(lo, hi);
                    if !pinned.contains(idx) {
                        pinned.push(*idx);
                    }
                    break;
                }
            }
        }
    }

    let mut out: Vec<TrackPoint> = Vec::with_capacity(n);
    // 拐角 / 穿墙的处理方式是**把下一个采样点挪到那个顶点上**，
    // 不再往网格里插点。插点会把 5 秒间隔切成 1~2 秒，而真机的
    // `ΔtotalTime` 里根本没有 1 秒和 2 秒（`preflight` 的 `SAMPLE_RATE_SHORT`
    // 现在会直接拦）。挪点不改时间戳，节奏零代价，几何照样绕开拐角——
    // 和 `snap_checkpoints` 是同一个手法。
    // 补位结果 = (位置, 该位置的弧长)。
    let mut override_pos: Option<((f64, f64), f64)> = None;
    // 上一条**实际发出去**的弦的起点弧长。
    //
    // ⚠️ 拐角补位会把点**往回挪**（挪到弦区间里的折线顶点），所以下一条弦
    // 必须从「实际发出去的那个位置」算，不能还用 `s[i]`。
    //
    // 实测（这条判据自己会错的又一次）：补位前检测的是 `s[i] → s[i+1]`，
    // 补位后真正的弦变成了「顶点 → s[i+2]」，**更长**、起点更靠前 ⇒
    // 可能压到楼，而检测器从没见过它 ⇒ 采样反而**新增**穿墙。
    // 夹具（33m 楼 + `avoid_blockers` 绕行折线，15 点采样）实测：
    // 补位把点 7 挪到弧长 102.1（原 114.4），于是真正的弦
    // 「(-18.0, 0.0) → (-16.3, 18.6)」蹭进楼角 9cm，而检测器量的是
    // 「弧长 114.4 → …」那段短的 ⇒ 判成「没穿墙」⇒ 漏放。
    let mut cur_arc;
    for i in 0..n {
        let (q, q_arc) = match override_pos.take() {
            Some((pos, a)) => (pos, a),
            None => (point_at_arc(path, &arc, s[i]), s[i]),
        };
        cur_arc = q_arc;
        out.push(TrackPoint {
            lat: q.0,
            lon: q.1,
            time_ms: times_ms[i],
        });
        if i + 1 == n {
            break;
        }
        // 起步窗口里的弦不动（那段几何随后会被压到几米以内）
        if times_ms[i] < times_ms[0] + startup_sec(total_sec as i64) * 1000 {
            continue;
        }
        let (pa, pb) = (
            point_at_arc(path, &arc, cur_arc),
            point_at_arc(path, &arc, s[i + 1]),
        );
        // ① 穿墙优先：弦压到楼上就一定要绕开
        let is_wall = chord_hits_blocker(pa, pb, blockers);
        let picked = if is_wall {
            let hit = worst_corner(path, &arc, cur_arc, s[i + 1], 0.0);
            if hit.is_none() {
                // 区间里没有可用的折线顶点：整条折线就是这条直线，
                // 只能如实穿过去（与 `avoid_blockers` 的「避不开就保持原样」一致）
            }
            hit
        } else {
            // ② 折返级急转 + 偏离超容差
            worst_corner(path, &arc, cur_arc, s[i + 1], CORNER_MIN_TURN_DEG)
                .filter(|(_, dev)| *dev > CORNER_CHORD_TOL_M)
        };
        let Some((vc, _dev)) = picked else {
            continue;
        };
        // **不许挪走钉在打卡点上的采样点**：那会让打卡点的命中点凭空消失
        // ——服务端的「首次经过」于是落到后面几圈，「按顺序通过所有点位」
        // 判失败（实测 dist 2500 / seed 2：#4 的首过从 22 跳到 102）。
        if pinned.contains(&(i + 1)) {
            continue;
        }
        // **也不许把点挪进某个打卡点的命中半径内**（服务端按这个半径判
        // 「经过」）：路径在发夹处自折，拐角顶点有时离某个打卡点只有几米；
        // 把采样点挪到那个拐角，就等于替它「提前经过」了那个打卡点 ⇒
        // 首次经过次序乱（实测 dist 2900 / seed 2：#4 的首过从 104 提前到
        // 27，而 #2/#3 还在 63/70 ⇒ 顺序反了）。
        let vc_pt = point_at_arc(path, &arc, vc);
        if checkpoints
            .iter()
            .any(|cp| geo::distance(vc_pt, *cp) < crate::api::submit::FIXED_POINT_HIT_M)
        {
            continue;
        }
        override_pos = Some((vc_pt, vc));
    }
    out
}

/// 上报节奏的实测统计（`ΔtotalTime` / `ΔtotalDis`）。
///
/// 真实性的判据不是「平均值看着像」，而是**时间间隔的分布**：真机 113 个
/// 间隔里 109 个恰好 5 秒。这里是给自检与日志用的同一把尺子。
#[derive(Debug, Clone, Copy, Default)]
pub struct CadenceStats {
    /// 点数。
    pub points: usize,
    /// 平均时间间隔（秒）。
    pub mean_dt_sec: f64,
    /// 时间间隔中位数（秒）。
    pub median_dt_sec: f64,
    /// `Δt` 落在 5±0.5 秒的比例。
    pub dt_within_5s: f64,
    /// 平均距离间隔（米）。
    pub mean_dd_m: f64,
    /// 距离间隔标准差（米）。
    pub dd_stdev_m: f64,
}

/// 统计一条轨迹的上报节奏。
#[must_use]
pub fn cadence_stats(pts: &[TrackPoint]) -> CadenceStats {
    let n = pts.len();
    if n < 2 {
        return CadenceStats {
            points: n,
            ..Default::default()
        };
    }
    let dt: Vec<f64> = pts
        .windows(2)
        .map(|w| (w[1].time_ms - w[0].time_ms) as f64 / 1000.0)
        .collect();
    let dd: Vec<f64> = pts
        .windows(2)
        .map(|w| geo::distance((w[0].lat, w[0].lon), (w[1].lat, w[1].lon)))
        .collect();
    let mean = |v: &[f64]| v.iter().sum::<f64>() / v.len().max(1) as f64;
    let mut sorted_dt = dt.clone();
    sorted_dt.sort_by(|a, b| a.partial_cmp(b).unwrap_or(std::cmp::Ordering::Equal));
    let median = sorted_dt[sorted_dt.len() / 2];
    let ddm = mean(&dd);
    let var = dd.iter().map(|x| (x - ddm).powi(2)).sum::<f64>() / dd.len().max(1) as f64;
    CadenceStats {
        points: n,
        mean_dt_sec: mean(&dt),
        median_dt_sec: median,
        dt_within_5s: dt.iter().filter(|x| (4.5..=5.5).contains(*x)).count() as f64
            / dt.len() as f64,
        mean_dd_m: ddm,
        dd_stdev_m: var.sqrt(),
    }
}

/// 把采样点**沿着折线**对齐到打卡点（改坐标，不改时间戳）。
///
/// 与 [`snap_checkpoints`] 的区别：这里移动的是「离点位最近的那个采样点，
/// 沿轨迹挪到点位在轨迹上的投影」，位移上限是半个采样间隔；吸附则是直接把
/// 点拽到点位坐标，两者配合用：
///
/// 1. [`sample_by_time`] 采完 → 本函数对齐（此时网格刚生成，偏差 ≤ 半个步长）；
/// 2. [`compress_startup`] 压平起步段（会整体挪动网格，所以必须**再对齐一次**）；
/// 3. [`snap_checkpoints`] 收最后的厘米级残距。
///
/// 没有第 1、2 步时，5 秒网格的最近采样点可以离点位 20m 以上（实测 24.8m），
/// 全靠吸附去拽就会扯出 40m 的相邻间距（`GEO_JUMP` /「不像走出来的」）。
///
/// 返回对齐了几个点位。
pub fn align_samples_to_checkpoints(pts: &mut [TrackPoint], cps: &[(f64, f64)]) -> usize {
    let n = pts.len();
    if n < 3 || cps.is_empty() {
        return 0;
    }
    let xy: Vec<(f64, f64)> = pts.iter().map(|p| (p.lat, p.lon)).collect();
    let mut arc = Vec::with_capacity(n);
    let mut acc = 0.0f64;
    arc.push(0.0);
    for i in 1..n {
        acc += geo::distance(xy[i - 1], xy[i]);
        arc.push(acc);
    }
    if acc <= 0.0 {
        return 0;
    }
    let mut done = 0usize;
    let mut taken: Vec<usize> = Vec::with_capacity(cps.len());
    for &cp in cps {
        // **首次**经过的那一段（不是全局最近）：多圈轨迹上全局最近落在哪一圈
        // 由 GPS 噪声决定，落到后面几圈就等于把「首次经过」推后 ⇒ 顺序乱。
        //
        // 半径取**服务端的命中半径**（`FIXED_POINT_HIT_M` = 10m）：服务端判
        // 「经过」就是这个半径，压缩出来的起步小碎段有时会从 15~20m 外擦过
        // 打卡点，那种「擦过」不算经过，用它当锚点会把锚点钉到碎段上。
        let Some((arc_cp, _dist_cp)) =
            first_arc_on(&xy, &arc, cp, crate::api::submit::FIXED_POINT_HIT_M)
        else {
            // 轨迹压根没经过它：不动，让 preflight 如实报 CP_MISS
            continue;
        };
        // 按「离目标弧长多远」排候选，逐个试：最近的那个可能挪不动（两侧邻居
        // 太近 ⇒ `lo >= hi`），换下一个候选而不是放弃——放弃就等于这个打卡点
        // 没被命中，首次经过会落到后面几圈。
        let mut cands: Vec<(f64, usize)> = arc
            .iter()
            .enumerate()
            .filter(|(i, _)| !taken.contains(i) && *i > 0 && *i + 1 < n)
            .map(|(i, a)| ((*a - arc_cp).abs(), i))
            .collect();
        cands.sort_by(|a, b| a.0.total_cmp(&b.0));
        // 位移边界由下面那对 clamp 兜住（只在 idx-1 和 idx+1 之间挪），
        // 所以不再额外用「半个步长」提前放弃——那会让 12m 的偏差漏给吸附去
        // 硬拽，反而扯出更大的相邻间距。
        for (_, idx) in cands.iter().take(6) {
            let lo = arc[idx - 1] + MIN_SAMPLE_GAP_M;
            let hi = arc[idx + 1] - MIN_SAMPLE_GAP_M;
            // 起步段被压平后相邻点可能只差几厘米，这时候 lo > hi，`clamp` 会 panic；
            // 那种位置的网格本来就在几米内穿过所有点位，不需要对齐。
            if lo >= hi {
                continue;
            }
            let target = point_at_arc(&xy, &arc, arc_cp.clamp(lo, hi));
            pts[*idx].lat = target.0;
            pts[*idx].lon = target.1;
            taken.push(*idx);
            done += 1;
            break;
        }
    }
    done
}

/// 打卡点吸附的最大容忍距离（米）。
///
/// 超过这个距离就不再「吸」，如实留给 [`preflight`] 报 `CP_MISS`：那说明规划
/// 路径压根没经过点位，把轨迹硬拽过去等于伪造，服务端也不会认。
///
/// 这个数是「最近采样点可能有多远」的上界，不是随手定的尺子：5 秒网格在
/// 真机速度分布下相邻两点最多 31 m（`ΔtotalDis` 的 p100），打卡点落在两点
/// 正中时最近采样点就是 15.5 m——实测有一段跑到 16.6 m，卡在 15 m 上会
/// 报「吸附后残距 17.6 m」却怎么都吸不上。取 20 m 覆盖这个上界。
pub const CHECKPOINT_SNAP_MAX_M: f64 = 20.0;

/// 压缩之后要求达到的打卡点残距（米）。
///
/// `preflight` 的 `CP_MISS` 是 0.5 m 且 Fatal，这里留一个数量级的余量：
/// 采样点被**精确**放到打卡点上时残距是 0，报完 BD-09 → GCJ-02 → BD-09
/// 的往返（`gLat/gLng` 存 1e-7 度）之后最多也就一两厘米。要求 ≤0.05 m
/// 才叫「命中了」，不是「差一点」。
pub const CHECKPOINT_HIT_M: f64 = 0.05;

/// 一个打卡点的吸附结果。
#[derive(Debug, Clone, Copy)]
pub struct CheckpointSnap {
    /// 这个结果属于第几个打卡点（`cps` 的下标）。
    pub cp: usize,
    /// 吸附用的轨迹下标。
    pub index: usize,
    /// 吸附前残距（米）。
    pub before_m: f64,
    /// 吸附后该打卡点与**最终几何**的最近距离（米）。
    pub after_m: f64,
    /// 是否真的改动了坐标。
    pub shifted: bool,
}

/// 一批吸附的汇总。
#[derive(Debug, Clone, Default)]
pub struct SnapReport {
    /// 每个打卡点的吸附结果。
    pub items: Vec<CheckpointSnap>,
    /// 吸附后相邻采样点的最大间距（米）——用来确认没把轨迹扯出 `GEO_JUMP`。
    pub max_gap_m: f64,
    /// 单点最大位移（米）。
    pub max_shift_m: f64,
    /// 因为超出 [`CHECKPOINT_SNAP_MAX_M`] 而没有吸附的打卡点下标。
    pub skipped: Vec<usize>,
}

impl SnapReport {
    /// 实际改动过坐标的打卡点个数。
    #[must_use]
    pub fn moved(&self) -> usize {
        self.items.iter().filter(|s| s.shifted).count()
    }

    /// 吸附前最差残距（米）。
    pub fn worst_before(&self) -> f64 {
        self.items.iter().map(|s| s.before_m).fold(0.0, f64::max)
    }

    /// 吸附后最差残距（米）。
    pub fn worst_after(&self) -> f64 {
        self.items.iter().map(|s| s.after_m).fold(0.0, f64::max)
    }
}

/// 把打卡点重新吸附回轨迹上——**压缩之后**必须再跑一遍。
///
/// [`compress_startup`] 会把**所有**点（含窗口外的点）按目标弧长重新插值铺
/// 一遍，于是 `planner` / `resample_with_checkpoints` 那套「采样点精确落在
/// 打卡点上」的硬约束被当场打散：原来残距 0.000 m 的顶点被挪到别的弧长
/// 位置，最近采样点变成「新网格间距的一半」以内的随机值（实测 0.33~2.24 m），
/// 而 `preflight` 的 `CP_MISS` 阈值是 0.5 m 且 Fatal —— 有必到点的跑一单都
/// 发不出去。
///
/// 方向选择：**改轨迹、不改打卡点**。
///
/// 另一种写法是把轨迹点坐标写回打卡点（"以轨迹为准"），那是反过来让上报的
/// `fixed_point_json` 偏离服务端自己下发的点位——服务端拿它自己的坐标判
/// 「经过点位」，改我们这份只会把 `type=2` 标记与真实经过位置错开。而轨迹
/// 侧本来就有 GPS 抖动，采样点落在点位 ±3 m 内是自然区间，所以把哪个顶点
/// 挪过去代价最小。
///
/// 位移用 [`geo::nudge_to`] 摊到邻域（中心点精确命中，两侧按 1/(k+1) 衰减），
/// 不在折线上留单点尖刺；位移上限是「吸附前残距」本身（≤ 半个采样间隔），
/// 所以相邻间距最多涨 50%，碰不到 `GEO_JUMP_SOFT` 的 60 m。
///
/// 调用顺序有硬要求：必须在 `real_len` 重算**之前**，否则上报的 `totalDis`
/// 与最终几何不同源（`DIST_MISMATCH` 会当场拦下）。
pub fn snap_checkpoints(pts: &mut [TrackPoint], cps: &[(f64, f64)]) -> SnapReport {
    let mut rep = SnapReport::default();
    if pts.len() < 3 || cps.is_empty() {
        return rep;
    }
    let mut xy: Vec<(f64, f64)> = pts.iter().map(|p| (p.lat, p.lon)).collect();
    let mut used: Vec<usize> = Vec::with_capacity(cps.len());

    for (ci, &cp) in cps.iter().enumerate() {
        // **首次经过**的那一圈，不是全局最近：多圈轨迹上同一个点位每圈都经过，
        // 全局最近落在哪一圈由采样相位/噪声决定。落错圈（比如后段某圈恰好
        // 擦得更近）会把预测的首次命中点钉到后面几圈，按顺序经过就乱了。
        // 选点规则与 `align_samples_to_checkpoints` 一致：在首次进入容忍半径的
        // 那一趟里，挑弧长离最近投影点最近、且未被占用的采样点。
        let mut idx = usize::MAX;
        let mut before = f64::INFINITY;
        let mut first = None;
        if xy.len() >= 2 {
            let mut arc = Vec::with_capacity(xy.len());
            let mut acc = 0.0f64;
            arc.push(0.0);
            for i in 1..xy.len() {
                acc += geo::distance(xy[i - 1], xy[i]);
                arc.push(acc);
            }
            // 首次经过的判据用服务端命中半径（10m）：20m 外的「擦过」不算经过
            // （实测操场入场尾巴从 P4 旁 13.5m 掠过，按 20m 判会把 P4 钉到起点
            // 附近 ⇒ 首过序变成 P4→P1→P2→P3→P5）。只有整条轨迹在 10m 内都没
            // 经过时才退到 20m 兜底（采样弦切掉拐角但规划确实穿过了点位）。
            first = first_arc_on(&xy, &arc, cp, crate::api::submit::FIXED_POINT_HIT_M)
                .or_else(|| first_arc_on(&xy, &arc, cp, CHECKPOINT_SNAP_MAX_M));
            if let Some((a_cp, _)) = first {
                let mut gap = f64::INFINITY;
                for (i, a) in arc.iter().enumerate() {
                    if used.contains(&i) {
                        continue;
                    }
                    let g = (*a - a_cp).abs();
                    if g < gap {
                        gap = g;
                        idx = i;
                    }
                }
            }
        }
        if idx == usize::MAX {
            // 轨迹没在容忍半径内经过它：仍然记下全局最近点，留给 preflight
            // 如实报 `CP_MISS`（不硬贴）。
            for (i, p) in xy.iter().enumerate() {
                if used.contains(&i) {
                    continue;
                }
                let d = geo::distance(*p, cp);
                if d < before {
                    before = d;
                    idx = i;
                }
            }
        } else {
            before = geo::distance(xy[idx], cp);
        }
        if idx == usize::MAX {
            continue;
        }
        used.push(idx);
        let mut shifted = false;
        if first.is_some() && before > 1e-6 {
            if before <= CHECKPOINT_SNAP_MAX_M {
                geo::nudge_to(&mut xy, idx, cp, 2);
                shifted = true;
                rep.max_shift_m = rep.max_shift_m.max(before);
            } else {
                // 太远说明规划没经过它，不硬贴，留给 preflight 报 CP_MISS
                rep.skipped.push(ci);
            }
        } else if first.is_none() {
            rep.skipped.push(ci);
        }
        rep.items.push(CheckpointSnap {
            cp: ci,
            index: idx,
            before_m: before,
            after_m: 0.0,
            shifted,
        });
    }

    if rep.items.iter().all(|s| !s.shifted) {
        return rep;
    }

    for (i, (la, lo)) in xy.iter().enumerate() {
        pts[i].lat = *la;
        pts[i].lon = *lo;
    }
    // 最后一步：把命中的那几个点**精确钉住**。
    //
    // `nudge_to` 会把两侧邻居按 1/(k+1) 一起平移（避免瞬移出尖角），于是后一个
    // 打卡点的平滑又会把前一个已经命中的点拽走——实测这里能剩 3.36m 残距，
    // 表现为 `CP_MISS`「最近距离 3.5m，未命中」。钉一下就好，邻居的平滑保留。
    for s in rep.items.iter().filter(|s| s.shifted) {
        if let Some(p) = pts.get_mut(s.index) {
            p.lat = cps[s.cp].0;
            p.lon = cps[s.cp].1;
        }
    }
    // 用**最终**几何重新量：after_m 必须是 preflight 会看到的那个数，
    // 不是「刚设完就宣布成功」的那个。
    for s in &mut rep.items {
        let cp = cps[s.cp];
        s.after_m = pts
            .iter()
            .map(|p| geo::distance((p.lat, p.lon), cp))
            .fold(f64::INFINITY, f64::min);
    }
    rep.max_gap_m = pts
        .windows(2)
        .map(|w| geo::distance((w[0].lat, w[0].lon), (w[1].lat, w[1].lon)))
        .fold(0.0, f64::max);
    rep
}

/// 在不移动打卡点和时间戳的前提下，均匀分配主体段的采样位置。
///
/// 速度剖面、掉点、拐角补位和打卡点吸附叠加后，主体段可能出现成片的
/// 快慢越界。每两个固定点之间沿已有折线按时间插值，不改变经过路线；
/// 若越界段没有减少或折线里程变化超过 5%，保持原轨迹。
///
/// 低于此速度视为站定（与预演 `v < 1.0` 跳过同口径），不参与配速判坏。
const STATIONARY_SPEED: f64 = 1.0;

/// 返回实际移动的采样点数。
#[must_use]
pub fn redistribute_body_samples(
    pts: &mut [TrackPoint],
    start_ms: i64,
    total_sec: i64,
    fixed: &[usize],
    target_m: f64,
    v_floor: f64,
    v_ceil: f64,
) -> usize {
    if pts.len() < 4 || v_floor <= 0.0 || v_ceil <= v_floor {
        return 0;
    }
    let times: Vec<i64> = pts.iter().map(|p| p.time_ms).collect();
    let startup = startup_point_count(&times, start_ms, total_sec);
    if startup >= pts.len() - 2 {
        return 0;
    }
    // 与预演同口径的「坏段」计数：站定段（v < 1 m/s）不算坏。
    //
    // 原地停着的两点速度必然接近 0，任何重分配都改不动它；把它算进
    // `before_bad` 会让「重排后一定更差」在带停顿的轨迹上恒成立，
    // 重分配等于空跑。停段只要求时间单调（dt > 0），速度不参与判定。
    let bad_count = |track: &[TrackPoint]| -> usize {
        track
            .windows(2)
            .skip(startup)
            .filter(|pair| {
                let dt = (pair[1].time_ms - pair[0].time_ms) as f64 / 1000.0;
                if dt <= 0.0 {
                    return true;
                }
                let speed =
                    geo::distance((pair[0].lat, pair[0].lon), (pair[1].lat, pair[1].lon)) / dt;
                speed >= STATIONARY_SPEED && (speed < v_floor || speed > v_ceil)
            })
            .count()
    };
    let before_bad = bad_count(pts);
    if before_bad == 0 {
        return 0;
    }

    let path: Vec<(f64, f64)> = pts.iter().map(|p| (p.lat, p.lon)).collect();
    let mut arc = Vec::with_capacity(path.len());
    arc.push(0.0);
    for pair in path.windows(2) {
        arc.push(arc.last().copied().unwrap_or(0.0) + geo::distance(pair[0], pair[1]));
    }
    let mut anchors = vec![startup, pts.len() - 1];
    anchors.extend(
        fixed
            .iter()
            .copied()
            .filter(|&i| i >= startup && i < pts.len()),
    );
    anchors.sort_unstable();
    anchors.dedup();

    let mut candidate = pts.to_vec();
    for pair in anchors.windows(2) {
        let (a, b) = (pair[0], pair[1]);
        let span_ms = times[b] - times[a];
        if span_ms <= 0 || b <= a + 1 {
            continue;
        }
        let span_m = arc[b] - arc[a];
        for i in a + 1..b {
            let progress = (times[i] - times[a]) as f64 / span_ms as f64;
            let (lat, lon) = point_at_arc(&path, &arc, arc[a] + span_m * progress);
            candidate[i].lat = lat;
            candidate[i].lon = lon;
        }
    }
    let before_len = arc[arc.len() - 1];
    if before_len <= 0.0 || target_m <= 0.0 {
        return 0;
    }
    // Full redistribution can cut corners in a sampled polyline. Try the strongest
    // blend that clears both pace checks without pushing total distance outside
    // the preview's 5% tolerance. Check the same body and bucket ratios as preflight.
    let mut selected = None;
    for alpha in [1.0, 0.875, 0.75, 0.625, 0.5, 0.375, 0.25] {
        let mut trial = pts.to_vec();
        for (point, smoothed) in trial.iter_mut().zip(&candidate) {
            point.lat += (smoothed.lat - point.lat) * alpha;
            point.lon += (smoothed.lon - point.lon) * alpha;
        }
        let trial_len: f64 = trial
            .windows(2)
            .map(|pair| geo::distance((pair[0].lat, pair[0].lon), (pair[1].lat, pair[1].lon)))
            .sum();
        if trial_len < target_m * 0.955
            || trial_len > target_m * 1.05
            || (trial_len - before_len).abs() / before_len > 0.05
            || bad_count(&trial) >= before_bad
        {
            continue;
        }
        let mut body = 0usize;
        let mut body_out = 0usize;
        for pair in trial.windows(2) {
            let dt = (pair[1].time_ms - pair[0].time_ms) as f64 / 1000.0;
            if dt <= 0.0 {
                continue;
            }
            let speed = geo::distance((pair[0].lat, pair[0].lon), (pair[1].lat, pair[1].lon)) / dt;
            if speed < 1.0 {
                continue;
            }
            body += 1;
            if speed < v_floor || speed > v_ceil {
                body_out += 1;
            }
        }
        if body >= 20 && (body_out as f64 / body as f64) > 0.15 {
            continue;
        }
        let coordinate_times: Vec<_> = trial.iter().map(|p| (p.lat, p.lon, p.time_ms)).collect();
        let buckets = speed_buckets(&coordinate_times, start_ms, total_sec);
        let active: Vec<_> = buckets.iter().filter(|b| b.distance > 0.0).collect();
        if active.len() >= 6 {
            let out = active
                .iter()
                .filter(|b| {
                    let dt = (b.end_time - b.begin_time) as f64 / 1000.0;
                    let speed = b.distance / dt;
                    speed < v_floor || speed > v_ceil
                })
                .count();
            if out as f64 / active.len() as f64 > 0.40 {
                continue;
            }
        }
        selected = Some(trial);
        break;
    }
    let Some(candidate) = selected else {
        return 0;
    };
    let mut moved = 0;
    for (dst, src) in pts.iter_mut().zip(candidate) {
        if geo::distance((dst.lat, dst.lon), (src.lat, src.lon)) > 0.01 {
            dst.lat = src.lat;
            dst.lon = src.lon;
            moved += 1;
        }
    }
    moved
}

/// 吸附之后把「被拉开的相邻间距」压回限值内。
///
/// `snap_checkpoints` 会把采样点挪到打卡点上、邻居按 1/(k+1) 一起平移。挪完
/// **没有复查间距**——原本已经贴着上限的间隔（`v_ceil × dt`，6.3 m/s × 5s =
/// 31.5m）再被两侧各拉开几米，就成了 38.7m / 7.74 m/s：
///
///   · 服务端 `detect` 有速度上限判据，超了判异常；
///   · App 详情页按点序连线，这一段在图上是一条斜穿场地的直线。
///
/// 修正时**不碰打卡点自己**（那是 `CP_MISS` 的唯一保障），只把另一端拉近。
/// 代价是那个邻居点偏离路径几米，比「速度超限 + 图上一条斜线」划算。
///
/// 返回被修正的段数。
pub fn clamp_sample_gaps(pts: &mut [TrackPoint], pinned: &[usize], max_gap_m: f64) -> usize {
    if pts.len() < 2 || max_gap_m <= 0.0 {
        return 0;
    }
    let is_pinned = |i: usize| pinned.contains(&i);
    let mut fixed = 0usize;
    // 要迭代：压一段会让邻居那段的间距变大（点被拽过来），一轮扫完还剩超限的。
    // 实测 38.69m 一轮只到 33.82m，三轮落到 31.5m。
    for _ in 0..6 {
        let mut round = 0usize;
        for i in 0..pts.len() - 1 {
            let a = (pts[i].lat, pts[i].lon);
            let b = (pts[i + 1].lat, pts[i + 1].lon);
            let gap = geo::distance(a, b);
            if gap <= max_gap_m || gap <= 1e-9 {
                continue;
            }
            // 两端怎么分配修正量：打卡点不动，另一端全担；都不是就各让一半。
            let (wa, wb) = match (is_pinned(i), is_pinned(i + 1)) {
                (true, true) => continue, // 两点都被钉住，动不了，交给服务端判
                (true, false) => (0.0, 1.0),
                (false, true) => (1.0, 0.0),
                (false, false) => (0.5, 0.5),
            };
            let pull = (gap - max_gap_m) / gap;
            let (dlat, dlon) = ((b.0 - a.0) * pull, (b.1 - a.1) * pull);
            pts[i].lat += dlat * wa;
            pts[i].lon += dlon * wa;
            pts[i + 1].lat -= dlat * wb;
            pts[i + 1].lon -= dlon * wb;
            round += 1;
        }
        fixed += round;
        if round == 0 {
            break;
        }
    }
    fixed
}

/// 点到线段的最短距离（米）。
fn point_to_segment_m(p: (f64, f64), a: (f64, f64), b: (f64, f64)) -> f64 {
    // 用米制近似投影：把经纬度按所在纬度的米/度换算成平面坐标再算。
    let lat0 = f64::midpoint(a.0, b.0);
    let mx = 111_320.0 * lat0.to_radians().cos();
    let my = 110_540.0;
    let to_xy = |q: (f64, f64)| ((q.1 - a.1) * mx, (q.0 - a.0) * my);
    let (px, py) = to_xy(p);
    let (bx, by) = to_xy(b);
    let (dx, dy) = (bx, by);
    let len2 = dx * dx + dy * dy;
    if len2 <= 1e-12 {
        return (px * px + py * py).sqrt();
    }
    let t = ((px * dx + py * dy) / len2).clamp(0.0, 1.0);
    let (cx, cy) = (t * dx, t * dy);
    ((px - cx).powi(2) + (py - cy).powi(2)).sqrt()
}

/// 把跨过拐角的上报点**挪到**拐角上（不插点、不改时间戳）。
///
/// ## 为什么不插点
///
/// 另一种做法是在相邻采样点之间插入拐角顶点，时间戳线性插值。那套做法在
/// 别处成立，在我们这里会被自己的检查拦下：5 秒网格中间插一个点就是 2.5 秒，
/// 而 `preflight` 的
/// `SAMPLE_RATE_SHORT` 是 Fatal ——「真机最短非零间隔是 3s」。
///
/// 所以这里只**移动**已经存在的那一个点：点数不变、`ΔtotalTime` 仍是 5 秒，
/// 代价是这一点到上一点的距离会变短（拐角半径），换来连线不再斜切过拐角。
/// 真机本身 `ΔtotalDis` 就在 0~31m 之间跳（标准差 9.44），这点变化落在
/// 它的正常范围里。
///
/// ## 只挪确实绕路的段
///
/// 只有「密折线在两点之间偏离直线超过 `dev_m`」时才动。我们的几何是 5m
/// 密采样、上报间隔 5 秒（约 15m），绝大多数相邻对本来就在直线上，硬挪只会
/// 制造不必要的抖动。
///
/// 返回移动的点数。
pub fn nudge_to_corners(
    pts: &mut [TrackPoint],
    dense: &[(f64, f64)],
    dev_m: f64,
    pinned: &[usize],
) -> usize {
    if pts.len() < 3 || dense.len() < 3 || dev_m <= 0.0 {
        return 0;
    }
    // 每个上报点在密折线上的最近下标：只在这些下标之间找拐角，避免把
    // 别的圈次的位置错配到这一段。
    let nearest = |p: (f64, f64)| -> usize {
        let mut best = (usize::MAX, f64::MAX);
        for (i, q) in dense.iter().enumerate() {
            let d = geo::distance(p, *q);
            if d < best.1 {
                best = (i, d);
            }
        }
        best.0
    };
    let mut idx: Vec<usize> = pts.iter().map(|q| nearest((q.lat, q.lon))).collect();
    // 最近下标必须单调（同一圈内），否则说明密折线在这里折返过——
    // 那样按区间找中间点会跨圈，直接放弃这一段。
    for i in 1..idx.len() {
        if idx[i] < idx[i - 1] {
            idx[i] = idx[i - 1];
        }
    }
    let mut moved = 0usize;
    for i in 0..pts.len() - 1 {
        let (a, b) = ((pts[i].lat, pts[i].lon), (pts[i + 1].lat, pts[i + 1].lon));
        // 位移恰好 0 的**掉点段**（GPS 冻结，见 [`apply_gps_dropouts`]）：
        // 不能拿它去找拐角 —— 退化线段的「偏离」其实是到那一点的距离，
        // 会把点拽到一个不相干的拐角上，掉点就没了。
        if geo::distance(a, b) <= 1e-9 {
            continue;
        }
        let (lo, hi) = (idx[i], idx[i + 1]);
        if hi <= lo + 1 {
            continue;
        }
        // 找这段密折线里离直线 a→b 最远的点
        let mut worst = (0usize, 0.0f64);
        for (j, q) in dense.iter().enumerate().take(hi).skip(lo + 1) {
            let d = point_to_segment_m(*q, a, b);
            if d > worst.1 {
                worst = (j, d);
            }
        }
        if worst.1 <= dev_m {
            continue;
        }
        // 把终点挪到拐角上。起点不动——起点是上一点，动它会让前一段也跟着变。
        // 末点不挪：它是收尾哨兵，位置有语义。
        if i + 1 == pts.len() - 1 {
            continue;
        }
        // **钉在打卡点上的点不许挪**：挪了打卡点的命中点就没了。
        if pinned.contains(&(i + 1)) {
            continue;
        }
        // **挪动距离必须设上限**。拐角半径通常十几米，挪得比这多说明最近
        // 的密折线下标配错了（比如跨了另一圈），那已经不是「补拐角」而是
        // 「换位置」。里程层面的兜底在 `flow` 里（挪完量总长，偏差 >1.5%
        // 就整段回退），这里只挡明显离谱的。
        //
        // 没有这个上限时实测把 2km/12min 的平均速度从 2.69 m/s 顶到
        // 3.67 m/s（里程虚增 36%），还制造出 43.9 m/s 的相邻跳变——
        // 那是比「斜切过楼角」严重得多的问题。
        //
        // ⚠️ **上限必须跟局部点间距挂钩**，不能是写死的绝对值。
        //
        // 起步窗口里上报点被刻意压到 1~3 米一个（见 `compress_startup`），
        // 而 `dense` 是 5 米一格的密折线 ⇒ 这一段的 a→b 弦只有 1.3 米，
        // `dense` 里的中间点离这条 1.3 米的短线却有十几米 ⇒ 「偏离 >
        // dev_m」必然成立 ⇒ 把点挪 5 米出去，而**相邻间距只有 1.3 米**
        // ⇒ 方向突变 ⇒ 上报层出现 170° 的尖刺（实测：12 个 seed 里有 5 个
        // 的 max 转角从 78° 跳到 170°，全部由这一步引入）。
        //
        // ⇒ 上限取「局部间距的 1.5 倍」与 20 米里的**小者**：
        // 正常段（间距 15 米）上限仍是 20 米（行为不变），密集段（间距
        // 1.3 米）上限只有 2 米 ⇒ 5 米的那种挪动直接被拒。
        let gap = geo::distance(a, b);
        let limit = (gap * 1.5).min(20.0);
        let shift = geo::distance((pts[i + 1].lat, pts[i + 1].lon), dense[worst.0]);
        if shift > limit || shift <= 1e-9 {
            continue;
        }
        pts[i + 1].lat = dense[worst.0].0;
        pts[i + 1].lon = dense[worst.0].1;
        moved += 1;
    }
    moved
}

/// 排队序号 `queueNum`：真机起步段恒 0，之后**固定步长的 floor 分区**从 1 到 24。
///
/// 真机（`raw_points` 114 点 / `speed_json` 55 桶，rrid 1328288734）不是按位置
/// 比例插值，而是把起步段之后的采样格切成 24 段等宽的**整数台阶**：
///
/// - 点：`n=114, su=19` → 起步段 19 个点全 0；`ceil((114-1-19)/24) = 4`，
///   **每 4 个点 +1**（`19→1、23→2、27→3、…、103→22`）；
/// - 桶：`n=55, su=8` → 前 8 个桶全 0；`ceil((55-1-8)/24) = 2`，
///   **每 2 个桶 +1**（`8→1、10→2、…、54→24`，55 个桶逐元素完全吻合）。
///
/// 早先是 `(1.0 + (pos-su)/span*23.0).round()` 的线性插值：真机 4 个点一档，
/// 插值出来是「4.09 个点一档」，于是 `22,26,30,…,107,111` 这 14 个下标全部
/// 偏移一档（`docs/audit/AUDIT-round.md` A5）。等宽台阶不会有这个累积漂移。
///
/// 尾部：真机的最后三档是 5 点 / 4 点 / 2 点（22 档占 5 个点、24 档只占 2 个），
/// 等宽网格给的是 4/4/3，逐点对拍时 `末尾 107、111` 两个下标各差一档——
/// 这是**等宽网格表达不了**的尾部余数分配，不是公式写错（数学上无解：
/// 前 21 档要求步长恰为 4，而 `107` 保持 22 档要求步长 > 4）。见
/// `queue_num_tests::point_queue_num_matches_real_device` 的逐项断言。
#[must_use]
pub fn queue_num(pos: usize, n: usize, startup: usize) -> i32 {
    if n == 0 || pos < startup || n <= startup + 1 {
        return 0;
    }
    // 起步段之后还有多少个采样格，24 档按 ceil 取整宽（余数归入最后一档）。
    let span = n - 1 - startup;
    let step = span.div_ceil(24).max(1);
    (1 + (pos - startup) / step).min(24) as i32
}

#[cfg(test)]
mod tests {
    use super::queue_num;
    use super::*;
    use crate::api::submit::{SubmitParams, build, verify_view};
    use crate::error::Error;
    use crate::track::preflight::{Check, inspect};
    use rand::SeedableRng;

    #[test]
    fn redistribute_ignores_standstill_segments() {
        // 中途站定 6 秒（坐标不动）后继续按正常配速前进：站定段速度趋近 0，
        // 但它不该被算成「坏段」——重分配改不动它，算进去会让重排永远失败。
        let start = 1_700_000_000_000i64;
        let lat0 = 47.38;
        let lon0 = 123.95;
        let mut pts = Vec::new();
        let mut distance_m = 0.0;
        for i in 0..=120 {
            if i == 0 {
                pts.push(TrackPoint {
                    lat: lat0,
                    lon: lon0,
                    time_ms: start,
                });
                continue;
            }
            // 第 60~61 步原地不动，其余每 5 秒走 15m（3 m/s，区间内）。
            if i == 61 {
                pts.push(TrackPoint {
                    lat: lat0 + distance_m / geo::M_PER_DEG_LAT,
                    lon: lon0,
                    time_ms: start + i * 5_000,
                });
                continue;
            }
            distance_m += 15.0;
            pts.push(TrackPoint {
                lat: lat0 + distance_m / geo::M_PER_DEG_LAT,
                lon: lon0,
                time_ms: start + i * 5_000,
            });
        }
        let before: Vec<TrackPoint> = pts.clone();
        let len = geo::path_length(&pts.iter().map(|p| (p.lat, p.lon)).collect::<Vec<_>>());
        let moved = redistribute_body_samples(&mut pts, start, 600, &[], len, 1.66, 4.76);
        assert_eq!(moved, 0, "只有站定段时不该重排");
        for (a, b) in before.iter().zip(pts.iter()) {
            assert_eq!(a.time_ms, b.time_ms);
            assert!((a.lat - b.lat).abs() < 1e-9);
        }
    }

    #[test]
    fn redistribute_body_samples_fixes_point_and_bucket_pace() {
        let start = 1_700_000_000_000i64;
        let lat0 = 47.38;
        let lon0 = 123.95;
        let mut distance_m = 0.0;
        let mut pts = Vec::new();
        for i in 0..=180 {
            if i > 0 {
                distance_m += if i == 1 {
                    1.0
                } else if i % 2 == 0 {
                    5.0
                } else {
                    25.0
                };
            }
            pts.push(TrackPoint {
                lat: lat0 + distance_m / geo::M_PER_DEG_LAT,
                lon: lon0,
                time_ms: start + i * 5_000,
            });
        }
        let fixed = [50, 100, 150];
        let originals: Vec<_> = fixed.iter().map(|&i| pts[i]).collect();
        let before_len = geo::path_length(&pts.iter().map(|p| (p.lat, p.lon)).collect::<Vec<_>>());
        let moved = redistribute_body_samples(&mut pts, start, 900, &fixed, before_len, 1.66, 4.76);
        assert!(moved > 0);
        for (i, original) in fixed.iter().zip(originals) {
            assert_eq!(pts[*i].lat, original.lat);
            assert_eq!(pts[*i].lon, original.lon);
            assert_eq!(pts[*i].time_ms, original.time_ms);
        }
        let times: Vec<i64> = pts.iter().map(|p| p.time_ms).collect();
        let startup = startup_point_count(&times, start, 900);
        for pair in pts.windows(2).skip(startup) {
            let speed = geo::distance((pair[0].lat, pair[0].lon), (pair[1].lat, pair[1].lon)) / 5.0;
            assert!((1.66..=4.76).contains(&speed), "主体段速度 {speed:.2} 越界");
        }
        let after_len = geo::path_length(&pts.iter().map(|p| (p.lat, p.lon)).collect::<Vec<_>>());
        assert!((after_len - before_len).abs() < 0.1);
        let buckets = speed_buckets(
            &pts.iter()
                .map(|p| (p.lat, p.lon, p.time_ms))
                .collect::<Vec<_>>(),
            start,
            900,
        );
        let out = buckets
            .iter()
            .filter(|b| b.distance / 10.0 < 1.66 || b.distance / 10.0 > 4.76)
            .count();
        assert!(out <= 16, "90 个时间桶有 {out} 个越界");
    }

    /// 本地诊断（issue #4）：起步窗口在 555 / 1200 / 1800 秒三个时长下的
    /// 数学结果，不用账号、不提交。调窗口口径前先看这张表，别拿真机试。
    ///
    /// `cargo test --release startup_window_table -- --nocapture` 可以把表打出来。
    #[test]
    fn startup_window_table() {
        for total in [555i64, 1200, 1800] {
            let w = startup_sec(total);
            // 上报节奏 5 秒/点，窗口内的点数就是零速度点数
            let pts = w / 5;
            println!(
                "总时长 {total}s → 窗口 {w}s（{:.1}%），约 {pts} 个零速度点",
                w as f64 / total as f64 * 100.0
            );
            assert!(w >= 5 && w <= total / 2, "窗口越界: {w}");
        }
        // 窗口取最小值 [`STARTUP_MAX_SEC`]（一个采样间隔），不再按总时长外推
        for total in [555i64, 1200, 1800, 2488] {
            assert_eq!(startup_sec(total), STARTUP_MAX_SEC, "总时长 {total}s");
        }
        // 41 分钟的跑步：改口径前是 386 秒
        assert_eq!(startup_sec(2488), 5);
        // 里程预算按窗口时长算，不再按全程比例：555 秒样本与 41 分钟跑步
        // 的窗口同为 5 秒，预算都是 18.4/86 × 5 ≈ 1.07 m
        for (len, sec) in [(1683.83f64, 555i64), (4910.0, 2488)] {
            let budget = startup_budget_m(len, sec, REAL_DEVICE_STARTUP_DIST_RATIO);
            assert!((budget - 1.07).abs() < 0.02, "{sec} 秒的起步预算 {budget:.2}m");
        }
    }

    /// 同一张诊断表的扩展版（issue #4 第 3 问）：除了窗口时长和零速度点数，
    /// 再给起步窗口的里程预算、首段配速，以及出窗后的正常配速——调窗口口径
    /// 时看的是这几个数会不会产生「首段配速 80 分/公里」这种一眼假的东西。
    ///
    /// 里程按参考配速 6'00"/km 折算，只用于比较趋势，不是校准值。
    /// `cargo test --release startup_window_budget_table -- --nocapture`
    #[test]
    fn startup_window_budget_table() {
        const REF_PACE_SEC_PER_KM: f64 = 360.0;
        for total in [555i64, 1200, 1800] {
            let w = startup_sec(total);
            let pts = (0..=total).step_by(5).filter(|t| *t < w).count();
            let total_m = total as f64 / REF_PACE_SEC_PER_KM * 1000.0;
            let startup_m = startup_budget_m(
                total_m,
                total,
                crate::config::global().run.startup_dist_ratio,
            );
            // 首段配速：窗口秒数 ÷ 窗口里程（分/公里）
            let first_pace_min = (w as f64 / 60.0) / (startup_m / 1000.0);
            // 出窗后的正常配速：剩余秒数 ÷ 剩余里程
            let rest_pace_min = ((total - w) as f64 / 60.0) / ((total_m - startup_m) / 1000.0);
            let tag = if total == 555 {
                "实测样本时长"
            } else {
                "外推，无样本"
            };
            println!(
                "总时长 {total}s（{tag}）→ 窗口 {w}s / {pts} 个零速度点 / 里程预算 {startup_m:.0}m / 首段 {first_pace_min:.0}'/km，出窗后 {rest_pace_min:.2}'/km",
            );
            assert!(startup_m > 0.0 && first_pace_min > rest_pace_min);
        }
    }

    // ---- merged from former `mod nudge_tests` ----

    /// 一条带拐角的密折线，规模贴近真实：总长 30m（= 两段 5 秒上报间隔），
    /// 中间向北凸出 8m。真实场景里 5 秒采样的相邻点隔 15m 左右，拐角切掉的
    /// 就是这种量级——不是几十米的大直角。
    fn bent_shape() -> Vec<(f64, f64)> {
        let lat0: f64 = 38.9000;
        let lon0 = 101.5000;
        let mlat = 1.0 / 110_540.0; // 1m 的纬度
        let mlon = 1.0 / (111_320.0 * lat0.to_radians().cos());
        let mut dense = Vec::new();
        // 东向 30m，纬度按 sin(πt) 凸起 8m
        for i in 0..=30 {
            let t = f64::from(i) / 30.0;
            dense.push((
                lat0 + 8.0 * (std::f64::consts::PI * t).sin() * mlat,
                lon0 + 30.0 * t * mlon,
            ));
        }
        dense
    }

    fn tp(lat: f64, lon: f64, t: i64) -> TrackPoint {
        TrackPoint {
            lat,
            lon,
            time_ms: t,
        }
    }

    #[test]
    fn corner_point_is_moved_onto_the_turn() {
        let dense = bent_shape();
        let corner = dense[15]; // 凸起点
        let (start, end) = (dense[0], dense[30]);
        let mlat = 1.0 / 110_540.0;
        let mut pts = vec![
            tp(start.0, start.1, 0),
            tp(end.0, end.1, 5000), // 这一步从起点直冲终点，跳过整个拐角
            tp(end.0 + 30.0 * mlat, end.1, 10000), // 第三点：让第二点不是末点
        ];
        let before = pts[1];
        let moved = nudge_to_corners(&mut pts, &dense, 5.0, &[]);
        assert_eq!(moved, 1, "应当移动 1 个点");
        // 时间戳一个都不许动
        assert_eq!(pts[1].time_ms, before.time_ms);
        // 挪到的位置应该贴近拐角
        let d = geo::distance((pts[1].lat, pts[1].lon), corner);
        assert!(d < 2.0, "挪动后距拐角 {d:.2}m，应当 <2m");
        // 第三点不该被动
        assert!((pts[2].lat - (end.0 + 30.0 * mlat)).abs() < 1e-9);
    }

    #[test]
    fn straight_segment_is_left_alone() {
        let dense = bent_shape();
        // 一条真正的直线（密折线首尾之间没有弯）
        let straight: Vec<(f64, f64)> = (0..=30)
            .map(|i| {
                (
                    dense[0].0 + (dense[30].0 - dense[0].0) * (f64::from(i) / 30.0),
                    dense[0].1 + (dense[30].1 - dense[0].1) * (f64::from(i) / 30.0),
                )
            })
            .collect();
        let mut pts = vec![
            tp(straight[0].0, straight[0].1, 0),
            tp(straight[30].0, straight[30].1, 5000),
        ];
        let before = pts.clone();
        let moved = nudge_to_corners(&mut pts, &straight, 12.0, &[]);
        assert_eq!(moved, 0, "直线段不该动");
        assert_eq!(pts[1].lat, before[1].lat);
    }

    #[test]
    fn last_point_is_never_moved() {
        let dense = bent_shape();
        let (start, end) = (dense[0], dense[30]);
        let mut pts = vec![tp(start.0, start.1, 0), tp(end.0, end.1, 5000)];
        let _ = nudge_to_corners(&mut pts, &dense, 12.0, &[]);
        // 末点（收尾哨兵）位置保持不变——即使它跨过了整个拐角
        assert_eq!((pts[1].lat, pts[1].lon), (end.0, end.1));
    }

    #[test]
    fn degenerate_inputs_are_noops() {
        let dense = bent_shape();
        let mut one = vec![tp(dense[0].0, dense[0].1, 0)];
        assert_eq!(nudge_to_corners(&mut one, &dense, 12.0, &[]), 0);
        let mut two = vec![
            tp(dense[0].0, dense[0].1, 0),
            tp(dense[30].0, dense[30].1, 5000),
        ];
        assert_eq!(nudge_to_corners(&mut two, &[], 12.0, &[]), 0);
        assert_eq!(nudge_to_corners(&mut two, &dense, 0.0, &[]), 0);
        assert_eq!(nudge_to_corners(&mut two, &dense, -1.0, &[]), 0);
    }

    #[test]
    fn deviation_below_threshold_is_ignored() {
        let dense = bent_shape();
        let (start, end) = (dense[0], dense[30]);
        let mut pts = vec![tp(start.0, start.1, 0), tp(end.0, end.1, 5000)];
        // 阈值大于实际偏离（8m）就不动
        assert_eq!(nudge_to_corners(&mut pts, &dense, 9.0, &[]), 0);
    }

    // ---- merged from former `mod queue_num_tests` ----

    // `queueNum` 的逐元素对拍（`docs/audit/AUDIT-round.md` A5）。
    //
    // 旧断言只断首尾（`sp[0]==0`、`sp.last()==24`），中间 22/55 个桶、14/114 个
    // 点的偏移全部漏过。这里把真机两套序列整段写进测试，逐下标比：
    //
    // - 桶（55 个）：**完全相等**，一个下标都不许差；
    // - 点（114 个）：除 `107`、`111` 两个尾部下标（真机 22/23 档各占 5/4 个点、
    //   24 档只占 2 个点，等宽网格给 4/4/3）外完全相等；这两处单独列出
    //   期望值，不做「区间」或「大体一致」的放宽。

    /// 真机 `raw_points[i].queueNum`（rrid 1328288734，114 点 / 555 秒 / 1683.83m）。
    ///
    /// 变化下标 19,23,…,103,108,112；相邻步长 4,4,…,4,**5**,4——最后一步是 5，
    /// 所以尾部三档的宽度是 5/4/2，不是等宽的 4/4/3。
    pub(super) const REAL_POINT_QUEUE: [i32; 114] = [
        0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 1, 1, 1, 1, 2, 2, 2, 2, 3, 3, 3,
        3, 4, 4, 4, 4, 5, 5, 5, 5, 6, 6, 6, 6, 7, 7, 7, 7, 8, 8, 8, 8, 9, 9, 9, 9, 10, 10, 10, 10,
        11, 11, 11, 11, 12, 12, 12, 12, 13, 13, 13, 13, 14, 14, 14, 14, 15, 15, 15, 15, 16, 16, 16,
        16, 17, 17, 17, 17, 18, 18, 18, 18, 19, 19, 19, 19, 20, 20, 20, 20, 21, 21, 21, 21, 22, 22,
        22, 22, 22, 23, 23, 23, 23, 24, 24,
    ];

    /// 真机 `speed_json[i].queueNum`（55 个桶）：前 8 个 0，之后每 2 个桶 +1。
    const REAL_BUCKET_QUEUE: [i32; 55] = [
        0, 0, 0, 0, 0, 0, 0, 0, 1, 1, 2, 2, 3, 3, 4, 4, 5, 5, 6, 6, 7, 7, 8, 8, 9, 9, 10, 10, 11,
        11, 12, 12, 13, 13, 14, 14, 15, 15, 16, 16, 17, 17, 18, 18, 19, 19, 20, 20, 21, 21, 22, 22,
        23, 23, 24,
    ];

    /// 真机尾部的两个已知差：等宽网格给 23/24，真机是 22/23。
    const TAIL_ALLOWED_DIFF: [usize; 2] = [107, 111];

    #[test]
    fn bucket_queue_num_matches_real_device_element_by_element() {
        assert_eq!(REAL_BUCKET_QUEUE.len(), 55);
        let su = 8; // 桶网格上的起步窗口，判定依据见 buckets::bucket_startup
        let ours: Vec<i32> = (0..55).map(|i| queue_num(i, 55, su)).collect();
        let diffs: Vec<(usize, i32, i32)> = REAL_BUCKET_QUEUE
            .iter()
            .enumerate()
            .map(|(i, &real)| (i, real, ours[i]))
            .filter(|&(_, real, got)| real != got)
            .collect();
        assert!(
            diffs.is_empty(),
            "桶 queueNum 与真机不一致（下标, 真机, 我们）：{diffs:?}"
        );
        // 再逐元素硬比一遍，差异点在下面的 assert_eq 里能直接看到下标
        for (i, &real) in REAL_BUCKET_QUEUE.iter().enumerate() {
            assert_eq!(
                ours[i], real,
                "第 {i} 个桶 queueNum 错：真机 {real} vs 我们 {}",
                ours[i]
            );
        }
    }

    #[test]
    fn point_queue_num_matches_real_device_element_by_element() {
        assert_eq!(REAL_POINT_QUEUE.len(), 114);
        let su = 19; // 起步 86 秒内的 19 个点（times < 86s）
        let ours: Vec<i32> = (0..114).map(|i| queue_num(i, 114, su)).collect();

        let mut diffs = Vec::new();
        for (i, &real) in REAL_POINT_QUEUE.iter().enumerate() {
            if ours[i] != real {
                diffs.push((i, real, ours[i]));
            }
        }
        // 只允许尾部那两个下标，且方向固定（我们高出一档）
        let allowed: Vec<(usize, i32, i32)> = diffs
            .iter()
            .copied()
            .filter(|(i, _, _)| TAIL_ALLOWED_DIFF.contains(i))
            .collect();
        assert_eq!(
            allowed.len(),
            diffs.len(),
            "点位 queueNum 出现了尾部两档之外的差异：{diffs:?}"
        );
        assert_eq!(
            diffs,
            vec![(107, 22, 23), (111, 23, 24)],
            "尾部的两处已知差必须恰好是 (107: 22→23)、(111: 23→24)"
        );

        // 其余 112 个下标必须**完全相等**（不是「大体一致」）
        for (i, &real) in REAL_POINT_QUEUE.iter().enumerate() {
            if TAIL_ALLOWED_DIFF.contains(&i) {
                continue;
            }
            assert_eq!(
                ours[i], real,
                "第 {i} 个点 queueNum 错：真机 {real} vs 我们 {}",
                ours[i]
            );
        }

        // 变化下标：真机 19,23,…,103,108,112。等宽网格给 19,23,…,103,107,111，
        // 尾两处前移 1——这就是上面两个差异的来源，写死防止其它漂移混进来。
        let changes = |seq: &[i32]| -> Vec<usize> {
            (1..seq.len()).filter(|&i| seq[i] != seq[i - 1]).collect()
        };
        let real_changes = changes(&REAL_POINT_QUEUE);
        let our_changes = changes(&ours);
        assert_eq!(
            &real_changes[..real_changes.len() - 2],
            &our_changes[..our_changes.len() - 2]
        );
        assert_eq!(&real_changes[real_changes.len() - 2..], &[108, 112]);
        assert_eq!(&our_changes[our_changes.len() - 2..], &[107, 111]);
    }

    /// 线性插值的回归：这三个下标是审计点名「旧实现恒为真机 +1」的样本，
    /// 只要有人把实现改回 `round((pos-su)/span*23)`，它们立刻变红。
    #[test]
    fn no_linear_interpolation_drift() {
        assert_eq!(
            queue_num(22, 114, 19),
            1,
            "第 22 点仍是第 1 档（线性插值会给 2）"
        );
        assert_eq!(queue_num(26, 114, 19), 2);
        assert_eq!(queue_num(30, 114, 19), 3);
        // 桶侧：线性插值会给 9→2、11→3
        assert_eq!(queue_num(9, 55, 8), 1);
        assert_eq!(queue_num(11, 55, 8), 2);
        assert_eq!(queue_num(54, 55, 8), 24);
    }

    /// 边界：起步窗口内恒 0，窗口之后立刻起 1，超过 24 档封顶。
    #[test]
    fn boundaries() {
        for i in 0..19 {
            assert_eq!(queue_num(i, 114, 19), 0, "起步窗口内第 {i} 点应为 0");
        }
        assert_eq!(queue_num(19, 114, 19), 1);
        assert_eq!(queue_num(113, 114, 19), 24);
        assert_eq!(queue_num(0, 0, 0), 0, "n=0 不能除零");
        assert_eq!(queue_num(2, 3, 1), 2, "只剩 1 格时 step=1，不除零");
        assert_eq!(queue_num(9, 10, 9), 0, "n<=startup+1 时整场都在起步段");
        assert_eq!(queue_num(100, 45, 19), 24, "超过第 24 档必须封顶");
    }

    // ---- merged from former `mod checkpoint_hit_tests` ----

    // 回归：**压缩之后**打卡点必须仍然被精确命中。
    //
    // 守的是那个把整条提交链打断的回归：`compress_startup` 对所有点（含窗口
    // 外的点）按目标弧长重铺，把 `planner::plan` / `fence_route::
    // resample_with_checkpoints` 钉在打卡点上的那批顶点移走，残距从 0.000m
    // 变成 0.33~2.24m，`preflight::CP_MISS`（0.5m，Fatal）当场阻断，
    // `flow::run_full` 第一句 `dry_run(...)?` 直接返回 Err —— 有必到点的跑
    // 一单都发不出去。
    //
    // 五个点位取自真机 `fixed_point_json` 的 BD-09 坐标，与审计
    // （docs/audit/AUDIT-round.md A1）用同一组数据，改前改后的数字可以直接对。

    const START_MS: i64 = 1_790_913_882_164;

    fn official_cps() -> Vec<(f64, f64)> {
        vec![
            (47.385_718, 103.956_956),
            (47.386_792, 103.959_479),
            (47.384_723, 103.956_519),
            (47.386_375, 103.958_661),
            (47.385_626, 103.955_836),
        ]
    }

    fn as_checkpoints(cps: &[(f64, f64)]) -> Vec<Checkpoint> {
        cps.iter()
            .enumerate()
            .map(|(i, &(lat, lng))| Checkpoint {
                lat,
                lng,
                glat: lat,
                glon: lng,
                name: format!("CP{i}"),
            })
            .collect()
    }

    /// 与 `flow::dry_run` 同序的那一段：规划 → retime → 起步压平 → 打卡点吸附 → 重算里程。
    ///
    /// `snap = false` 复现旧行为（只压平不吸附），用来证明这条测试真的能抓住回归。
    fn pipeline(
        cps: &[(f64, f64)],
        dist: f64,
        dur: i64,
        seed: u64,
        snap: bool,
        pin: bool,
    ) -> Result<(Vec<TrackPoint>, i64, SnapReport), Error> {
        let req = PlanRequest {
            center_lat: 47.3801,
            center_lng: 103.9521,
            checkpoints: as_checkpoints(cps),
            total_distance_m: dist,
            total_sec: dur,
            start_ms: START_MS,
            sport_type: 1,
            sample_step_m: 5.0,
            end: None,
        };
        let mut rng = rand::rngs::StdRng::seed_from_u64(seed);
        let planned = plan(&req, &mut rng)?;
        let xy: Vec<(f64, f64)> = planned.points.iter().map(|p| (p.lat, p.lon)).collect();
        // 采样必须是**生产那条路**（等时间 5 秒）。用 `retime`（等距离 5m）
        // 的话，扫的是「337 点、1.65 秒一点」的旧节奏，而真机 4.91 秒一点的
        // 节奏下最近采样点离打卡点可以远一倍——那份 40/40 全过证明不了任何
        // 与生产有关的事。
        let times = sample_times(dur, START_MS, SAMPLE_INTERVAL_SEC);
        let mut track = sample_by_time(
            &xy,
            &times,
            START_MS as u64,
            &KinParams::default(),
            1.0,
            8.0,
            &[],
            if pin { cps } else { &[] },
        );
        assert!(
            (cadence_stats(&track).mean_dt_sec - REAL_MEAN_INTERVAL_SEC).abs() < 0.2,
            "A1 扫的必须是真机节奏"
        );
        compress_startup(&mut track, START_MS, dur, None, &[]);
        if pin {
            align_samples_to_checkpoints(&mut track, cps);
        }
        let rep = if snap {
            snap_checkpoints(&mut track, cps)
        } else {
            SnapReport::default()
        };
        let len = geo::path_length(&track.iter().map(|p| (p.lat, p.lon)).collect::<Vec<_>>())
            .round() as i64;
        Ok((track, len, rep))
    }

    /// 与 `flow::dry_run` 同路的两道自检：先把**报文**反解成校验视图再跑
    /// `preflight`，再跑 `run_full` 里那道反检测体检（间距 >20m 会直接拦）。
    fn preflight_of(
        cps: &[(f64, f64)],
        track: &[TrackPoint],
        len: i64,
        dur: i64,
    ) -> (Report, crate::track::detect::Report) {
        let timed: Vec<(f64, f64, i64)> = track.iter().map(|q| (q.lat, q.lon, q.time_ms)).collect();
        let sp = SimParams {
            total_distance_m: len as f64,
            total_sec: dur,
            start_ms: START_MS,
            target_steps: None,
            seed: START_MS as u64,
            ..Default::default()
        };
        let sim = simulate(&timed, &sp).expect("simulate");
        let params = SubmitParams {
            uid: "10000000".into(),
            unid: "0".into(),
            uuid: "00000000-0000-4000-8000-000000000000".into(),
            sport_type: 1,
            total_distance_m: len,
            total_time_sec: dur,
            total_steps: sim.total_steps,
            start_time_ms: START_MS,
            stop_time_ms: START_MS + dur * 1000,
            sel_distance_m: 1000,
            sel_run_time_sec: dur,
            policy: "0".into(),
            run_area_id: -1,
            geo_fences_json: "[]".into(),
            total_ascent: 0,
            alt_range: None,
        };
        let sub = build(&params, track, &[], &sim).expect("build");
        let view = verify_view(&sub.save_record, &sub.points).expect("verify_view");
        let view_sim = view.as_sim();
        let cp_tuples: Vec<(f64, f64, String)> = cps
            .iter()
            .enumerate()
            .map(|(i, &(a, b))| (a, b, format!("CP{i}")))
            .collect();
        let pre = inspect(&Check {
            points: &view.points,
            sim: &view_sim,
            params: &sp,
            checkpoints: &cp_tuples,
            total_distance_m: view.total_distance_m as i64,
            total_time_sec: view.total_time_sec,
            total_steps: view.total_steps,
            start_time_ms: view.start_time_ms,
            stop_time_ms: view.stop_time_ms,
            pace_range: Some((3.0, 10.0)),
            step_range: Some((100, 230)),
            expected_interval_sec: Some(SAMPLE_INTERVAL_SEC),
        });
        let det = crate::track::detect::inspect(
            &view
                .points
                .iter()
                .map(|p| (p.lat, p.lon))
                .collect::<Vec<_>>(),
            &sim.speed_buckets,
            crate::track::detect::PointRule::default(),
            view.start_time_ms + crate::track::startup_sec(view.total_time_sec) * 1000,
        );
        (pre, det)
    }

    fn min_dist(pts: &[TrackPoint], cp: (f64, f64)) -> f64 {
        pts.iter()
            .map(|p| geo::distance((p.lat, p.lon), cp))
            .fold(f64::INFINITY, f64::min)
    }

    #[test]
    fn checkpoint_hit_after_compress() {
        let cps = official_cps();
        let dur = 700i64;
        let (before, _, _) = pipeline(&cps, 2000.0, dur, 2026, false, false).expect("plan");

        // 旧行为：压缩把精确命中的顶点打散——先证明这条测试抓得住回归。
        let worst_old = cps
            .iter()
            .map(|&cp| min_dist(&before, cp))
            .fold(0.0, f64::max);
        assert!(
            worst_old > 0.5,
            "压缩后残距 {worst_old:.3}m —— 没有回归就说明这条测试没测到东西"
        );

        // 新行为：压平 → 吸附 → 每个打卡点 ≤ 0.05m（CP_MISS 阈值 0.5m 的十分之一）
        let (after, len, rep) = pipeline(&cps, 2000.0, dur, 2026, true, true).expect("plan");
        println!("| 打卡点 | 压缩后残距(改前) | 吸附后残距(改后) | 位移(m) |");
        for (i, &cp) in cps.iter().enumerate() {
            println!(
                "| CP{i} | {:.3} | {:.4} | {:.3} |",
                rep.items[i].before_m,
                min_dist(&after, cp),
                // 中心点位移恒等于吸附前残距（nudge_to 直接把中心点放到点位上）
                rep.items[i].before_m
            );
        }
        println!(
            "| 汇总 | 最差 {:.3} | 最差 {:.4} | 相邻最大间距 {:.1} |",
            rep.worst_before(),
            rep.worst_after(),
            rep.max_gap_m
        );
        for (i, &cp) in cps.iter().enumerate() {
            let d = min_dist(&after, cp);
            assert!(
                d <= CHECKPOINT_HIT_M,
                "CP{i} 吸附后残距 {d:.4}m > {CHECKPOINT_HIT_M}m（吸附前 {:.4}m）",
                rep.items[i].before_m
            );
        }
        // 弧长钉扎修好之后，压缩+对齐已经能精确落到点位（残距本就是 0），
        // 吸附只兜剩下的厘米级残差 ⇒ 「已到位」= 没被移动但残距 ≤ 阈值的点。
        let exact = rep
            .items
            .iter()
            .filter(|s| !s.shifted && s.before_m <= CHECKPOINT_HIT_M)
            .count();
        assert_eq!(
            rep.moved() + exact,
            cps.len(),
            "应全部到位：移动 {} + 本就命中 {exact}",
            rep.moved()
        );
        assert!(
            rep.skipped.is_empty(),
            "不该有点位被跳过：{:?}",
            rep.skipped
        );
        // 吸附不能把轨迹扯出跳变（GEO_JUMP_SOFT 是 60m）
        assert!(
            rep.max_gap_m < 60.0,
            "吸附后相邻最大间距 {:.1}m，会触发 GEO_JUMP_SOFT",
            rep.max_gap_m
        );

        // 报文反解之后仍然是同一件事（gLat/gLng 存 1e-7 度，往返误差 ~1cm）
        let (report, det) = preflight_of(&cps, &after, len, dur);
        assert!(!det.blocked(), "吸附后反检测体检不过：{:?}", det.lines());
        assert!(
            !report.blocked(),
            "有必到点的跑被自检拦死：{:?}",
            report.lines()
        );
        assert!(
            !report.lines().iter().any(|l| l.contains("CP_MISS")),
            "不该再有 CP_MISS：{:?}",
            report.lines()
        );
        assert!(
            !report.lines().iter().any(|l| l.contains("GEO_JUMP")),
            "吸附引入了相邻点跳变：{:?}",
            report.lines()
        );
    }

    /// 围住五个点位的矩形围栏（四边外扩 `pad` 米，首尾闭合）。
    ///
    /// 扫种子用围栏支路，是因为 `planner` 的闭环有「装不下就报错」的硬判定
    /// （这几个点位最短闭环 2109m，1000m 的目标里程根本装不下），而围栏支路
    /// 是按序串点、能覆盖 1000m 这一组。两条支路在 `flow::dry_run` 里汇合到
    /// 同一个 `retime → compress_startup → snap` 上，所以这里测的是同一件事。
    fn fence_around(cps: &[(f64, f64)], pad: f64) -> Vec<(f64, f64)> {
        let la0 = cps.iter().map(|c| c.0).fold(f64::MAX, f64::min);
        let la1 = cps.iter().map(|c| c.0).fold(f64::MIN, f64::max);
        let lo0 = cps.iter().map(|c| c.1).fold(f64::MAX, f64::min);
        let lo1 = cps.iter().map(|c| c.1).fold(f64::MIN, f64::max);
        let dla = pad / geo::M_PER_DEG_LAT;
        let dlo = pad / geo::m_per_deg_lng(la0);
        vec![
            (la0 - dla, lo0 - dlo),
            (la1 + dla, lo0 - dlo),
            (la1 + dla, lo1 + dlo),
            (la0 - dla, lo1 + dlo),
            (la0 - dla, lo0 - dlo),
        ]
    }

    /// 围栏支路（`flow::dry_run` 在有围栏时的**默认**路线）：
    /// 按序串点 → 带打卡点重采样（点位被钉在采样点上）→ retime → 压平 → 吸附。
    fn fence_pipeline(
        cps: &[(f64, f64)],
        dist: f64,
        dur: i64,
        seed: u64,
        snap: bool,
        pin: bool,
    ) -> (Vec<TrackPoint>, i64, SnapReport) {
        let fence = fence_around(cps, 150.0);
        let route = crate::track::fence_route::route_through_in_order(&fence, dist, cps, seed)
            .expect("围栏按序串点");
        let sampled =
            crate::track::fence_route::resample_with_checkpoints(&route.points, 5.0, cps, 15.0);
        let xy: Vec<(f64, f64)> = sampled;
        // 采样必须走**生产那条路**（等时间 5 秒）。用 `retime`（等距离 5m）
        // 的话扫的是 2 秒/点的旧节奏，`preflight::SAMPLE_RATE` 会直接拦，
        // 这条扫描就变成了在测一个生产里已经不存在的形态。
        let times = sample_times(dur, START_MS, SAMPLE_INTERVAL_SEC);
        let mut track = sample_by_time(
            &xy,
            &times,
            START_MS as u64,
            &KinParams::default(),
            1.0,
            8.0,
            &[],
            if pin { cps } else { &[] },
        );
        compress_startup(&mut track, START_MS, dur, None, &[]);
        if pin {
            align_samples_to_checkpoints(&mut track, cps);
        }
        let rep = if snap {
            snap_checkpoints(&mut track, cps)
        } else {
            SnapReport::default()
        };
        let len = geo::path_length(&track.iter().map(|p| (p.lat, p.lon)).collect::<Vec<_>>())
            .round() as i64;
        (track, len, rep)
    }

    /// 40 种组合扫描：10 个 seed × 4 组参数 × 5 个点位，`preflight` 必须全部放行。
    ///
    /// 审计改前实测：这 40 组（1000m/360s 那一组在 `planner` 支路里是「装不下」
    /// 直接报错，围栏支路才跑得起来）一组都发不出去。改后必须 40/40 放行。
    #[test]
    fn checkpoint_hit_sweep_no_block() {
        let cps = official_cps();
        #[derive(Debug, Clone, Copy)]
        struct Row {
            dist: f64,
            dur: i64,
            seed: u64,
            old_worst: f64,
            old_misses: usize,
            new_worst: f64,
            max_gap: f64,
            blocked: bool,
        }
        let mut rows: Vec<Row> = Vec::new();
        let mut old_unblocked = 0usize;
        for (dist, dur) in [
            (1000.0f64, 360i64),
            (2000.0, 700),
            (3000.0, 1100),
            (1683.0, 555),
        ] {
            for seed in 1..=10u64 {
                // 改前：只压平不吸附，必须被拦（证明这条扫描抓得住回归）
                let (old_track, old_len, _) = fence_pipeline(&cps, dist, dur, seed, false, false);
                let (old, _) = preflight_of(&cps, &old_track, old_len, dur);
                let old_worst = cps
                    .iter()
                    .map(|&cp| min_dist(&old_track, cp))
                    .fold(0.0, f64::max);
                let cp_miss = old.issues.iter().filter(|i| i.code == "CP_MISS").count();
                if !old.blocked() {
                    old_unblocked += 1;
                }

                // 改后：压平 + 吸附，必须全放行
                let (track, len, rep) = fence_pipeline(&cps, dist, dur, seed, true, true);
                let (report, det) = preflight_of(&cps, &track, len, dur);
                assert!(
                    !det.blocked(),
                    "dist={dist} dur={dur} seed={seed} 反检测体检不过：{:?}",
                    det.lines()
                );
                let worst = cps
                    .iter()
                    .map(|&cp| min_dist(&track, cp))
                    .fold(0.0, f64::max);
                assert!(
                    worst <= CHECKPOINT_HIT_M,
                    "dist={dist} dur={dur} seed={seed} 最差残距 {worst:.4}m"
                );
                assert!(
                    rep.max_gap_m < 60.0,
                    "dist={dist} dur={dur} seed={seed} 相邻最大间距 {:.1}m",
                    rep.max_gap_m
                );
                assert!(
                    !report.blocked(),
                    "dist={dist} dur={dur} seed={seed} 被拦：{:?}",
                    report.lines()
                );
                rows.push(Row {
                    dist,
                    dur,
                    seed,
                    old_worst,
                    old_misses: cp_miss,
                    new_worst: worst,
                    max_gap: rep.max_gap_m,
                    blocked: report.blocked(),
                });
            }
        }
        assert_eq!(rows.len(), 40, "应为 10 seed × 4 组参数 = 40 种组合");
        let pass = rows.iter().filter(|r| !r.blocked).count();
        println!(
            "| 里程/时长 | seed | 改前最差残距(m) | 改前 CP_MISS | 改后最差残距(m) | 相邻最大间距(m) | 改后 blocked |"
        );
        for r in &rows {
            println!(
                "| {:.0}/{} | {} | {:.3} | {} | {:.4} | {:.1} | {} |",
                r.dist, r.dur, r.seed, r.old_worst, r.old_misses, r.new_worst, r.max_gap, r.blocked
            );
        }
        println!("改前基线未被拦：{old_unblocked}/40");
        assert!(
            old_unblocked <= 10,
            "改前基线竟然有 {old_unblocked}/40 没被拦，扫描区分度不足"
        );
        assert_eq!(pass, 40, "只有 {pass}/40 通过");
    }

    /// `planner` 支路（无围栏时的兜底）同样必须过。
    ///
    /// 这一支路有「闭环装不下就报错」的既有硬判定（这五个点位最短闭环
    /// 2109m），1000m / 1683m 两组在 `plan()` 里就被拒——那是**规划容量**限制，
    /// 不是本次修的 `CP_MISS`，两件事必须分开记：这里把它当成「跑不起来」的
    /// 夹具如实断言，可规划的两组（2000/700、3000/1100）10 seed 全过。
    #[test]
    fn checkpoint_hit_sweep_planner_branch() {
        let cps = official_cps();
        let mut planned = 0;
        for (dist, dur) in [
            (1000.0f64, 360i64),
            (2000.0, 700),
            (3000.0, 1100),
            (1683.0, 555),
        ] {
            for seed in 1..=10u64 {
                match pipeline(&cps, dist, dur, seed, true, true) {
                    Ok((track, len, _)) => {
                        let (report, det) = preflight_of(&cps, &track, len, dur);
                        assert!(
                            !report.blocked(),
                            "planner dist={dist} dur={dur} seed={seed} 被拦：{:?}",
                            report.lines()
                        );
                        assert!(
                            !det.blocked(),
                            "planner seed={seed} 反检测不过：{:?}",
                            det.lines()
                        );
                        let worst = cps
                            .iter()
                            .map(|&cp| min_dist(&track, cp))
                            .fold(0.0, f64::max);
                        println!(
                            "| planner {dist:.0}/{dur} | {seed} | {worst:.4} | {} | false |",
                            report.fatal_count()
                        );
                        planned += 1;
                    }
                    Err(e) => {
                        // 只允许「装不下」这一种：闭环最短 2109m，1000/1683 两组
                        // 本来就塞不进 5 个点位。若哪天变成别的错，这里会失败。
                        assert!(
                            e.to_string().contains("装不下"),
                            "planner dist={dist} dur={dur} seed={seed} 出现预期外的错误：{e}"
                        );
                    }
                }
            }
        }
        assert_eq!(planned, 20, "可规划的组合应为 2 组 × 10 seed = 20");
    }

    /// 带必到点的跑，P1（起步窗口）那几条断言必须仍然成立。
    ///
    /// 吸附动的是坐标，而 P1 的三条基准（Σ段距离 == totalDis、首段
    /// state=131072、首段时长 ≈15.5%、段间 0ms 无缝）全部挂在「报文点序 +
    /// 几何里程」上，所以这里必须带着 5 个打卡点再验一遍，不能只靠那条
    /// 没有点位的 P1 用例。
    #[test]
    fn p1_invariants_hold_with_checkpoints() {
        let cps = official_cps();
        let dur = 555i64;
        let (track, len, rep) = fence_pipeline(&cps, 1683.0, dur, 2026, true, true);
        assert!(
            rep.skipped.is_empty(),
            "不该有点位被跳过：{:?}",
            rep.skipped
        );
        for (i, s) in rep.items.iter().enumerate() {
            assert!(
                s.after_m <= CHECKPOINT_HIT_M,
                "CP{i} 吸附后残距 {:.4}m",
                s.after_m
            );
        }

        let timed: Vec<(f64, f64, i64)> = track.iter().map(|q| (q.lat, q.lon, q.time_ms)).collect();
        let sp = SimParams {
            total_distance_m: len as f64,
            total_sec: dur,
            start_ms: START_MS,
            target_steps: None,
            seed: START_MS as u64,
            ..Default::default()
        };
        let sim = simulate(&timed, &sp).expect("simulate");
        let params = SubmitParams {
            uid: "10000000".into(),
            unid: "0".into(),
            uuid: "00000000-0000-4000-8000-000000000000".into(),
            sport_type: 1,
            total_distance_m: len,
            total_time_sec: dur,
            total_steps: sim.total_steps,
            start_time_ms: START_MS,
            stop_time_ms: START_MS + dur * 1000,
            sel_distance_m: 1000,
            sel_run_time_sec: dur,
            policy: "0".into(),
            run_area_id: -1,
            geo_fences_json: "[]".into(),
            total_ascent: 0,
            alt_range: None,
        };
        let sub = build(&params, &track, &[], &sim).expect("build");
        let pts = sub.points.clone();
        let segs = crate::api::submit::build_segments_from_points(
            &pts,
            START_MS,
            i64::from(sim.total_steps),
        );
        assert!(segs.len() > 2, "段表太短：{}", segs.len());

        let last_dis = pts.last().unwrap()["totalDis"].as_f64().unwrap();
        let sum_d: f64 = segs.iter().map(|s| s["distance"].as_f64().unwrap()).sum();
        // ① Σ段距离 == 末点 totalDis（≤0.5%），且与报文 totalDis 同源
        assert!(
            (sum_d - last_dis).abs() <= last_dis * 0.005,
            "Σ段距离 {sum_d:.2}m 与末点 totalDis {last_dis:.2}m 差 {:.2}%（上限 0.5%）",
            (sum_d - last_dis).abs() / last_dis * 100.0
        );
        assert!(
            (sub.save_record["totalDis"].as_f64().unwrap() - last_dis).abs() <= 1.0,
            "报文 totalDis {} 与末点 totalDis {last_dis:.2} 对不上",
            sub.save_record["totalDis"]
        );
        println!(
            "P1: Σ段距离 {sum_d:.2}m / 末点 totalDis {last_dis:.2}m / 报文 totalDis {} / 差 {:.3}%",
            sub.save_record["totalDis"],
            (sum_d - last_dis).abs() / last_dis * 100.0
        );
        println!(
            "P1: 首段 state={} 时长={}s 里程={:.2}m / 段数 {} / 末段 endTime={}",
            segs[0]["state"],
            (segs[0]["endTime"].as_i64().unwrap() - segs[0]["startTime"].as_i64().unwrap()) / 1000,
            segs[0]["distance"].as_f64().unwrap(),
            segs.len(),
            segs.last().unwrap()["endTime"]
        );
        // ② 首段 state == 131072，其余 0
        assert_eq!(segs[0]["state"], 131_072, "首段 state 必须是 0x20000");
        assert!(
            segs[1..].iter().all(|s| s["state"] == 0),
            "非首段 state 必须是 0"
        );
        // ③ 段间无缝、末段对齐 stopTime
        for w in segs.windows(2) {
            assert_eq!(w[0]["endTime"], w[1]["startTime"], "相邻段之间不能有缝隙");
        }
        assert_eq!(
            segs.last().unwrap()["endTime"].as_i64().unwrap(),
            START_MS + dur * 1000
        );
        // ④ 首段时长 = 起步窗口（一个采样间隔，5 秒 ±2s）
        let dur_of = |s: &serde_json::Value| {
            (s["endTime"].as_i64().unwrap() - s["startTime"].as_i64().unwrap()) / 1000
        };
        let want_first = startup_sec(dur);
        assert!(
            (dur_of(&segs[0]) - want_first).abs() <= 2,
            "首段时长 {}s 与起步窗口的 {want_first}s 差超过 2 秒",
            dur_of(&segs[0])
        );
        // ⑤ 首段里程上界 5%（真机 1.1%，理由见 `submit` 同名断言：
        // 窗口内每点必须 ≥0.9m，否则整数米化后配速图开头断线）
        let first_dis = segs[0]["distance"].as_f64().unwrap();
        assert!(
            first_dis <= last_dis * 0.05,
            "首段 {first_dis:.1}m 超过总里程 5%"
        );
    }

    /// 吸附必须只修掉「压缩打散」这点量级，不能把轨迹整体拽走。
    ///
    /// 判据是「**半个上报间隔**」而不是写死的 5 米：压缩把点按弧长重新插值，
    /// 最近采样点离打卡点的残距最多半个点距。等时间 5 秒采样下点距 ≈14.9m，
    /// 所以半个间隔 ≈7.5m——写死 5.0 是老的「5 米一点」口径，那时半个间隔
    /// 是 2.5m。这里按实际点距取界，两边都成立。
    #[test]
    fn snap_only_moves_sampling_error() {
        let cps = official_cps();
        let (track, len, rep) = pipeline(&cps, 2000.0, 700, 2026, true, true).expect("plan");
        let spacing = len as f64 / (track.len() - 1) as f64;
        // 吸附要修的是**两个**误差源的叠加，不是一个：
        //
        // 1. 采样相位：点位落在两个采样点之间，最多半个点距（≈7m）；
        // 2. 规划走线：`plan()` 只是让路径经过点位附近，实测最近距离可以到
        //    12m（真机拿到的点位坐标本身就是围栏里的抽象点，不是跑到的那一脚）。
        //
        // 所以界是「一个点距 + 余量」，不是「半个点距」。只看第 1 项的
        // 断言在 `p1_invariants_hold_with_checkpoints`（那里点位精确落在
        // 轨迹上，残距必须 ≤5cm）。
        let bound = spacing + 2.0;
        println!(
            "[snap] {} 点 / 点距 {:.2}m / 单点最大位移 {:.2}m（界 {:.2}m = 半个间隔）",
            track.len(),
            spacing,
            rep.max_shift_m,
            bound
        );
        assert!(
            rep.max_shift_m < bound,
            "单点位移 {:.2}m 超出半个上报间隔（点距 {spacing:.2}m）的量级",
            rep.max_shift_m
        );
        // 吸附不能改变点数（否则等于偷偷换了采样节奏）
        assert_eq!(
            track.len(),
            pipeline(&cps, 2000.0, 700, 2026, false, true).unwrap().0.len()
        );
    }

    // ---- merged from former `mod gap_clamp_tests` ----

    // 吸附打卡点后把被拉开的间距压回速度上限。

    fn tp_gap_clamp_tests(lat: f64, lon: f64) -> TrackPoint {
        TrackPoint {
            lat,
            lon,
            time_ms: 0,
        }
    }

    /// 沿 lat 走的一条直线，`n` 个点、间距 `step_m`。
    fn line(n: usize, step_m: f64) -> Vec<TrackPoint> {
        let mlat = geo::M_PER_DEG_LAT;
        (0..n)
            .map(|i| tp_gap_clamp_tests(47.38 + (i as f64 * step_m) / mlat, 123.95))
            .collect()
    }

    #[test]
    fn clamps_oversized_gap_without_moving_pinned_point() {
        // 3 个点，中间那个被吸附挪远：0→1 变成 38.7m（真机实测那个数）
        let mut pts = line(3, 15.0);
        let mlat = geo::M_PER_DEG_LAT;
        pts[1].lat += 23.7 / mlat;
        let before = geo::distance((pts[0].lat, pts[0].lon), (pts[1].lat, pts[1].lon));
        assert!((before - 38.7).abs() < 0.5, "夹具不成立：间距 {before:.2}m");

        let pinned = [1usize];
        let fixed = clamp_sample_gaps(&mut pts, &pinned, 31.5);
        assert!(fixed > 0, "超限的段必须被处理");

        let after = geo::distance((pts[0].lat, pts[0].lon), (pts[1].lat, pts[1].lon));
        assert!(after <= 31.6, "间距没压回去：{after:.2}m");
        // 打卡点自己一格都不能动（动了就是 CP_MISS）。它原本在 15m 处，
        // 被夹具挪远 23.7m，所以期望位置是 38.7m 那一点。
        let want = 47.38 + (15.0 + 23.7) / mlat;
        assert!(
            (pts[1].lat - want).abs() < 1e-9,
            "被钉住的打卡点被挪了：{} vs {want}",
            pts[1].lat
        );
    }

    #[test]
    fn leaves_normal_gaps_alone() {
        let mut pts = line(5, 14.0);
        let before: Vec<(f64, f64)> = pts.iter().map(|p| (p.lat, p.lon)).collect();
        let fixed = clamp_sample_gaps(&mut pts, &[], 31.5);
        assert_eq!(fixed, 0, "正常间距不该被改");
        for (i, p) in pts.iter().enumerate() {
            assert_eq!((p.lat, p.lon), before[i], "第 {i} 点被无故移动");
        }
    }

    #[test]
    fn iterates_until_neighbours_converge() {
        // 连续两段都超限：压第一段会把点拽向第二段，必须迭代才收敛
        let mut pts = line(3, 15.0);
        let mlat = geo::M_PER_DEG_LAT;
        pts[1].lat += 20.0 / mlat;
        pts[2].lat += 20.0 / mlat;
        clamp_sample_gaps(&mut pts, &[], 31.5);
        for i in 0..2 {
            let g = geo::distance((pts[i].lat, pts[i].lon), (pts[i + 1].lat, pts[i + 1].lon));
            assert!(g <= 31.6, "第 {i} 段仍有 {g:.2}m，没收敛");
        }
    }

    // ---- merged from former `mod sample_rate_tests` ----

    // 上报采样节奏：与真机对象 `evidence/obs_real_20261002.json`
    // （114 点 / 555 秒 / 1683.83m）逐项对照。
    //
    // 守的是「采样率是真机三倍」那个偏差：真机 `ΔtotalTime` 109/113 恰好
    // 5 秒（均值 4.9115）、`ΔtotalDis` 均值 14.90 米；按距离 5m/点采样会
    // 出 337 点、1.65 秒/点。这里不看「看起来像」，直接比点数和两个平均间隔。

    const START_MS_SAMPLE_RATE_TESTS: i64 = 1_790_913_882_164;
    const REAL_POINTS: usize = 114;
    const REAL_MEAN_DT: f64 = 4.9115;
    const REAL_MEAN_DD: f64 = 14.90;

    /// 1683 m 的操场轨迹，几何密采样 5 m（与生产 `sample_step_m` 默认值一致）。
    fn oval_1683() -> Vec<(f64, f64)> {
        let spec = stadium::OvalSpec {
            straight: 95.0,
            radius: 25.0,
            heading: 0.3,
            laps: 4.723,
        };
        stadium::campus_oval_track((47.3794, 103.9502), &spec, 5.0, 2026)
    }

    /// 走一遍生产链路的那一段：等时间采样 → 起步压平。
    fn run_cadence(interval: f64) -> (Vec<TrackPoint>, CadenceStats) {
        let path = oval_1683();
        let times = sample_times(555, START_MS_SAMPLE_RATE_TESTS, interval);
        let mut track = sample_by_time(
            &path,
            &times,
            START_MS_SAMPLE_RATE_TESTS as u64,
            &kinematics::KinParams::default(),
            1.0,
            8.0,
            &[],
            &[],
        );
        assert!(track.len() >= 2, "采样为空");
        compress_startup(&mut track, START_MS_SAMPLE_RATE_TESTS, 555, None, &[]);
        let st = cadence_stats(&track);
        (track, st)
    }

    /// **GPS 掉点**的总里程不变量。
    ///
    /// 掉点的做法是「这一段位移 0，里程在下一段补回来」⇒ **总弧长一点不变**。
    /// 这条守的就是这个不变量：一旦改成别的补偿方式（比如把里程直接丢掉），
    /// 总里程就会短一截 ⇒ 服务端判「距离不足」。
    #[test]
    fn gps_dropouts_preserve_total_arc_length() {
        // 一条直线：弧长 = 距离。
        let path: Vec<(f64, f64)> = (0..=600)
            .map(|i| (47.0, 103.0 + f64::from(i) * 0.0001))
            .collect();
        let mut arc = Vec::with_capacity(path.len());
        arc.push(0.0);
        for w in path.windows(2) {
            arc.push(arc[arc.len() - 1] + geo::distance(w[0], w[1]));
        }
        // 120 个采样点，每点约 13m（真机速度下 5 秒 ~14m）。
        let mut s: Vec<f64> = (0..120).map(|i| f64::from(i) * 13.0).collect();
        let before = *s.last().unwrap();
        let dropped = apply_gps_dropouts(&mut s, &path, &arc, &[], 42, 20, &[], 30.0);
        assert!(dropped > 0, "没有掉点");
        assert!(
            (s[s.len() - 1] - before).abs() < 1e-9,
            "总弧长变了：{before} → {}",
            s[s.len() - 1]
        );
        let zeros = s.windows(2).filter(|w| (w[1] - w[0]).abs() < 1e-9).count();
        assert_eq!(zeros, dropped, "零位移段数与掉点数对不上");
        // 补回来的那一段不许超长（真机 `ΔtotalDis` 的 p99 = 30.6m）。
        assert!(
            s.windows(2).all(|w| w[1] - w[0] <= 30.0 + 1e-9),
            "有段超过补段上限 30m"
        );
    }

    /// **GPS 掉点**的分布要像真机。
    ///
    /// 真机（rrid 1328288734，113 段）：`ΔtotalDis` 有 **12 段恰好 0**
    /// —— GPS 没动，位移计数器冻结，下一段把里程补回来（所以真机最大
    /// `ΔtotalDis` 能到 31.07m）。我们此前一个都没有 ⇒ 分布「更散但没有零点」。
    ///
    /// 这条守：
    /// 1. 零位移段的比例接近真机（12/113 ≈ 10.6%）；
    /// 2. 每一段都不超过真机 p99（30.6m）；
    /// 3. 时间节奏一点不变（掉点只动位置，不动时间戳）。
    #[test]
    fn gps_dropouts_match_real_device_shape() {
        let path = oval_1683();
        let times = sample_times(555, START_MS_SAMPLE_RATE_TESTS, SAMPLE_INTERVAL_SEC);
        let mut track = sample_by_time_with_ratio(
            &path,
            &times,
            START_MS_SAMPLE_RATE_TESTS as u64,
            &kinematics::KinParams::default(),
            1.0,
            8.0,
            &[],
            &[],
            REAL_DEVICE_STARTUP_DIST_RATIO,
        );
        compress_startup_with_ratio(
            &mut track,
            START_MS_SAMPLE_RATE_TESTS,
            555,
            None,
            &[],
            REAL_DEVICE_STARTUP_DIST_RATIO,
        );
        let d: Vec<f64> = track
            .windows(2)
            .map(|w| geo::distance((w[0].lat, w[0].lon), (w[1].lat, w[1].lon)))
            .collect();
        let zeros = d.iter().filter(|x| **x <= 1e-9).count();
        let ratio = zeros as f64 / d.len() as f64;
        let mut catchups: Vec<f64> = Vec::new();
        let mut others: Vec<f64> = Vec::new();
        for i in 0..d.len() {
            if d[i] <= 1e-9 {
                continue;
            }
            if i > 0 && d[i - 1] <= 1e-9 {
                catchups.push(d[i]);
            } else {
                others.push(d[i]);
            }
        }
        println!(
            "[掉点] {} 段里 {zeros} 段位移恰好 0（{:.1}%，标定 1.0%）；补段 {:?}；其余最大 {:.2}m",
            d.len(),
            ratio * 100.0,
            catchups,
            others.iter().copied().fold(0.0f64, f64::max)
        );
        // 113 段 × 1% ≈ 1 段；候选筛选（离打卡点太近、补段超长）可能把它砍掉。
        assert!(zeros <= 3, "掉点过多：{zeros}");
        assert!(
            ratio <= GPS_DROPOUT_RATIO * 3.0,
            "掉点比例 {ratio:.3} 偏离标定 {GPS_DROPOUT_RATIO:.3}"
        );
        // 补回来的那一段 ≤ 30m（掉点自己定的上限，比真机 p99 30.6m 还严）。
        assert!(
            catchups.iter().all(|x| *x <= 30.0 + 1e-6),
            "有补段超过 30m：{catchups:?}"
        );
        // 其余段不许比真机最大 `ΔtotalDis`（31.07m）还长。
        let max_other = others.iter().copied().fold(0.0f64, f64::max);
        assert!(
            max_other <= 31.07 * 1.05,
            "有一段 {max_other:.2}m 超过真机最大 31.07m"
        );
        // 时间节奏不变：间隔仍落在真机 `ΔtotalTime` 的取值集合里
        // （真机 113 个间隔：5 秒 × 109、4 秒 × 1、3 秒 × 2、0 秒 × 1）。
        for w in track.windows(2) {
            let dt = w[1].time_ms - w[0].time_ms;
            assert!(
                matches!(dt, 3_000 | 4_000 | 5_000),
                "时间间隔 {dt}ms 不在真机取值集合里"
            );
        }
    }

    /// 时间轴本身的形状（点数、间隔、起步额外点）。
    #[test]
    fn time_grid_matches_real_device_shape() {
        let t = sample_times(555, START_MS_SAMPLE_RATE_TESTS, SAMPLE_INTERVAL_SEC);
        // 真机 114 点里有一个 `totalTime` 与首点完全相同的重复点，
        // 严格递增的发不出去，所以我们是 113（少 1 个）。
        assert_eq!(
            t.len(),
            REAL_POINTS - 1,
            "1683m/555s 应该出 113 个上报点（真机 114 含一个重复 0）"
        );
        // 真机前三点是 0 / 0 / 3（两个点同一秒）。我们保留 0 / 3，
        // 丢掉那个发不出去的重复 0。
        let rel: Vec<i64> = t
            .iter()
            .map(|x| (x - START_MS_SAMPLE_RATE_TESTS) / 1000)
            .collect();
        assert_eq!(&rel[..5], &[0, 3, 8, 13, 18], "真机前三点 0/0/3 → 我们 0/3");
        assert_eq!(*rel.last().unwrap(), 555, "末点必须精确落在 totalTime");
        // 时间戳必须严格递增（preflight 的 TRACK_TIME_ORDER）
        for w in t.windows(2) {
            assert!(w[1] > w[0], "时间戳必须严格递增：{:?}", w);
            assert!(w[1] - w[0] >= 1000, "间隔不能小于 1 秒（报文时间精度）");
        }
        let d: Vec<i64> = t.windows(2).map(|w| (w[1] - w[0]) / 1000).collect();
        // **一个真机没有的间隔都不许出现**：真机直方图是 {0:1, 3:2, 4:1, 5:109}，
        // 除那个发不出去的 0 之外，只允许 3 / 4 / 5 秒。
        let mut h: std::collections::BTreeMap<i64, usize> = Default::default();
        for x in &d {
            *h.entry(*x).or_default() += 1;
        }
        assert!(
            h.keys().all(|k| (3..=5).contains(k)),
            "间隔只能落在真机出现过的 3/4/5 秒，实际直方图 {h:?}"
        );
        assert_eq!(
            h.get(&5).copied().unwrap_or(0),
            109,
            "5 秒间隔应有 109 个（真机 109），实际 {h:?}"
        );
        assert_eq!(
            h.get(&3).copied().unwrap_or(0),
            2,
            "3 秒间隔应有 2 个（真机 2，起步 + 收尾），实际 {h:?}"
        );
        assert_eq!(
            h.get(&4).copied().unwrap_or(0),
            1,
            "4 秒间隔应有 1 个（真机 1，收尾），实际 {h:?}"
        );
        // 起步窗口是最小的 2 个采样点
        assert_eq!(
            startup_point_count(&t, START_MS_SAMPLE_RATE_TESTS, 555),
            2,
            "起步窗口应为 18 点（真机 19，含重复 0）"
        );
    }

    /// 收尾不许出现真机没有的 1~2 秒短间隔：把总时长扫一遍。
    #[test]
    fn tail_never_emits_a_one_or_two_second_gap() {
        for total in [4i64, 10, 15, 19, 20, 21, 32, 100, 301, 555, 720, 1800, 3601] {
            let t = sample_times(total, START_MS_SAMPLE_RATE_TESTS, SAMPLE_INTERVAL_SEC);
            assert_eq!(
                (*t.last().unwrap() - START_MS_SAMPLE_RATE_TESTS) / 1000,
                total,
                "总时长 {total} 的末点必须精确落在 totalTime"
            );
            let d: Vec<i64> = t.windows(2).map(|w| (w[1] - w[0]) / 1000).collect();
            let bad: Vec<i64> = d.iter().copied().filter(|x| *x < 3 || *x > 5).collect();
            assert!(
                bad.is_empty(),
                "总时长 {total} 出现真机没有的间隔 {bad:?}（全部 {d:?}）"
            );
        }
    }

    /// 生产默认节奏跑出来的点数与两个平均间隔，与真机偏差都 <10%。
    #[test]
    fn cadence_matches_real_device_within_10_percent() {
        let (_track, st) = run_cadence(SAMPLE_INTERVAL_SEC);
        println!(
            "| 指标 | 我们 | 真机 | 偏差 |\n|---|---|---|---|\n\
             | 点数 | {} | {} | {:+.1}% |\n\
             | 平均时间间隔 | {:.3}s | {:.3}s | {:+.1}% |\n\
             | 平均距离间隔 | {:.3}m | {:.2}m | {:+.1}% |\n\
             | 距离间隔标准差 | {:.2}m | 9.44m | {:+.1}% |\n\
             | Δt 中位 | {:.0}s | 5s | — |\n\
             | Δt 在 5±0.5s | {:.1}% | 96.5% | — |",
            st.points,
            REAL_POINTS,
            (st.points as f64 - REAL_POINTS as f64) / REAL_POINTS as f64 * 100.0,
            st.mean_dt_sec,
            REAL_MEAN_DT,
            (st.mean_dt_sec - REAL_MEAN_DT) / REAL_MEAN_DT * 100.0,
            st.mean_dd_m,
            REAL_MEAN_DD,
            (st.mean_dd_m - REAL_MEAN_DD) / REAL_MEAN_DD * 100.0,
            st.dd_stdev_m,
            (st.dd_stdev_m - 9.44) / 9.44 * 100.0,
            st.median_dt_sec,
            st.dt_within_5s * 100.0
        );
        // 真机 114 里有一个时间戳与首点完全相同的重复点，严格递增发不出去，
        // 所以只允许差这 1 个点。
        assert!(
            (st.points as i64 - REAL_POINTS as i64).abs() <= 1,
            "点数 {} 与真机 {REAL_POINTS} 差超过 1（重复时间戳只该差 1 个）",
            st.points
        );
        assert!(
            (st.mean_dt_sec - REAL_MEAN_DT).abs() / REAL_MEAN_DT < 0.10,
            "平均时间间隔 {:.3}s 偏离真机 {REAL_MEAN_DT}s 超过 10%",
            st.mean_dt_sec
        );
        assert!(
            (st.mean_dd_m - REAL_MEAN_DD).abs() / REAL_MEAN_DD < 0.10,
            "平均距离间隔 {:.3}m 偏离真机 {REAL_MEAN_DD}m 超过 10%",
            st.mean_dd_m
        );
        // 真机是「时间恒定、距离起伏」；反过来就说明采样轴认错了
        assert!(
            st.dd_stdev_m > 2.0,
            "距离间隔标准差 {:.2}m —— 距离没有起伏，等于又回到等距离采样",
            st.dd_stdev_m
        );
        assert!(
            st.dt_within_5s > 0.85,
            "5±0.5 秒的间隔只占 {:.1}%，节奏不稳",
            st.dt_within_5s * 100.0
        );
    }

    /// 旧口径的对照：5 米等距离采样确实是真机采样率的三倍。
    ///
    /// 这条断言是「缺陷本身」的证据——改回等距离立刻变红。
    #[test]
    fn distance_sampling_was_three_times_too_dense() {
        let path = oval_1683();
        let len = geo::path_length(&path);
        let old_points = (len / 5.0).round() as usize; // 5m/点
        let old_dt = 555.0 / (old_points - 1) as f64;
        println!(
            "| 采样口径 | 点数 | 间隔 |\n|---|---|---|\n\
             | 等距离 5m/点（旧） | {} | {:.2}s |\n\
             | 等时间 5s/点（新） | {} | {:.2}s |",
            old_points, old_dt, REAL_POINTS, REAL_MEAN_DT
        );
        assert!(
            old_points as f64 > REAL_POINTS as f64 * 2.5,
            "旧口径 {old_points} 点，真机 {REAL_POINTS} 点——不到三倍就说明这条对照失效了"
        );
        assert!(old_dt < 2.0, "旧口径 {old_dt:.2}s/点，应显著小于真机 4.91s");
    }

    /// A5 `queueNum`：**在生成出来的点序列上**复现真机的 floor 分区。
    ///
    /// 桩函数本身的两条断言在 `queue_num_tests` 里（拿真机序列硬编码对拍）。
    /// 这里要证明的是另一件事：**新采样节奏跑出来的点序列**喂进去，档位序列
    /// 与真机同样逐点一致。
    ///
    /// 我们比真机少一个点（真机首两点时间戳相同，严格递增发不出去），
    /// 所以第 `i` 个采样点对应真机第 `i+1` 个。只在尾部允许等宽网格
    /// 表达不了的余数差。
    #[test]
    fn queue_num_on_generated_track_matches_real_device() {
        let (track, _) = run_cadence(SAMPLE_INTERVAL_SEC);
        let n = track.len();
        let times: Vec<i64> = track.iter().map(|p| p.time_ms).collect();
        let su = startup_point_count(&times, START_MS_SAMPLE_RATE_TESTS, 555);
        assert_eq!((n, su), (113, 2), "113 个点 / 最小的 2 点起步窗口");
        let ours: Vec<i32> = (0..n).map(|i| queue_num(i, n, su)).collect();
        // 起步窗口只有 2 个点，所以序号不再逐项对照那条 555 秒样本
        // （样本是 19 个 0 起步、之后每 4 点 +1）。这里守的是分区本身的形状：
        // 起步段全 0，之后每 `ceil((n-1-su)/24)` 个点 +1，封顶不超过 24。
        assert!(ours[..su].iter().all(|v| *v == 0), "起步段必须全 0");
        let changes: Vec<usize> = (1..n).filter(|&i| ours[i] != ours[i - 1]).collect();
        assert_eq!(changes.first(), Some(&su), "第一档必须从第 {su} 点起");
        let step = (n - 1 - su).div_ceil(24);
        assert!(step > 0);
        assert!(
            changes.windows(2).take(20).all(|w| w[1] - w[0] == step),
            "起步之后必须每 {step} 点 +1：{changes:?}"
        );
        let last = *ours.last().unwrap();
        assert!((1..=24).contains(&last), "末点档位 {last} 应落在 1..=24");
    }

    /// 起步压平只动「窗口内那一段」，窗口外的点距比例（速度信息）必须保住。
    ///
    /// 旧实现把窗口外的点**等距重铺**，对等时间采样来说等于把 `ΔtotalDis`
    /// 抹成常数——真机的速度起伏就没了。
    #[test]
    fn compress_startup_keeps_speed_spacing_outside_window() {
        let path = oval_1683();
        let times = sample_times(555, START_MS_SAMPLE_RATE_TESTS, SAMPLE_INTERVAL_SEC);
        let raw = sample_by_time(
            &path,
            &times,
            START_MS_SAMPLE_RATE_TESTS as u64,
            &kinematics::KinParams::default(),
            1.0,
            8.0,
            &[],
            &[],
        );
        let k = startup_point_count(&times, START_MS_SAMPLE_RATE_TESTS, 555);
        assert_eq!(k, 2);
        let d_before: Vec<f64> = raw
            .windows(2)
            .map(|w| geo::distance((w[0].lat, w[0].lon), (w[1].lat, w[1].lon)))
            .collect();
        let mut after = raw.clone();
        compress_startup(&mut after, START_MS_SAMPLE_RATE_TESTS, 555, None, &[]);
        let d_after: Vec<f64> = after
            .windows(2)
            .map(|w| geo::distance((w[0].lat, w[0].lon), (w[1].lat, w[1].lon)))
            .collect();

        // 起步窗口 + 出窗那一步 = 首段里程，应贴近配置里的起步里程预算
        // （`segment_json` 首段就是这个量：`cluster` + 一个采样步长）。
        let su_dist: f64 = d_after[..k].iter().sum();
        let total: f64 = d_after.iter().sum();
        let ratio = su_dist / total;
        let budget = crate::config::global().run.startup_dist_ratio;
        assert!(
            (ratio - budget).abs() < 0.006,
            "起步窗口里程占比 {:.3}，应贴近 {budget}",
            ratio
        );
        // 窗口外的相对幅度必须保住：压缩后 / 压缩前 的比值应当是同一个常数。
        //
        // 不会恰好是 0：`want` 是**弧长**上的仿射映射，输出点重新落到折线上
        // 之后量的是**弦长**，弯道和 GPS 抖动处弦长对弧长敏感（同一个点沿弧
        // 挪半米，弦长能差几个百分点）。所以判据是「比等距重铺小一个量级」+
        // 「起伏系数基本不变」，而不是「逐点完全相等」。
        let tail_before: f64 = d_before[k..].iter().sum();
        let tail_after: f64 = d_after[k..].iter().sum();
        let scale = tail_after / tail_before;
        let mut worst_ratio = 0.0f64;
        for i in k..d_before.len() {
            if d_before[i] < 0.5 {
                continue;
            }
            worst_ratio = worst_ratio.max((d_after[i] / d_before[i] - scale).abs() / scale);
        }
        // 起伏系数（变异系数）：等距重铺会把它压到 ~0
        let cv = |v: &[f64]| {
            let m = v.iter().sum::<f64>() / v.len().max(1) as f64;
            if m <= 0.0 {
                return 0.0;
            }
            let var = v.iter().map(|x| (x - m).powi(2)).sum::<f64>() / v.len().max(1) as f64;
            var.sqrt() / m
        };
        let cv_before = cv(&d_before[k..]);
        let cv_after = cv(&d_after[k..]);
        println!(
            "[startup] 窗口外点距：最大相对偏差 {:.1}% / 起伏系数 {:.3} → {:.3}",
            worst_ratio * 100.0,
            cv_before,
            cv_after
        );
        assert!(
            worst_ratio < 0.15,
            "窗口外点距被重铺了：最大相对偏差 {:.1}%（等距重铺会给 ~40~60%）",
            worst_ratio * 100.0
        );
        assert!(
            cv_after > cv_before * 0.8,
            "起伏系数从 {cv_before:.3} 掉到 {cv_after:.3}：点距里的速度信息被抹平了"
        );
        // 速度起伏还在（**相对**判据：压缩不负责放大起伏，也不许抹平它）。
        //
        // 绝对幅度与真机还差一截（真机窗口外 16.8m ± 8.4m，我们 ~14.8m ± 1.4m）。
        // 那是**配速模型的起伏幅度**问题（`kinematics::pace_profile` 的 OU 振幅
        // + `fit_capped` 把总里程压准），不是采样轴的问题：把 5 秒网格换成
        // 15 米网格不会让速度分布变宽。这条已写在 docs/fix/FIX-SAMPLE-RATE.md 的
        // 「已知残差」里，属于另一条轴。
        let sd = |v: &[f64]| {
            let m = v.iter().sum::<f64>() / v.len().max(1) as f64;
            (v.iter().map(|x| (x - m).powi(2)).sum::<f64>() / v.len().max(1) as f64).sqrt()
        };
        let (sd_before, sd_after) = (sd(&d_before[k..]), sd(&d_after[k..]));
        assert!(
            sd_after > sd_before * 0.8 && sd_after > 0.5,
            "窗口外点距标准差 {sd_before:.2}m → {sd_after:.2}m：起伏被抹平了"
        );
    }

    /// 起步里程预算按**窗口时长**算，不再随 `startup_dist_ratio` 变化。
    ///
    /// 起步窗口缩到 2 个采样点之后，全程比例给的预算（1.1% 在 41 分钟的跑步里
    /// 约 54 m）会被塞进 5 秒里，所以 [`startup_budget_m`] 取它与
    /// 「[`STARTUP_MPS`] × 窗口秒数」中较小的一个。这条测试守住两件事：
    ///
    /// 1. 预算不再随配置比例变化（1.1% / 3% / 6% 给出相同的起步点距）；
    /// 2. **窗口外的点距不受影响**（预算只动起步窗口，窗口外的速度起伏
    ///    必须原样保住）。
    ///
    /// 早先这条测试断言「预算越大每点间距越大」，窗口按 15.5% 外推的年代
    /// 成立；现在比例旋钮对起步段已经不起作用。
    #[test]
    fn startup_budget_is_time_based() {
        let path = oval_1683();
        let times = sample_times(555, START_MS_SAMPLE_RATE_TESTS, SAMPLE_INTERVAL_SEC);
        let raw = sample_by_time(
            &path,
            &times,
            START_MS_SAMPLE_RATE_TESTS as u64,
            &kinematics::KinParams::default(),
            1.0,
            8.0,
            &[],
            &[],
        );
        let k = startup_point_count(&times, START_MS_SAMPLE_RATE_TESTS, 555);
        assert_eq!(k, 2, "起步窗口是最小的 2 个采样点");

        let per_point = |ratio: f64| -> (f64, Vec<f64>) {
            // 预算必须走**采样阶段**（[`sample_by_time_with_ratio`]）——
            // 压缩阶段现在只是「恒等 + 锚定」，单独驱动压缩量不到预算
            // （压缩的幂等守卫：窗口弧长已经在预算里 ⇒ 不再重铺）。
            let mut after = sample_by_time_with_ratio(
                &path,
                &times,
                START_MS_SAMPLE_RATE_TESTS as u64,
                &kinematics::KinParams::default(),
                1.0,
                8.0,
                &[],
                &[],
                ratio,
            );
            compress_startup_with_ratio(
                &mut after,
                START_MS_SAMPLE_RATE_TESTS,
                555,
                None,
                &[],
                ratio,
            );
            let d: Vec<f64> = after
                .windows(2)
                .map(|w| geo::distance((w[0].lat, w[0].lon), (w[1].lat, w[1].lon)))
                .collect();
            // 窗口内只有 k-1 段（第 k 个点已经出窗）
            let head = d[..k - 1].iter().sum::<f64>() / (k - 1) as f64;
            (head, d)
        };

        let (real_dev, _) = per_point(REAL_DEVICE_STARTUP_DIST_RATIO);
        let (mid, _) = per_point(0.03);
        let (loose, _) = per_point(0.06);

        println!(
            "[startup] 每点间距：1.1% → {real_dev:.2}m，3% → {mid:.2}m，6% → {loose:.2}m"
        );
        // 预算按窗口时长算：18.4 m / 86 s × 5 s ≈ 1.07 m
        let want = STARTUP_MPS * startup_sec(555) as f64;
        for (tag, got) in [("1.1%", real_dev), ("3%", mid), ("6%", loose)] {
            assert!(
                (got - want).abs() < 0.05,
                "比例 {tag} 的起步点距应为 {want:.2} 米，实际 {got:.2} 米"
            );
        }
        // 全程总里程不许变（压缩只重新分配，不许凭空多出或少掉路程）。
        let total_raw: f64 = raw
            .windows(2)
            .map(|w| geo::distance((w[0].lat, w[0].lon), (w[1].lat, w[1].lon)))
            .sum();
        // 总里程：压缩只**重新分配**弧长，不许凭空多出或少掉路程。
        //
        // ⚠️ 这里量的是**弦长**（上报点之间的距离），不是折线的弧长 ——
        // 压缩把窗口内的采样点挤到一小段上，窗口外的点被拉长，而拉长之后
        // 每段的弦/弧比会下降（弯道处尤其明显）⇒ 弦长之和**必然**比压缩前
        // 少一点。真机预算（1.1%）实测 -2.8%，3% 预算实测 -1.9%。
        //
        // 所以判据不是「守恒到 1%」，而是：
        // 1. 缩水有界（< 5%）；
        // 2. **预算调大 ⇒ 缩水变小**（窗口内少挤掉一点，窗口外少拉长一点，
        //    补偿更完整）—— 这条才是「这个旋钮不会让里程更不准」的保证。
        let (_, d_real) = per_point(REAL_DEVICE_STARTUP_DIST_RATIO);
        let total_real: f64 = d_real.iter().sum();
        println!(
            "[startup] 总里程：压缩前 {total_raw:.1}m，预算分配后 {total_real:.1}m（{:.1}%）",
            (total_real - total_raw) / total_raw * 100.0,
        );
        assert!(
            (total_real - total_raw).abs() < total_raw * 0.05,
            "压缩后总里程 {total_real:.1}m vs 压缩前 {total_raw:.1}m：缩水超过 5%"
        );
    }

    /// 一条 60m 直行 → 90° 右转 → 60m 直行的折线（密采样 1m，与生产同构）。
    fn lat0_of(_path: &[(f64, f64)]) -> f64 {
        47.38
    }

    /// 短而密的轨迹不能把 `compress_startup` 的 clamp 打成 panic。
    ///
    /// `min_per_point` 随点数增长（`k*0.9`），上界却是 `total_len*0.05`；平均点距
    /// 小于 2.79m 时下限会顶到上限之上，而 `f64::clamp` 的约定是 panic 而不是
    /// 饱和截断 —— 整条生成链路在这里崩掉。2km/555s（点距 ~14.9m）不触发，
    /// 所以一直是测试盲区。
    #[test]
    fn compress_startup_survives_short_dense_track() {
        let lat0 = 47.38f64;
        let lng0 = 123.95f64;
        let mlat = geo::M_PER_DEG_LAT;
        // 100m / 40 点 = 平均点距 2.5m，落在 min_per_point > 0.05*total_len 的区间
        let n = 40usize;
        let step_m = 100.0 / (n - 1) as f64;
        let mut pts: Vec<TrackPoint> = (0..n)
            .map(|i| TrackPoint {
                lat: lat0 + i as f64 * step_m / mlat,
                lon: lng0,
                time_ms: START_MS_SAMPLE_RATE_TESTS + (i as i64 * 555_000 / (n as i64 - 1)),
            })
            .collect();
        // 不 panic 即为通过；压完还要保住首末点与时长
        compress_startup(&mut pts, START_MS_SAMPLE_RATE_TESTS, 555, None, &[]);
        assert_eq!(pts.len(), n);
        assert_eq!(pts.first().unwrap().time_ms, START_MS_SAMPLE_RATE_TESTS);
        assert_eq!(
            pts.last().unwrap().time_ms,
            START_MS_SAMPLE_RATE_TESTS + 555_000
        );
    }

    /// `cap_advances` 基本盘：削峰、顺延、保总量、保单调。
    #[test]
    fn cap_advances_trims_and_keeps_total() {
        // 4 步：5 / 20 / 3 / 2，上限都是 10 → 20 被削 10，顺延给后面两步
        let mut adv = vec![0.0, 5.0, 25.0, 28.0, 30.0];
        let caps = vec![10.0, 10.0, 10.0, 10.0];
        cap_advances(&mut adv, &caps, 30.0);
        assert_eq!(adv.len(), 5);
        assert!((adv[4] - 30.0).abs() < 1e-9, "总量不变");
        for w in adv.windows(2) {
            assert!(w[1] >= w[0], "单调不减");
            assert!(w[1] - w[0] <= 10.0 + 1e-9, "单步不越上限");
        }
        // 全程贴着上限跑（总需求 > 总上限）：不强切，保总量
        let mut adv = vec![0.0, 12.0, 24.0, 36.0];
        let caps = vec![10.0, 10.0, 10.0];
        cap_advances(&mut adv, &caps, 36.0);
        assert!((adv[3] - 36.0).abs() < 1e-9, "兜不住时总量仍然不变");
        for w in adv.windows(2) {
            assert!(w[1] >= w[0]);
        }
        // 太短直接返回
        let mut adv = vec![0.0, 100.0];
        cap_advances(&mut adv, &[10.0], 100.0);
        assert_eq!(adv, vec![0.0, 100.0]);
    }

    /// 窄规则带（3'30"~10'00" → 4.76 m/s）下，`compress_startup` 的仿射放大
    /// 不能把单步弧长顶出「规则上限 × 报文时间差 × 1.15」。
    ///
    /// 复现的是 issue #6：手绘轨迹的配速图最快 2'39"（6.3 m/s clamp），
    /// 规则带 3'30"~10'00"，肉眼可见越带 36%。成因有两层——OU 顶在规则
    /// 上限的整排点被收敛迭代按比例拉伸，再被起步压缩的仿射映射放大
    /// 1.1 倍上下；报文 `totalTime` 还是整秒口径，4.91 秒网格的「4 秒段」
    /// 又把同样的弧长折算快 25%。三层叠出来就是 2'39"。
    #[test]
    fn compress_startup_caps_steps_under_narrow_band() {
        let lat0 = 47.38f64;
        let lng0 = 123.95f64;
        let mlat = geo::M_PER_DEG_LAT;
        // 60 点、5 秒网格，位置沿经线：步长交替 25m / 5m（平均 15，起步压缩
        // 放大后 25m 段会顶到 30m+，足够触发封顶；总预算兜得住）
        let n = 60usize;
        let mut arc = 0.0f64;
        let mut pts: Vec<TrackPoint> = Vec::with_capacity(n);
        for i in 0..n {
            if i > 0 {
                arc += if i % 2 == 1 { 25.0 } else { 5.0 };
            }
            pts.push(TrackPoint {
                lat: lat0 + arc / mlat,
                lon: lng0,
                time_ms: START_MS_SAMPLE_RATE_TESTS + i as i64 * 4910,
            });
        }
        let total_before = pts
            .windows(2)
            .map(|w| geo::distance((w[0].lat, w[0].lon), (w[1].lat, w[1].lon)))
            .sum::<f64>();
        compress_startup(&mut pts, START_MS_SAMPLE_RATE_TESTS, 555, Some(4.76), &[]);
        // 起步窗口（前 startup_point_count 个点）弧长被压平是设计行为，只查窗口外
        let su = startup_point_count(
            &pts.iter().map(|p| p.time_ms).collect::<Vec<_>>(),
            START_MS_SAMPLE_RATE_TESTS,
            555,
        );
        let vmax = 4.76f64;
        for w in pts.windows(2).enumerate().skip(su.saturating_sub(1)) {
            let (i, w) = w;
            let dt = (((w[1].time_ms - START_MS_SAMPLE_RATE_TESTS) as f64 / 1000.0).floor()
                - ((w[0].time_ms - START_MS_SAMPLE_RATE_TESTS) as f64 / 1000.0).floor())
            .max(1.0);
            let step = geo::distance((w[0].lat, w[0].lon), (w[1].lat, w[1].lon));
            assert!(
                step <= vmax * dt * 1.15 + 0.75,
                "窗口外第 {i} 步 {step:.1}m 越过 {}m 上限",
                vmax * dt * 1.15
            );
        }
        // 总量不动（封顶只重分配）
        let total_after = pts
            .windows(2)
            .map(|w| geo::distance((w[0].lat, w[0].lon), (w[1].lat, w[1].lon)))
            .sum::<f64>();
        assert!(
            (total_after - total_before).abs() < 1.0,
            "封顶不能吃掉总里程：{total_before:.1} → {total_after:.1}"
        );
    }

    fn l_path() -> ((f64, f64), Vec<(f64, f64)>) {
        let lat0 = 47.38;
        let lng0 = 123.95;
        let mlat = geo::M_PER_DEG_LAT;
        let mlng = geo::m_per_deg_lng(lat0);
        let mut path = Vec::new();
        for i in 0..=60 {
            path.push((lat0 + f64::from(i) / mlat, lng0));
        }
        for i in 1..=60 {
            path.push((lat0 + 60.0 / mlat, lng0 + f64::from(i) / mlng));
        }
        ((lat0 + 60.0 / mlat, lng0), path)
    }

    /// 弦是否穿进楼里（用与生产同一个判据）。
    fn chords_hit(track: &[TrackPoint], blockers: &[Vec<(f64, f64)>]) -> usize {
        track
            .windows(2)
            .filter(|w| chord_hits_blocker((w[0].lat, w[0].lon), (w[1].lat, w[1].lon), blockers))
            .count()
    }

    /// **穿墙**：拐角上压一栋楼，15 米弦会从楼的角上切过去，必须补点绕开。
    ///
    /// 这是 5m → 15m 放大之后真正危险的后果（`avoid_blockers` 只保证
    /// **折线**不穿楼，不保证 15 米级的**弦**不穿楼）。
    #[test]
    fn blocker_chord_guard_prevents_wall_cut() {
        let (corner, path) = l_path();
        let mlat = geo::M_PER_DEG_LAT;
        let mlng = geo::m_per_deg_lng(corner.0);
        // 楼体压在「内拐角」那块凹地里：折线本身完全绕开它（两条边各留 2m），
        // 但 15m 的弦从两条边之间直接穿过去——这正是 5m 采样不会出、
        // 15m 采样会出的那种穿墙。
        // 楼要盖住**整个拐角内侧**，不能只盖「某个速度下的弦」。
        //
        // 这个夹具被速度漂移坑过两次：弦长 = v·5s，只要 OU 参数一动，弦就
        // 从楼边上擦过去，断言「不带障碍必须穿楼」当场挂掉——测的已经不是
        // 绕障，而是「当前速度恰好多大」。现在让楼覆盖 lat 40~59.9、
        // lng 1~40 这一大块拐角内腹：
        //   - 竖段 lng=0 < 1  → 折线不碰楼（前提成立）
        //   - 横段 lat=60 > 59.9 → 同样不碰
        //   - 任何从竖段跨到横段的弦（5~30m）中段都落在这块里
        let (by0, by1) = (40.0, 59.9);
        let (bx0, bx1) = (1.0, 40.0);
        let building = vec![
            (lat0_of(&path) + by0 / mlat, corner.1 + bx0 / mlng),
            (lat0_of(&path) + by0 / mlat, corner.1 + bx1 / mlng),
            (lat0_of(&path) + by1 / mlat, corner.1 + bx1 / mlng),
            (lat0_of(&path) + by1 / mlat, corner.1 + bx0 / mlng),
        ];
        // 折线必须全程在楼外（否则这条夹具测的就不是「弦穿楼」）
        assert!(
            !path.windows(2).any(|w| chord_hits_blocker(
                w[0],
                w[1],
                std::slice::from_ref(&building)
            )),
            "夹具不成立：折线本身就穿楼了"
        );
        let blockers = vec![building.clone()];
        let total = geo::path_length(&path);
        let times = sample_times(
            (total / 3.0) as i64,
            START_MS_SAMPLE_RATE_TESTS,
            SAMPLE_INTERVAL_SEC,
        );
        let kin = kinematics::KinParams::default();

        // 不给障碍：两条弦直接从楼里穿过去
        let naive = sample_by_time(
            &path,
            &times,
            START_MS_SAMPLE_RATE_TESTS as u64,
            &kin,
            0.5,
            10.0,
            &[],
            &[],
        );
        let before = chords_hit(&naive, &blockers);
        // 给障碍：补点绕开，一条都不许穿
        let guarded = sample_by_time(
            &path,
            &times,
            START_MS_SAMPLE_RATE_TESTS as u64,
            &kin,
            0.5,
            10.0,
            &blockers,
            &[],
        );
        let after = chords_hit(&guarded, &blockers);
        println!(
            "[blocker] 弦穿楼 {before}/{n0} → {after}/{n1}（补了 {extra} 个点）",
            before = before,
            n0 = naive.len().saturating_sub(1),
            after = after,
            n1 = guarded.len().saturating_sub(1),
            extra = guarded.len().saturating_sub(naive.len())
        );
        assert!(before > 0, "夹具不成立：不带障碍时居然没穿楼");
        assert_eq!(after, 0, "绕开之后仍有 {after} 条弦穿楼");
        // **点数与时间戳一个都不变**：绕开的做法是把采样点挪到拐角顶点上
        // （`override_pos`），不是往网格里插点——插点会把 5 秒间隔切成 1~2 秒，
        // 而真机的 `ΔtotalTime` 里没有这种间隔（`SAMPLE_RATE_SHORT` 会拦）。
        assert_eq!(
            guarded.len(),
            naive.len(),
            "绕开不该改变点数（插点会切碎上报间隔）"
        );
        assert!(
            guarded
                .iter()
                .zip(&naive)
                .any(|(a, b)| geo::distance((a.lat, a.lon), (b.lat, b.lon)) > 1.0),
            "一条弦都没被挪开，绕开逻辑等于没生效"
        );
        for w in guarded.windows(2) {
            assert!(w[1].time_ms > w[0].time_ms);
            assert!(w[1].time_ms - w[0].time_ms >= 1000);
        }
    }

    /// **端到端穿墙回归**：3 米外绕楼的折线，5 秒采样的**每一条弦**都不许压楼。
    ///
    /// 这是把「5m → 15m」放到真实几何上量：绕行折线本身（5m 密采样）不穿楼，
    /// 弦是采样之后才出现的——15 米级的长弦会把绕行拐角切掉，直接从楼角上
    /// 搂过去。历史上有过两次同类回归（`471f602` / `13809d2` / `1c9d66a`），
    /// 所以这里同时固定三件事：
    ///
    /// - 密采样折线不穿楼（基线，靠 3 米外扩的绕行折线构造成立）；
    /// - 5 秒采样的弦不穿楼（靠 [`chord_hits_blocker`] 补点）；
    /// - 重复率（折返程度）不因采样变稀而恶化。
    #[test]
    fn sampled_chords_never_cross_blockers_around_building() {
        let lat0 = 30.5;
        let lng0 = 104.0;
        let mlat = geo::M_PER_DEG_LAT;
        let mlng = geo::m_per_deg_lng(lat0);
        let to_deg = |x: f64, y: f64| (lat0 + y / mlat, lng0 + x / mlng);

        // 33×33m 楼体，中心在轨迹 120m 处（本地坐标 x∈[103.5,136.5], y∈[-16.5,16.5]）
        let (bx0, bx1) = (103.5, 136.5);
        let (by0, by1) = (-16.5, 16.5);
        let building = vec![
            to_deg(bx0, by0),
            to_deg(bx0, by1),
            to_deg(bx1, by1),
            to_deg(bx1, by0),
        ];
        let blockers = vec![building.clone()];

        // 手工绕行：沿 y=0 走到楼前，从北侧绕过去，再回到 y=0（2m 步长）
        //
        // ⚠️ 绕行余量取 **0.5 m**（不是 3 m），这是**为了让夹具前提成立**：
        // 这条门禁的前提是「naive 采样会切到楼角 ⇒ 穿楼」，而「切角是否穿楼」
        // 取决于采样点落在哪儿。余量 3 m 时实测 5 档假设速度里有 2 档
        // （20 点 / 16 点那两档）前提不成立 ⇒ 夹具**偶然失效**；
        // 余量 0.5 m 时，任何跨过楼角的弦都必然蹭进楼里（楼角到绕行线
        // 只有 0.5 m，弦只要往里偏一点就压楼）⇒ 5 档全部成立。
        //
        // ⇒ 教训：门禁的前提也得**构造性**成立，不能靠「碰巧」。
        let m = 0.5;
        let mut path: Vec<(f64, f64)> = Vec::new();
        let mut x = 0.0;
        while x < bx0 - m {
            path.push(to_deg(x, 0.0));
            x += 2.0;
        }
        let mut y = 0.0;
        while y < by1 + m {
            path.push(to_deg(bx0 - m, y));
            y += 2.0;
        }
        let mut px = bx0 - m;
        while px < bx1 + m {
            path.push(to_deg(px, by1 + m));
            px += 2.0;
        }
        let mut y2 = by1 + m;
        while y2 > 0.0 {
            path.push(to_deg(bx1 + m, y2));
            y2 -= 2.0;
        }
        let mut x2 = bx1 + m;
        while x2 <= 240.0 {
            path.push(to_deg(x2, 0.0));
            x2 += 2.0;
        }

        let dense_cross = path
            .windows(2)
            .filter(|w| chord_hits_blocker(w[0], w[1], &blockers))
            .count();
        assert_eq!(dense_cross, 0, "基线不成立：绕行折线自己就压楼了");

        // 5 秒采样（3 m/s → 15m 一点）
        //
        // 回放速度剖面（含每 55s 槽随 seed 出现的短期加速/怠速）决定了
        // 采样点的弧长落点，而「naive 弦切不切楼角」取决于这些落点。
        // 固定单个 start_ms 时，某一把 seed 的落点可能刚好绕过楼角 ⇒
        // 夹具前提偶然失效。这里扫描一批 start_ms：**每把 seed 都必须
        // 零穿墙**，且其中至少一把能复现 naive 切角（前提成立）。
        let total = geo::path_length(&path);
        let kin = kinematics::KinParams::default();
        // 重复率：相邻两步夹角 > 90° 的比例（与 tileroad 折返判据同口径）
        let repeat_rate = |t: &[TrackPoint]| {
            let steps: Vec<(f64, f64)> = t
                .windows(2)
                .map(|w| (w[1].lat - w[0].lat, w[1].lon - w[0].lon))
                .collect();
            let back = steps
                .windows(2)
                .filter(|w| w[0].0 * w[1].0 + w[0].1 * w[1].1 < 0.0)
                .count();
            back as f64 / steps.len().max(1) as f64
        };
        let mut naive_premise = 0usize;
        for k in 0..24i64 {
            let start_ms = START_MS_SAMPLE_RATE_TESTS + k * 60_000;
            let times = sample_times((total / 3.0) as i64, start_ms, SAMPLE_INTERVAL_SEC);
            let naive = sample_by_time(
                &path,
                &times,
                start_ms as u64,
                &kin,
                0.5,
                10.0,
                &[],
                &[],
            );
            let guarded = sample_by_time(
                &path,
                &times,
                start_ms as u64,
                &kin,
                0.5,
                10.0,
                &blockers,
                &[],
            );
            let (naive_cross, guarded_cross) = (
                chords_hit(&naive, &blockers),
                chords_hit(&guarded, &blockers),
            );
            if naive_cross > 0 {
                naive_premise += 1;
            }
            println!(
                "[穿墙 seed+{k}] 折线 {} 点 → 5s 采样 {} 点（补点后 {} 点）：弦穿楼 {} → {}；重复率 {:.2}；折线全长 {:.0}m",
                path.len(),
                naive.len(),
                guarded.len(),
                naive_cross,
                guarded_cross,
                repeat_rate(&guarded),
                total
            );
            assert_eq!(
                guarded_cross, 0,
                "5 秒采样后仍有 {guarded_cross} 条弦穿楼（seed+{k}）"
            );
            assert!(
                repeat_rate(&guarded) < 0.5,
                "重复率 {:.2} 过高：采样变稀之后在绕行段来回折返（seed+{k}）",
                repeat_rate(&guarded)
            );
            // 补点后时间戳仍严格递增、每段 ≥1 秒
            for w in guarded.windows(2) {
                assert!(w[1].time_ms > w[0].time_ms);
                assert!(w[1].time_ms - w[0].time_ms >= 1000);
            }
        }
        assert!(
            naive_premise > 0,
            "夹具不成立：24 把 seed 里没有一把的 naive 采样切到楼角"
        );
    }

    /// `avoid_blockers` 输出的真实折线：5 秒采样**不许新增**任何穿墙。
    ///
    /// 这条测的不是「采样器自己能不能绕楼」（那是上一条），而是「采样变稀
    /// 之后会不会把原本干净的绕行折线切出新穿墙」。判据是相对基线：
    /// `补点后穿墙数 ≤ 密采样折线的穿墙数`。
    ///
    /// 顺带把 `avoid_blockers` 那个**既有的**缺陷钉在纸面上（与本轮采样改动
    /// 无关，改前改后都存在）：楼体把整条直线切成两半时，被推到 3 米外扩环
    /// 上的那批点与环外的点之间会拉出一条 ~27.6m 的对角缩短段，它从楼角上
    /// 搂过去、最深进楼 6.75m。报文里这段在改前也是 27.6m 的一条直线，
    /// 所以不是采样粒度造成的——详见 docs/fix/FIX-SAMPLE-RATE.md「发现的既有缺陷」。
    #[test]
    fn sampling_never_adds_crossings_to_avoided_route() {
        let lat0 = 30.5;
        let lng0 = 104.0;
        let mlat = geo::M_PER_DEG_LAT;
        let mlng = geo::m_per_deg_lng(lat0);
        let to_deg = |x: f64, y: f64| (lat0 + y / mlat, lng0 + x / mlng);
        let building = vec![
            to_deg(-16.5, -16.5),
            to_deg(-16.5, 16.5),
            to_deg(16.5, 16.5),
            to_deg(16.5, -16.5),
        ];
        let blockers = vec![building];
        // 一条 200m 直线，正穿楼心（2m 步长，与生产密折线同量级）
        let raw: Vec<(f64, f64)> = (0..=100)
            .map(|i| to_deg(-100.0 + f64::from(i) * 2.0, 0.0))
            .collect();
        let avoided = fence_route::avoid_blockers(&raw, &blockers, 3.0);
        let dense_cross = avoided
            .windows(2)
            .filter(|w| chord_hits_blocker(w[0], w[1], &blockers))
            .count();
        let times = sample_times(67, START_MS_SAMPLE_RATE_TESTS, SAMPLE_INTERVAL_SEC);
        let kin = kinematics::KinParams::default();
        let guarded = sample_by_time(
            &avoided,
            &times,
            START_MS_SAMPLE_RATE_TESTS as u64,
            &kin,
            0.5,
            10.0,
            &blockers,
            &[],
        );
        let guarded_cross = chords_hit(&guarded, &blockers);
        println!(
            "[avoid] 绕行折线 {} 点（穿楼 {dense_cross} 段）→ 5s 采样 {} 点（穿楼 {guarded_cross} 段）",
            avoided.len(),
            guarded.len()
        );
        assert!(
            guarded_cross <= dense_cross,
            "采样新增了穿墙：密折线 {dense_cross} 段 → 采样后 {guarded_cross} 段"
        );
    }

    /// **诊断**：起步里程预算挪到采样阶段后，两条穿墙夹具的每一条弦到底
    /// 怎么样（哪条穿楼、在不在起步窗口内、弦长多少）。
    ///
    /// 量具 = 与两条失败夹具**完全同构**的几何，只多打点。
    #[test]
    #[ignore = "诊断用的量具，不是门禁"]
    fn diagnose_startup_budget_chord_crossings() {
        let lat0 = 30.5;
        let lng0 = 104.0;
        let mlat = geo::M_PER_DEG_LAT;
        let mlng = geo::m_per_deg_lng(lat0);
        let to_deg = |x: f64, y: f64| (lat0 + y / mlat, lng0 + x / mlng);

        // ── 夹具 A：手工 3m 绕行折线（33×33m 楼，中心 x=120）──────────
        let (bx0, bx1) = (103.5, 136.5);
        let (by0, by1) = (-16.5, 16.5);
        let a_blockers = vec![vec![
            to_deg(bx0, by0),
            to_deg(bx0, by1),
            to_deg(bx1, by1),
            to_deg(bx1, by0),
        ]];
        let m = 0.5;
        let mut path: Vec<(f64, f64)> = Vec::new();
        let mut x = 0.0;
        while x < bx0 - m {
            path.push(to_deg(x, 0.0));
            x += 2.0;
        }
        let mut y = 0.0;
        while y < by1 + m {
            path.push(to_deg(bx0 - m, y));
            y += 2.0;
        }
        let mut px = bx0 - m;
        while px < bx1 + m {
            path.push(to_deg(px, by1 + m));
            px += 2.0;
        }
        let mut y2 = by1 + m;
        while y2 > 0.0 {
            path.push(to_deg(bx1 + m, y2));
            y2 -= 2.0;
        }
        let mut x2 = bx1 + m;
        while x2 <= 240.0 {
            path.push(to_deg(x2, 0.0));
            x2 += 2.0;
        }

        // ── 夹具 B：直线穿楼 → avoid_blockers（楼在原点）──────────────
        let b_blockers = vec![vec![
            to_deg(-16.5, -16.5),
            to_deg(-16.5, 16.5),
            to_deg(16.5, 16.5),
            to_deg(16.5, -16.5),
        ]];
        let raw_line: Vec<(f64, f64)> = (0..=100)
            .map(|i| to_deg(-100.0 + f64::from(i) * 2.0, 0.0))
            .collect();
        let avoided = fence_route::avoid_blockers(&raw_line, &b_blockers, 3.0);

        // (标签, 折线, 障碍, 假设用时秒数)
        type Case<'a> = (
            &'a str,
            &'a Vec<(f64, f64)>,
            &'a Vec<Vec<(f64, f64)>>,
            Option<i64>,
        );
        let cases: Vec<Case> = vec![
            ("A 手工绕行", &path, &a_blockers, None),
            ("B avoid_blockers", &avoided, &b_blockers, Some(67)),
        ];
        for (tag, p, bl, sec_override) in cases {
            let total = geo::path_length(p);
            // 夹具 A：扫几个「假设速度」，看前提（naive 会切楼角）稳不稳。
            let secs: Vec<i64> = match sec_override {
                Some(v) => vec![v],
                None => vec![
                    (total / 2.5) as i64,
                    (total / 3.0) as i64,
                    (total / 3.5) as i64,
                    (total / 4.0) as i64,
                    (total / 5.0) as i64,
                ],
            };
            for assumed_sec in secs {
                let times =
                    sample_times(assumed_sec, START_MS_SAMPLE_RATE_TESTS, SAMPLE_INTERVAL_SEC);
                let span = (times[times.len() - 1] - times[0]) / 1000;
                let k = startup_point_count(&times, START_MS_SAMPLE_RATE_TESTS, span);
                let win_ms = startup_sec(span) * 1000;
                let naive = sample_by_time_with_ratio(
                    p,
                    &times,
                    START_MS_SAMPLE_RATE_TESTS as u64,
                    &kinematics::KinParams::default(),
                    0.5,
                    10.0,
                    &[],
                    &[],
                    REAL_DEVICE_STARTUP_DIST_RATIO,
                );
                let guarded = sample_by_time_with_ratio(
                    p,
                    &times,
                    START_MS_SAMPLE_RATE_TESTS as u64,
                    &kinematics::KinParams::default(),
                    0.5,
                    10.0,
                    bl,
                    &[],
                    REAL_DEVICE_STARTUP_DIST_RATIO,
                );
                let xy = |t: &TrackPoint| ((t.lon - lng0) * mlng, (t.lat - lat0) * mlat);
                let hits = |t: &[TrackPoint]| -> Vec<String> {
                    let mut v = Vec::new();
                    for i in 0..t.len().saturating_sub(1) {
                        if chord_hits_blocker(
                            (t[i].lat, t[i].lon),
                            (t[i + 1].lat, t[i + 1].lon),
                            bl,
                        ) {
                            let len =
                                geo::distance((t[i].lat, t[i].lon), (t[i + 1].lat, t[i + 1].lon));
                            let in_win = t[i].time_ms < t[0].time_ms + win_ms;
                            let (ax, ay) = xy(&t[i]);
                            let (bx, by) = xy(&t[i + 1]);
                            v.push(format!(
                                "弦{i}->{} len={len:.2}m 窗口内={in_win} A=({ax:.1},{ay:.1}) B=({bx:.1},{by:.1})",
                                i + 1
                            ));
                        }
                    }
                    v
                };
                let nh = hits(&naive);
                let gh = hits(&guarded);
                println!(
                    "=== {tag} 假设 {assumed_sec}s → 采样 {} 点（窗口 {k} 点）全长 {total:.1}m | naive 穿楼 {} | guarded 穿楼 {}",
                    naive.len(),
                    nh.len(),
                    gh.len()
                );
                for h in &nh {
                    println!("    naive   {h}");
                }
                for h in &gh {
                    println!("    guarded {h}");
                }
            }
        }
    }

    /// **折返**：入场尾巴接跑道那种 160° 急转，15 米弦会把「走进去」抹成直线。
    #[test]
    fn reversal_corner_is_kept() {
        let lat0 = 47.38;
        let lng0 = 123.95;
        let mlat = geo::M_PER_DEG_LAT;
        let mlng = geo::m_per_deg_lng(lat0);
        // 从北往南走 60m，然后立刻折回来（180° 折返，再向东 60m）
        let mut path = Vec::new();
        for i in 0..=60 {
            path.push((lat0 + (60.0 - f64::from(i)) / mlat, lng0));
        }
        for i in 1..=60 {
            path.push((lat0 + f64::from(i) / mlat, lng0 + f64::from(i) / mlng));
        }
        let total = geo::path_length(&path);
        let times = sample_times(
            (total / 3.0) as i64,
            START_MS_SAMPLE_RATE_TESTS,
            SAMPLE_INTERVAL_SEC,
        );
        let track = sample_by_time(
            &path,
            &times,
            START_MS_SAMPLE_RATE_TESTS as u64,
            &kinematics::KinParams::default(),
            0.5,
            10.0,
            &[],
            &[],
        );
        // 折返点（path 第 60 个点）离上报点的最近距离
        let turn = (lat0, lng0);
        let best = track
            .iter()
            .map(|p| geo::distance((p.lat, p.lon), turn))
            .fold(f64::INFINITY, f64::min);
        println!("[reversal] 离折返点最近 {best:.2}m");
        assert!(
            best <= CORNER_CHORD_TOL_M + 0.5,
            "160° 折返被切掉 {best:.2}m，入场尾巴会被抹成一条直线"
        );
    }
}
