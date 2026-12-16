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
    clippy::doc_markdown,
    reason = "文档里这些是专有名词和路径，加反引号会把正文切碎"
)]

//! 把运动学与生物力学合成一条「像人跑出来的」数据流。
//!
//! 前两代做法的问题：
//!
//! **第一代**：步数按 `距离 × 1.15` 拍一个常数，分桶用均匀随机数抖动。
//! 服务端拿 `totalSteps / totalTime` 一除就能反推出步频，再和 `speed` 对不上。
//!
//! **第二代**（`buckets::make_jitter`）：分桶有随机抖动了，但仍是白噪声——
//! 相邻桶互相独立，自相关接近 0。真人的步频有惯性，统计上能分开。
//!
//! 本模块的做法：
//!
//! ```text
//! 轨迹 → 弧长/曲率 → OU 速度剖面（含弯道预判刹车）
//!      → 每点速度 + 疲劳度 → 步态 (cadence, stride)
//!      → 步频 × dt/60 → 该段步数 → 累加成总量与分桶
//! ```
//!
//! 三个量由同一个速度序列派生，**互相自洽**，不存在对不上的可能。

use super::biomech::{fatigue_from_km, ou_cadence_series};
use super::buckets::{SpeedBucket, StepBucket, speed_buckets};
use super::geo::{distance, path_length};
use super::kinematics::{KinParams, pace_profile};
use crate::error::{Error, ErrorKind};

/// 单步步幅的物理下限/上限（米）。
///
/// 下限取 0.25 而不是 0.30：踱步/停步窗口速度可低到 0.40 m/s，而步频
/// 下限 95 步/分——两者同时成立时步幅只能是 `0.40×60/95≈0.253m`。
/// 真机 0.44 m/s 配 102.7 步/分也是 0.257m；把下限设成 0.30 会在这个
/// 区间里把 `v = 步频/60 × 步幅` 硬掰断（0.30×105/60=0.525≠0.44）。
/// 上限 1.70 与步频上限 225、速度上限 6.3 m/s 匹配（6.3×60/225≈1.68）。
const STRIDE_MIN_M: f64 = 0.25;
const STRIDE_MAX_M: f64 = 1.70;

/// 合成参数。
#[derive(Debug, Clone)]
pub struct SimParams {
    /// 目标里程（米）。
    pub total_distance_m: f64,
    /// 目标时长（秒）。
    pub total_sec: i64,
    /// 起跑时间戳（毫秒）。
    pub start_ms: i64,
    /// 目标步数。`None` 表示完全由步态模型决定。
    pub target_steps: Option<i32>,
    /// 速度剖面下限（m/s）。
    pub v_floor: f64,
    /// 速度剖面上限（m/s）。
    pub v_ceil: f64,
    /// 运动学参数。
    pub kin: KinParams,
    /// 随机种子。
    pub seed: u64,
}

impl Default for SimParams {
    fn default() -> Self {
        Self {
            total_distance_m: 2000.0,
            total_sec: 720,
            start_ms: 0,
            target_steps: None,
            v_floor: 0.8,
            v_ceil: 6.0,
            kin: KinParams::default(),
            seed: 0,
        }
    }
}

/// 合成结果。
#[derive(Debug, Clone)]
pub struct SimResult {
    /// 逐点速度（m/s）。
    pub speeds: Vec<f64>,
    /// 逐点步频（步/分）。
    pub cadences: Vec<f64>,
    /// 逐点步幅（米）。
    pub strides: Vec<f64>,
    /// 由模型算出的总步数。
    pub total_steps: i32,
    /// 平均步频（步/分）。
    pub avg_cadence: f64,
    /// 速度桶（10 秒一桶）。
    pub speed_buckets: Vec<SpeedBucket>,
    /// 步频桶。
    pub step_buckets: Vec<StepBucket>,
    /// 实际总里程（应精确等于 `total_distance_m`）。
    pub actual_length_m: f64,
}

/// 从轨迹点合成完整数据流。
///
/// # Errors
///
/// 失败时返回 [`Error`]：`ErrorKind` 区分登录态、限频、网络、厂商拒绝、围栏几何
/// 与本机 IO，调用方按类别决定提示与是否重试。
pub fn simulate(points: &[(f64, f64, i64)], p: &SimParams) -> Result<SimResult, Error> {
    if points.len() < 2 {
        return Err(ErrorKind::fence("轨迹点不足，无法合成".into()));
    }
    if p.total_sec <= 0 {
        return Err(ErrorKind::fence("时长必须为正".into()));
    }

    let xy: Vec<(f64, f64)> = points.iter().map(|(a, b, _)| (*a, *b)).collect();
    let dts: Vec<f64> = points
        .windows(2)
        .map(|w| ((w[1].2 - w[0].2) as f64 / 1000.0).max(0.001))
        .collect();

    let total_len = path_length(&xy);
    if total_len <= 0.0 {
        return Err(ErrorKind::fence("轨迹长度为 0".into()));
    }

    // ① 速度剖面：真机模板回放（第五代）+ 精确命中里程
    //
    // 回放是纯函数：同一 `(seed, t)` 恒同一值，与采样侧（`sample_by_time`
    // 用同一 seed 构造上下文）取到同一条曲线——几何、时间戳与逐点速度
    // 三者天然同源。`v0` 用**轨迹实际长度**（见第四代注释：报的里程必须
    // 和走的路一致）。`PACE_NO_REPLAY=1` 回退第四代 OU 合成。
    let target_len = total_len;
    let v0 = target_len / p.total_sec as f64;
    let replay_ctx = super::replay::ReplayCtx {
        total_sec: p.total_sec as f64,
        v0,
        seed: p.seed,
    };
    let speeds = if super::replay::replay_enabled() {
        dts.iter().scan(0.0f64, |t, &dt| {
            let mid = *t + dt * 0.5;
            *t += dt;
            Some(super::replay::speed_at(&replay_ctx, mid))
        }).collect()
    } else {
        pace_profile(
            &xy, v0, &dts, target_len, p.seed, &p.kin, p.v_floor, p.v_ceil, 1.0,
        )
    };

    // ② 步频：真机步频图模板回放（+ OU 抖动）。
    //
    // 真机计步器在停步/踱步时**不停表**：2026-12 设备的步频图全程最低
    // 102.7 步/分。第四代「停步步频随速度归零」是 2026-10 设备口径，
    // 在新设备上造出真机没有的 42 步/分穿帮。模板直接携带真机的步频
    // 节奏（103~218，含停步期间），步幅由等式吸收速度与步频的差。
    // 步频随 k 缩放（clamp 0.72~1.55）：目标配速远偏时步频跟着偏，
    // 保持 v = cadence/60 × stride 在步幅界内可解。
    let mut cadences = if super::replay::replay_enabled() {
        let mut t_acc = 0.0f64;
        let targets: Vec<f64> = dts
            .iter()
            .map(|&dt| {
                let mid = t_acc + dt * 0.5;
                t_acc += dt;
                super::replay::cadence_target_at(&replay_ctx, mid)
            })
            .collect();
        ou_cadence_series(
            &targets,
            &dts,
            p.seed.wrapping_add(1),
            // θ=0.12（相关时间 ≈8s）：模板是 55 秒桶级的中值曲线，逐 10s
            // 桶需要一层惯性抖动；σ=6 → 稳态 sd ≈ 15，桶级呈现真机
            // 「步频柱 103~160 一带摆动」的有机形态，而不退化成白噪声。
            0.12,
            6.0,
            // 下限 100：真机最低 102.7，OU 噪声只在边界轻触；上限 225。
            100.0,
            225.0,
        )
    } else {
        let mut cad_targets = Vec::with_capacity(speeds.len());
        let mut elapsed_km = 0.0f64;
        for (i, &v) in speeds.iter().enumerate() {
            if i > 0 {
                elapsed_km += v * dts[i - 1] / 1000.0;
            }
            let fat = fatigue_from_km(elapsed_km);
            let target_v = v;
            let mut cad_target = super::biomech::gait(target_v, fat).cadence;
            if v < 0.2 {
                cad_target *= (v / 0.2).max(0.0);
            }
            cad_targets.push(cad_target);
        }
        ou_cadence_series(
            &cad_targets,
            &dts,
            p.seed.wrapping_add(1),
            0.07,
            5.2,
            15.0,
            220.0,
        )
    };

    // ②.5 步频—步幅联动：先把步幅拉回物理界，再反推步频（保持速度不变）。
    //
    // 低速踱步点（v≈0.4~0.9）上模板步频 121+ 反解出的步幅不足 0.25m，
    // 直接对步幅做 clamp 会把 `v = 步频/60 × 步幅` 掰断：校验的「步态
    // 不自洽」是均值口径，逐点误差会被平均掩盖，但 App 上步幅/步频
    // 对不上。这里改成**降步频**（v 不变），真机停步段最低步频 102.7
    // 正对应 0.25~0.26m 的碎步。高速端（步频噪声掉到 95 而速度 5~6 m/s）
    // 则升步频。两端都在 [95, 225] 内：v×60/0.25 ≥ 96、v×60/1.70 ≤ 222.4。
    for i in 0..cadences.len() {
        let v = speeds[i];
        if cadences[i] <= 0.0 || v <= 0.0 {
            continue;
        }
        let st = v * 60.0 / cadences[i];
        if st < STRIDE_MIN_M {
            cadences[i] = v * 60.0 / STRIDE_MIN_M;
        } else if st > STRIDE_MAX_M {
            cadences[i] = v * 60.0 / STRIDE_MAX_M;
        }
    }

    // ③ 步幅：由等式反解，保证 v = cadence/60 * stride 成立
    let mut strides = Vec::with_capacity(speeds.len());
    for i in 0..speeds.len() {
        let st = if cadences[i] > 0.0 {
            speeds[i] * 60.0 / cadences[i]
        } else {
            1.0
        };
        // 经过 ②.5 后 st 已落在 [STRIDE_MIN_M, STRIDE_MAX_M]，clamp 只作兜底。
        strides.push(st.clamp(STRIDE_MIN_M, STRIDE_MAX_M));
    }

    // ④ 逐段步数，累加得总步数
    let mut steps_f = Vec::with_capacity(dts.len());
    for (i, &dt) in dts.iter().enumerate() {
        let cad = cadences.get(i).copied().unwrap_or(150.0);
        steps_f.push(cad * dt / 60.0);
    }
    let model_steps: f64 = steps_f.iter().sum();

    // ⑤ 与目标步数对齐（缩放步频权重，不改速度）
    let total_steps = match p.target_steps {
        Some(t) if t > 0 => {
            let k = f64::from(t) / model_steps.max(1e-9);
            for s in &mut steps_f {
                *s *= k;
            }
            for c in &mut cadences {
                *c *= k;
            }
            let _ = &steps_f;
            // 步频变了，步幅必须跟着重算——否则步频×步幅推不出真实速度，
            // 服务端一除就发现三组数据互相矛盾。
            for i in 0..strides.len() {
                strides[i] = if cadences[i] > 0.0 {
                    (speeds[i] * 60.0 / cadences[i]).clamp(STRIDE_MIN_M, STRIDE_MAX_M)
                } else {
                    strides[i]
                };
            }
            t
        }
        _ => model_steps.round().max(1.0) as i32,
    };

    // ⑥ 分桶
    let sb = speed_buckets(points, p.start_ms, p.total_sec);
    let times: Vec<i64> = points.iter().map(|p| p.2).collect();
    let step_buckets = distribute_steps(&sb, &times, &cadences, total_steps);

    let avg_cadence = if p.total_sec > 0 {
        f64::from(total_steps) * 60.0 / p.total_sec as f64
    } else {
        0.0
    };

    Ok(SimResult {
        speeds,
        cadences,
        strides,
        total_steps,
        avg_cadence,
        speed_buckets: sb,
        step_buckets,
        actual_length_m: total_len,
    })
}

/// 把步频按时间积分到 10 秒桶。
///
/// **不能用「每段步数累加」**。段长由轨迹采样决定（本项目 5m 一段 ≈1.8s），
/// 与 10s 桶宽不成整数倍，每桶段数在 5 和 6 之间交替，步数于是出现
/// 27,33,28,35,29,35 这种高低振荡——一阶自相关 -0.674，比白噪声还假。
///
/// 正确做法：把步频看作时间上的连续函数（分段线性插值），对每个桶的
/// `[begin, end)` 区间做梯形积分，得到该桶的真实步数。
/// 这样每桶都是完整的 10 秒，不存在段数偏差。
fn distribute_steps(
    sb: &[SpeedBucket],
    times: &[i64],
    cadences: &[f64],
    total_steps: i32,
) -> Vec<StepBucket> {
    let n = sb.len().max(1);
    let mut acc = vec![0f64; n];

    if times.len() >= 2 && cadences.len() >= 2 {
        for (i, b) in sb.iter().enumerate() {
            acc[i] = integrate_cadence(times, cadences, b.begin_time, b.end_time);
        }
    } else if n > 0 {
        acc[0] = f64::from(total_steps);
    }

    // 归一化到目标总步数
    let sum: f64 = acc.iter().sum();
    if sum > 0.0 && total_steps > 0 {
        let k = f64::from(total_steps) / sum;
        for a in &mut acc {
            *a *= k;
        }
    }

    // 步幅口径护栏：App 的步幅曲线 = 桶位移 ÷ 桶步数。病态桶（位移趋零
    // 而步数照常积分）的隐含步幅会掉到厘米级——真机从未出现这种值。
    // 注意**起步压缩段不在此列**：真机起步 86 秒也只走 18.4m（GPS 未锁定
    // 位移被过滤），起步桶的隐含步幅本来就是厘米级，是真机同款形态，
    // 不能「修」。所以只拦位移 < 1m（真正站着不动）的桶：隐含步幅低于
    // 0.30m 时按 位移/0.30 封顶，削掉的步数按余量摊给其余桶；摊派只搬家
    // 不改总数，Σ 仍然精确等于 total_steps。
    const STRIDE_FLOOR_M: f64 = 0.30;
    const STILL_BUCKET_M: f64 = 1.0;
    let dist_of = |i: usize| sb.get(i).map(|b| b.distance.max(0.0)).unwrap_or(0.0);
    let cap_of = |i: usize| {
        let d = dist_of(i);
        if d < STILL_BUCKET_M {
            d / STRIDE_FLOOR_M
        } else {
            f64::INFINITY
        }
    };
    for _pass in 0..8 {
        let mut excess = 0.0f64;
        let mut headroom_sum = 0.0f64;
        for (i, a) in acc.iter().enumerate() {
            let cap = cap_of(i);
            if *a > cap {
                excess += *a - cap;
            } else if cap.is_finite() {
                headroom_sum += cap - *a;
            }
        }
        if excess <= 1e-9 || headroom_sum <= 1e-9 {
            break;
        }
        for (i, a) in acc.iter_mut().enumerate() {
            let cap = cap_of(i);
            if *a > cap {
                *a = cap;
            } else if cap.is_finite() {
                *a += excess * (cap - *a) / headroom_sum;
            }
        }
    }
    // 浮点累加的 1e-9 级漂移以 total_steps 为准再归一一次
    // （摊派本身守恒，这一步通常是无操作）。
    let sum2: f64 = acc.iter().sum();
    if sum2 > 0.0 && total_steps > 0 {
        let k = f64::from(total_steps) / sum2;
        for a in &mut acc {
            *a *= k;
        }
    }

    // 最大余数法取整，保证总和精确
    let mut counts: Vec<i32> = acc.iter().map(|x| x.floor().max(0.0) as i32).collect();
    let mut need = total_steps - counts.iter().sum::<i32>();
    if need > 0 {
        let mut rem: Vec<(f64, usize)> = acc
            .iter()
            .enumerate()
            .map(|(i, &x)| (x - x.floor(), i))
            .collect();
        rem.sort_by(|a, b| b.0.partial_cmp(&a.0).unwrap_or(std::cmp::Ordering::Equal));
        for (_, i) in rem {
            if need <= 0 {
                break;
            }
            counts[i] += 1;
            need -= 1;
        }
    } else if need < 0 {
        while need < 0 {
            let idx = (0..n).max_by_key(|&i| counts[i]).unwrap_or(0);
            if counts[idx] == 0 {
                break;
            }
            counts[idx] -= 1;
            need += 1;
        }
    }

    sb.iter()
        .enumerate()
        .map(|(i, b)| {
            let steps = counts[i].max(0);
            StepBucket {
                steps_num: steps,
                begin_time: b.begin_time,
                end_time: b.end_time,
                flag: b.flag,
                id: 0,
                // diff 三件套：真机每桶恒为这三个常量（581 个桶实测无一例外）。
                // 早先算桶内三段差值想造「波动」，方向和真机相反。
                max_diff: 0,
                min_diff: 1000,
                avg_diff: 0,
                state: 0,
                queue_num: 0,
            }
        })
        .collect()
}

/// 对 `[begin, end)` 区间积分步频（步/分），返回步数。
///
/// 线性插值 + 梯形法，端点精确落在区间边界上。
#[expect(
    clippy::unwrap_used,
    reason = "non-empty is guaranteed by the guard above"
)]
fn integrate_cadence(times: &[i64], cadences: &[f64], begin: i64, end: i64) -> f64 {
    if end <= begin || times.len() < 2 {
        return 0.0;
    }
    let cad_at = |t: f64| -> f64 {
        // 找 t 所在的段，线性插值
        if t <= times[0] as f64 {
            return cadences.first().copied().unwrap_or(150.0);
        }
        if t >= *times.last().unwrap() as f64 {
            return cadences.last().copied().unwrap_or(150.0);
        }
        let mut lo = 0usize;
        let mut hi = times.len() - 1;
        while hi - lo > 1 {
            let mid = usize::midpoint(lo, hi);
            if times[mid] as f64 <= t {
                lo = mid;
            } else {
                hi = mid;
            }
        }
        // cadences 比 times 少一个（它描述的是「段」，times 描述的是「点」），
        // 末端索引要安全取，否则桶覆盖到最后一段时会越界。
        let c_at = |i: usize| -> f64 {
            cadences
                .get(i)
                .copied()
                .or_else(|| cadences.last().copied())
                .unwrap_or(150.0)
        };
        let t0 = times[lo] as f64;
        let t1 = times[hi] as f64;
        if t1 <= t0 {
            return c_at(lo);
        }
        let w = (t - t0) / (t1 - t0);
        c_at(lo) * (1.0 - w) + c_at(hi) * w
    };

    // 梯形法：在桶内按 1 秒细分
    let step = 1000.0; // 毫秒
    let mut area = 0.0;
    let mut t = begin as f64;
    let endf = end as f64;
    while t < endf {
        let t2 = (t + step).min(endf);
        let dt = (t2 - t) / 1000.0;
        area += f64::midpoint(cad_at(t), cad_at(t2)) * dt;
        t = t2;
    }
    area / 60.0
}

/// 由轨迹几何 + 目标时长反推带时间戳的轨迹。
///
/// **这一步是必须的**。早先的实现拿到的是「等距点位 + 等距时间戳」，
/// 于是逐段速度恒定（因为 d/dt 不变），但报文里的 `speedPerTenSec`
/// 却有起伏——两者放在一起就是自相矛盾的数据。
///
/// 正确关系：`dt_i = d_i / v_i`。速度快的段用时短，累计出来的时间戳
/// 才会与速度序列一致。
#[must_use]
pub fn retime(
    points: &[(f64, f64)],
    total_sec: i64,
    start_ms: i64,
    seed: u64,
    kin: &KinParams,
    v_floor: f64,
    v_ceil: f64,
) -> (Vec<i64>, Vec<f64>, i64) {
    let n = points.len();
    if n < 2 {
        return (Vec::new(), Vec::new(), 0);
    }
    // 段距离
    let mut d_seg = Vec::with_capacity(n - 1);
    for i in 1..n {
        d_seg.push(distance(points[i - 1], points[i]));
    }
    let total_len: f64 = d_seg.iter().sum();
    if total_len <= 0.0 {
        return (Vec::new(), Vec::new(), 0);
    }

    // 先用平均速度生成剖面（时间参数化用均匀 dt 近似）
    let dt_avg = total_sec as f64 / (n - 1) as f64;
    let dts0 = vec![dt_avg; n - 1];
    let v0 = total_len / total_sec.max(1) as f64;
    let speeds = pace_profile(
        points, v0, &dts0, total_len, seed, kin, v_floor, v_ceil, 1.0,
    );

    // 由速度反推每段用时，并用最大余数法分配，保证总时长精确。
    //
    // 早先的写法是先算浮点用时再四舍五入，然后试图"末点对齐"——但缩放会
    // 制造相等时间戳，递增修正把末点推过目标，自检直接判 TRACK_STOP。
    // 用权重 + 最大余数法，Σdt 从构造上就等于目标，不存在累积误差。
    let want_total = total_sec * 1000;
    let mut w = Vec::with_capacity(n - 1);
    for (i, &seg) in d_seg.iter().take(n - 1).enumerate() {
        let v = speeds.get(i).copied().unwrap_or(v0).max(1e-3);
        w.push(seg / v * 1000.0); // 毫秒
    }
    let wsum: f64 = w.iter().sum();
    let dts_ms: Vec<i64> = if wsum > 0.0 {
        // 每段至少 1 秒，不是 1ms。
        //
        // 报文的 totalTime 字段单位是**秒**（`(time_ms - start_ms) / 1000`），
        // 毫秒精度在报文里必然丢失。原来每段只保证 ≥1ms，慢速段落在同一秒
        // 里 → 反解后时间戳重复 → 自检 TRACK_TIME_ORDER 致命、服务端也会
        // 看到 0 时长段。这里直接按秒对齐。
        let min_seg = 1000i64;
        let usable = (want_total - (n as i64 - 1) * min_seg).max(0) as f64;
        let raw: Vec<f64> = w.iter().map(|x| usable * x / wsum).collect();
        let mut base: Vec<i64> = raw.iter().map(|x| x.floor().max(0.0) as i64).collect();
        let mut need = usable as i64 - base.iter().sum::<i64>();
        if need > 0 {
            let mut rem: Vec<(f64, usize)> = raw
                .iter()
                .enumerate()
                .map(|(i, &x)| (x - x.floor(), i))
                .collect();
            rem.sort_by(|a, b| b.0.partial_cmp(&a.0).unwrap_or(std::cmp::Ordering::Equal));
            for (_, idx) in rem {
                if need <= 0 {
                    break;
                }
                base[idx] += 1;
                need -= 1;
            }
        }
        base.iter().map(|x| x + min_seg).collect()
    } else {
        // 无权重时均分，同样保证每段 ≥1 秒
        let each = (want_total / (n as i64 - 1)).max(1000);
        vec![each; n - 1]
    };

    let mut times = Vec::with_capacity(n);
    let mut t = start_ms;
    times.push(t);
    for dt in &dts_ms {
        t += *dt;
        times.push(t);
    }

    (times, speeds, total_len as i64)
}

/// 校验合成结果的自洽性。
///
/// 服务端会做同样的检查，所以本地先过一遍，不合格就不提交。
#[must_use]
pub fn validate(r: &SimResult, p: &SimParams) -> Vec<String> {
    let mut errs = Vec::new();

    // 允许 5% 偏差：轨迹几何由 planner 决定，这里只检查两者没有严重脱节
    let tol = (p.total_distance_m * 0.05).max(20.0);
    if (r.actual_length_m - p.total_distance_m).abs() > tol {
        errs.push(format!(
            "里程偏离：实测 {:.1}m vs 目标 {:.0}m",
            r.actual_length_m, p.total_distance_m
        ));
    }

    if r.speed_buckets.len() != (p.total_sec as usize / 10).max(1) {
        errs.push(format!(
            "速度桶数量不符：{} 个，应为 {}",
            r.speed_buckets.len(),
            (p.total_sec as usize / 10).max(1)
        ));
    }

    let step_sum: i32 = r.step_buckets.iter().map(|b| b.steps_num).sum();
    if step_sum != r.total_steps {
        errs.push(format!("步数分桶和 {step_sum} ≠ 总数 {}", r.total_steps));
    }

    // 步频与速度必须自洽：avg_cadence/60 * avg_stride ≈ avg_speed
    if !r.speeds.is_empty() && !r.strides.is_empty() {
        let avg_v = r.speeds.iter().sum::<f64>() / r.speeds.len() as f64;
        // 逐点重建再平均，别拿「均值 × 均值」当重建值。
        //
        // 乘积的均值不等于均值的乘积——差多少正比于速度方差。早先
        // `mean(c)/60 * mean(s)` 在速度波动小时碰巧落在容差里，一旦把
        // OU 调到接近真机的平滑度（σ 变小、分布更集中）就翻红，报
        // 「2.706 vs 2.776」这种 2.5% 的假差。
        let n = r.cadences.len().min(r.strides.len());
        let recon = if n == 0 {
            0.0
        } else {
            r.cadences
                .iter()
                .zip(r.strides.iter())
                .take(n)
                .map(|(c, s)| c / 60.0 * s)
                .sum::<f64>()
                / n as f64
        };
        if (recon - avg_v).abs() > 0.05 {
            errs.push(format!(
                "步态不自洽：步频×步幅 推出 {recon:.3} m/s，实际 {avg_v:.3} m/s"
            ));
        }
    }

    errs
}

#[cfg(test)]
mod tests {
    use super::*;
    /// 慢速跑的步频跟随瞬时速度（2026-12 设备口径：步频柱 106~160 随速度
    /// 摆动），均值落在 gait(巡航) 一带，步幅由等式吸收剩余起伏。
    #[test]
    fn slow_run_cadence_follows_speed_and_stride_absorbs() {        // 12:00/km：118 个 4.91s 网格点（≈575s），每段 6.84m（≈800m），
        // 时间轴与里程、巡航速度互相自洽
        let n = 118;
        let pts: Vec<(f64, f64, i64)> = (0..n)
            .map(|i| {
                (
                    47.3801 + f64::from(i) * 6.84 / 111_320.0,
                    103.9502,
                    1_790_000_000_000 + (f64::from(i) * 4.91 * 1000.0) as i64,
                )
            })
            .collect();
        let sp = SimParams {
            total_distance_m: 800.0,
            total_sec: 575, // 巡航 ≈1.39 m/s（12:00/km）
            start_ms: 1_790_000_000_000,
            target_steps: None,
            seed: 7,
            ..Default::default()
        };
        let sim = simulate(&pts, &sp).expect("simulate");
        let mean_cad = sim.cadences.iter().sum::<f64>() / sim.cadences.len() as f64;
        assert!(
            (108.0..=126.0).contains(&mean_cad),
            "慢速跑平均步频 {mean_cad:.1} 应在 gait(1.39)=117 一带（2026-12 标定）"
        );
        let stride_mean = sim.strides.iter().sum::<f64>() / sim.strides.len() as f64;
        assert!(
            (0.62..=0.80).contains(&stride_mean),
            "慢速跑平均步幅 {stride_mean:.3} 应在 0.71 一带（2026-12 标定），不是 0.47"
        );
        // 步频序列的离散度：OU 惯性保留（θ=0.07），不退化成白噪声
        let sd = {
            let m = mean_cad;
            (sim.cadences.iter().map(|c| (c - m) * (c - m)).sum::<f64>()
                / sim.cadences.len() as f64)
                .sqrt()
        };
        assert!(
            sd < 25.0,
            "步频 sd {sd:.1} 过大：OU 惯性丢失，退化成白噪声"
        );
    }

    /// 端到端形态体检：真机模板回放的整体输出要落在真机图表统计量内。
    ///
    /// 用操场轨迹跑 2.49km / 24'35"（真机 2026-12-14 记录的参数），走
    /// `sample_by_time` → `simulate` 全链路，对照真机截图的数字：
    /// 配速均值 ±10%、踱步窗口（红刺来源）、步频 ≥95、桶级隐含步幅
    /// 不出厘米级穿帮。
    #[test]
    fn replay_end_to_end_matches_real_device_charts() {
        use super::super::buckets::speed_buckets;
        use super::super::geo::path_length;

        let total_m = 2490.0;
        let total_sec = 1475i64;
        let start_ms = 1_765_000_000_000i64;
        let spec = super::super::StadiumSpec::new(30.5, 104.0).with_lane(1);
        let lap = super::super::lap_length(1);
        let xy = super::super::stadium_track(&spec, total_m / lap, 5.0);
        let times = super::super::sample_times(total_sec, start_ms, super::super::SAMPLE_INTERVAL_SEC);
        let tps = super::super::sample_by_time(&xy, &times, start_ms as u64, &super::super::KinParams::default(), 1.0, 8.0, &[], &[]);
        assert!(tps.len() > 250, "采样点过少：{}", tps.len());
        let real_len = path_length(&tps.iter().map(|q| (q.lat, q.lon)).collect::<Vec<_>>());

        // 5s 采样点几何速度（speed 字段的来源）
        let step_v: Vec<f64> = tps
            .windows(2)
            .map(|w| {
                let dt = (w[1].time_ms - w[0].time_ms) as f64 / 1000.0;
                super::super::geo::distance((w[0].lat, w[0].lon), (w[1].lat, w[1].lon)) / dt
            })
            .collect();
        // 红刺：瞬时配速 > 15 min/km（v < 1.11 m/s）的采样点
        let spikes = step_v.iter().filter(|&&v| v < 1.11).count();
        assert!(spikes >= 10, "红刺过少（{spikes} 点 < 1.11 m/s）：停步/踱步窗口丢失");
        assert!(spikes <= 120, "红刺过多（{spikes}）：配速主体被吞掉");

        let pts3: Vec<(f64, f64, i64)> = tps.iter().map(|q| (q.lat, q.lon, q.time_ms)).collect();
        let sp = SimParams {
            total_distance_m: real_len,
            total_sec,
            start_ms,
            seed: start_ms as u64,
            ..Default::default()
        };
        let r = simulate(&pts3, &sp).unwrap();
        let errs = validate(&r, &sp);
        assert!(errs.is_empty(), "自洽性检查失败: {errs:?}");

        // 步频：真机 103~218，均值 129
        let cmin = r.cadences.iter().cloned().fold(f64::MAX, f64::min);
        let cmean = r.cadences.iter().sum::<f64>() / r.cadences.len() as f64;
        assert!(cmin >= 90.0, "逐点步频最低 {cmin:.1}，真机最低 102.7");
        assert!((110.0..=150.0).contains(&cmean), "平均步频 {cmean:.1} 偏离真机 129 太远");

        // 桶级隐含步幅（App 步幅图 = 桶位移 ÷ 桶步数）：真机 0.50~1.14m，
        // 起步压缩段除外
        let sb = speed_buckets(&pts3, start_ms, total_sec);
        let mut min_stride = f64::INFINITY;
        for (b, s) in r.step_buckets.iter().zip(sb.iter()).skip(40) {
            if b.steps_num > 3 {
                let stride = s.distance / f64::from(b.steps_num);
                min_stride = min_stride.min(stride);
            }
        }
        assert!(
            min_stride >= 0.28,
            "桶级隐含步幅 {min_stride:.3}m 掉进厘米级穿帮（真机最低 0.50）"
        );

        // 平均配速贴目标（±10%）
        let v_mean = r.speeds.iter().sum::<f64>() / r.speeds.len() as f64;
        let v0 = real_len / total_sec as f64;
        assert!(
            (v_mean - v0).abs() / v0 < 0.10,
            "平均速度 {v_mean:.3} vs 目标 {v0:.3} 偏差超 10%——k 标定失准"
        );
    }

    fn straight_track(n: usize, sec: i64) -> Vec<(f64, f64, i64)> {
        let step_t = sec * 1000 / (n as i64 - 1);
        (0..n)
            .map(|i| {
                let t = if i == n - 1 {
                    sec * 1000
                } else {
                    i as i64 * step_t
                };
                (30.5 + i as f64 * 4.5e-5, 104.0, 1_730_000_000_000 + t)
            })
            .collect()
    }

    fn params() -> SimParams {
        SimParams {
            total_distance_m: 2000.0,
            total_sec: 720,
            start_ms: 1_730_000_000_000,
            target_steps: None,
            ..Default::default()
        }
    }

    #[test]
    fn produces_self_consistent_stream() {
        let pts = straight_track(400, 720);
        let r = simulate(&pts, &params()).unwrap();
        assert_eq!(r.speeds.len(), pts.len() - 1);
        let errs = validate(&r, &params());
        assert!(errs.is_empty(), "自洽性检查失败: {errs:?}");
    }

    #[test]
    fn total_steps_is_physically_derived() {
        let pts = straight_track(400, 720);
        let r = simulate(&pts, &params()).unwrap();
        // 720s / 60 = 12 分钟，平均步频应落在 140~210
        assert!(
            (140.0..=215.0).contains(&r.avg_cadence),
            "平均步频 {:.1} 不合理",
            r.avg_cadence
        );
        // 12 分钟 × 170 步/分 ≈ 2040 步
        assert!(
            (1700..=2600).contains(&r.total_steps),
            "总步数 {} 不合理",
            r.total_steps
        );
    }

    #[test]
    fn target_steps_is_respected() {
        let pts = straight_track(400, 720);
        let mut p = params();
        p.target_steps = Some(2300);
        let r = simulate(&pts, &p).unwrap();
        assert_eq!(r.total_steps, 2300);
        let sum: i32 = r.step_buckets.iter().map(|b| b.steps_num).sum();
        assert_eq!(sum, 2300, "分桶和必须等于总数");
    }

    #[test]
    fn buckets_are_not_white_noise() {
        let pts = straight_track(400, 720);
        let r = simulate(&pts, &params()).unwrap();
        let counts: Vec<f64> = r
            .step_buckets
            .iter()
            .map(|b| f64::from(b.steps_num))
            .collect();

        // 用 lag-1 自相关判断时间相关性——这是唯一能区分「有惯性」和「白噪声」的量。
        // 相邻差值小并不代表有相关性：白噪声的相邻差也小（因为都围着均值转）。
        let r1 = crate::track::kinematics::lag1_autocorr(&counts);
        let bound = crate::track::kinematics::noise_upper_bound(counts.len());
        assert!(
            r1 > bound,
            "分桶步数 lag-1 自相关 {r1:.3} 未超过白噪声上界 {bound:.3}"
        );
    }

    /// 步数分桶之间不该完全独立，但也不该锁死（那会导致总步数对不上）。
    #[test]
    fn bucket_steps_sum_to_total() {
        let pts = straight_track(400, 720);
        let r = simulate(&pts, &params()).unwrap();
        let sum: i64 = r.step_buckets.iter().map(|b| i64::from(b.steps_num)).sum();
        assert_eq!(sum, i64::from(r.total_steps), "分桶步数之和必须等于总步数");
    }

    #[test]
    fn rejects_degenerate_input() {
        assert!(simulate(&[], &params()).is_err());
        let mut p = params();
        p.total_sec = 0;
        assert!(simulate(&straight_track(10, 100), &p).is_err());
    }

    /// 步幅口径护栏：步频桶的隐含步幅（桶位移 ÷ 桶步数）不得掉到厘米级。
    /// 步行深谷桶的隐含步幅 ~0.19m（真机慢走同款），起步压缩段厘米级
    /// 是真机同款形态不拦；只有病态桶（位移趋零、步数照常）会被封顶。
    #[test]
    fn step_bucket_implied_stride_has_floor() {
        let pts = straight_track(900, 2170); // 36 分钟 / ~4.5km
        let sp = SimParams {
            total_distance_m: 4490.0,
            total_sec: 2170,
            start_ms: 1_730_000_000_000,
            target_steps: None,
            seed: 11,
            kin: KinParams {
                walk_gain: 1.0,
                ..Default::default()
            },
            v_floor: 0.5,
            v_ceil: 6.0,
        };
        let r = simulate(&pts, &sp).unwrap();
        let mut min_stride = f64::INFINITY;
        for (b, sb) in r.step_buckets.iter().zip(r.speed_buckets.iter()).skip(34) {
            if b.steps_num > 3 {
                let s = sb.distance / f64::from(b.steps_num);
                min_stride = min_stride.min(s);
            }
        }
        assert!(
            min_stride >= 0.15,
            "起步窗口外最小隐含步幅 {min_stride:.3}m 低于 0.15，步幅图会出现异常尖刺"
        );
    }

    // ---- merged from former `mod time_precision_tests` ----

    /// 相邻采样点必须至少相隔 1 秒。
    ///
    /// 报文 totalTime 单位是秒，不足 1 秒的间隔反解后会把两个点压成同一
    /// 时刻——自检报 TRACK_TIME_ORDER，服务端看到 0 时长段。
    #[test]
    fn segments_are_at_least_one_second() {
        let n = 273;
        let pts: Vec<(f64, f64)> = (0..n)
            .map(|i| (31.2304 + i as f64 * 7.0 / 111_320.0, 101.4737))
            .collect();
        let (times, _, _) = retime(
            &pts,
            720,
            1_790_000_000_000,
            42,
            &KinParams::default(),
            1.39,
            8.33,
        );
        assert_eq!(times.len(), n);
        for w in times.windows(2) {
            let dt = w[1] - w[0];
            assert!(dt >= 1000, "间隔 {dt}ms < 1 秒，报文里会重复");
        }
        // 末点不能被推过总时长
        let span = (times[n - 1] - times[0]) / 1000;
        assert!((span - 720).abs() <= 2, "总时长 {span}s 偏离目标 720s");
    }

    /// 慢速段也要满足 1 秒下限（这条最容易破）。
    #[test]
    fn slow_segments_still_have_one_second() {
        let n = 400;
        let pts: Vec<(f64, f64)> = (0..n)
            .map(|i| (31.2304 + f64::from(i) * 5.0 / 111_320.0, 101.4737))
            .collect();
        // 2 公里跑 40 分钟 = 0.83 m/s，接近下限
        let (times, _, _) = retime(
            &pts,
            2400,
            1_790_000_000_000,
            7,
            &KinParams::default(),
            0.5,
            2.0,
        );
        for w in times.windows(2) {
            assert!(w[1] - w[0] >= 1000, "慢速段间隔不足 1 秒");
        }
    }
    /// 逐点自洽：`v = 步频/60 × 步幅` 每一点都成立（不是均值口径），
    /// 步频/步幅都在物理界内；跨多把 seed 打印真机对照统计。
    #[test]
    fn replay_pointwise_gait_identity_holds_across_seeds() {
        let total_m = 2490.0;
        let total_sec = 1475i64;
        let spec = super::super::StadiumSpec::new(30.5, 104.0).with_lane(1);
        let lap = super::super::lap_length(1);
        let xy = super::super::stadium_track(&spec, total_m / lap, 5.0);
        for off in 0..6i64 {
            let start_ms = 1_765_000_000_000 + off * 86_400_000;
            let seed = start_ms as u64;
            let times =
                super::super::sample_times(total_sec, start_ms, super::super::SAMPLE_INTERVAL_SEC);
            let tps = super::super::sample_by_time(
                &xy,
                &times,
                seed,
                &super::super::KinParams::default(),
                1.0,
                8.0,
                &[],
                &[],
            );
            let pts3: Vec<(f64, f64, i64)> =
                tps.iter().map(|q| (q.lat, q.lon, q.time_ms)).collect();
            let real_len =
                super::super::geo::path_length(&pts3.iter().map(|q| (q.0, q.1)).collect::<Vec<_>>());
            let sp = SimParams {
                total_distance_m: real_len,
                total_sec,
                start_ms,
                seed,
                ..Default::default()
            };
            let r = simulate(&pts3, &sp).unwrap();
            let errs = validate(&r, &sp);
            assert!(errs.is_empty(), "自洽性检查失败: {errs:?}");
            let mut max_eq = 0.0f64;
            for i in 0..r.speeds.len() {
                let c = r.cadences[i];
                let st = r.strides[i];
                assert!(
                    (95.0 - 1e-6..=225.0 + 1e-6).contains(&c),
                    "seed+{off} 第 {i} 点步频 {c:.2} 越界"
                );
                assert!(
                    (STRIDE_MIN_M - 1e-6..=STRIDE_MAX_M + 1e-6).contains(&st),
                    "seed+{off} 第 {i} 点步幅 {st:.3} 越界"
                );
                let recon = c / 60.0 * st;
                max_eq = max_eq.max((recon - r.speeds[i]).abs());
            }
            assert!(
                max_eq < 1e-6,
                "seed+{off} 逐点等式最大偏差 {max_eq:.3e} m/s（步频×步幅 ≠ 速度）"
            );
            let cmean = r.cadences.iter().sum::<f64>() / r.cadences.len() as f64;
            let cmin = r.cadences.iter().cloned().fold(f64::MAX, f64::min);
            let cmax = r.cadences.iter().cloned().fold(0.0, f64::max);
            let smin = r.strides.iter().cloned().fold(f64::MAX, f64::min);
            let smax = r.strides.iter().cloned().fold(0.0, f64::max);
            let red = r.speeds.iter().filter(|&&v| v < 1.11).count();
            let fast = r.speeds.iter().filter(|&&v| v > 3.2).count();
            println!(
                "[seed+{off}] 步频 均值{cmean:.1} [{cmin:.1},{cmax:.1}] 步幅 [{smin:.3},{smax:.3}] 红刺{red}/{} 快速段{fast} 总步数{}",
                r.speeds.len(),
                r.total_steps
            );
        }
    }

}
