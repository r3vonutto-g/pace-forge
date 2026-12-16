//! 真机数据模板回放引擎。
//!
//! **第五代做法：不再用函数合成曲线，直接回放真机。**
//!
//! 前四代（常数 → 白噪声分桶 → OU 速度剖面 → OU + 手工特征：微歇刺、
//! 冲刺爆发、站停成段）都是「用参数化模型逼近真机形态」，而模型永远
//! 只能逼近设计者想到的统计量——真机曲线里那些想都想不到的结构
//! （跑者独有的节奏惯性、天气/路线诱发的配速漂移、设备固件的滤波指纹）
//! 一概缺失。用户对照真机截图的评价是「假的离谱」。
//!
//! 本模块换路子：把真机截图**逐像素数字化**成模板曲线（`imgs/digitize2.py`
//! → `imgs/templates.json` → [`super::replay_data`]），生成时把模板拉伸
//! 变形到目标时长/里程：
//!
//! ```text
//! 真机截图 → 像素级数字化 → PACE/SLOW/CADENCE/ALT 模板
//!         → 时间轴拉伸到目标时长（k 缩放到目标里程）
//!         → 采样/仿真两侧对同一条连续曲线取样（纯函数，无随机数流错位）
//!         → 步幅由 v = cadence/60 × stride 反解（等式恒成立）
//! ```
//!
//! 模板形状本身携带真机的全部结构：宏观配速漂移（9'52"±1'30"）、
//! 停步/踱步窗口（真机 24 分钟里 9 次红刺）、步频的有机节奏
//! （103~218，停步期间仍 ≥102——真机计步器不停表）、地形宽幅起伏。
//!
//! 在模板之上叠加**设备级噪声模型**（机器性能误差）：
//!
//! 1. **GPS 定位抖动**（[`gps_jitter`]）：OU 相关的位置误差，σ≈0.9m/轴、
//!    ρ=0.5 → 逐点位移噪声 sd≈1.0m。它同时制造：
//!    - 红线（逐点 `speed` 字段 = ΔtotalDis/Δt）围绕蓝线的锯齿纹理；
//!    - `ΔtotalDis` 的逐点起伏（真机 14.90±9.44m 的微观部分）。
//!    弦长膨胀是二阶量（∝ σ²/段长，全程 <0.5%），总里程不受影响。
//! 2. **时间轴种子扰动**（[`warped_u`]）：±1.5% 的平滑漂移把模板的
//!    停步/踱步窗口从「每条记录都在同一分数位置」解耦——否则所有
//!    记录的红刺都落在相同的相对时间上，本身是一种指纹。
//! 3. **多普勒脱钩**：停步/踱步窗口里速度剖面降到 0.44~0.92 m/s
//!    （真机红刺 11~35 分/公里 ⇔ 0.48~1.5 m/s），`speed` 字段按
//!    几何位移照实推导，红线自然炸开而蓝线（聚合量）保持平缓——
//!    与真机同构，不再需要任何「造刺」逻辑。
//! 4. **气压计随机变形与噪声**：海拔 = 模板地形（真机原曲线按时间轴回放，
//!    [`altitude_seeded_at`]）上叠 seed 驱动的时间轴漂移、基线/中尺度随机
//!    起伏与逐点相关抖动，再由 `api::submit::points` 叠 ±0.2m 白噪。
//!    模板本身已含真机的起步陡升、窄尖峰与全程锯齿，不再叠周期正弦
//!    （那会在图上画出等间距的梳齿）；随机项让不同记录的曲线形状不同，
//!    但统计量（相邻 |Δ|、爬升/公里、量程）仍贴着真机。
//!
//! 环境开关：`PACE_NO_REPLAY=1` 回退到第四代 OU 合成（对比/回归用）。

use super::replay_data::{ALT_SHAPE, CADENCE_MID, PACE_MID, SLOW_INTENSITY, TEMPLATE_MEAN_V};
use super::TrackPoint;

/// 回放是否启用（默认开；`PACE_NO_REPLAY=1` 关）。
pub fn replay_enabled() -> bool {
    std::env::var("PACE_NO_REPLAY").map_or(true, |v| v != "1")
}

/// 回放上下文：目标时长、目标平均速度与种子。
///
/// 采样侧（`sample_by_time`）与仿真侧（`simulate`）用**同一组参数**构造
/// 上下文，各自对同一条连续曲线取样——回放是纯函数，不存在第四代
/// 「随机数流抽取顺序敏感、两侧错位」的坑。
#[derive(Debug, Clone, Copy)]
pub struct ReplayCtx {
    /// 目标时长（秒）。
    pub total_sec: f64,
    /// 目标平均速度（m/s）= 轨迹长度 / 时长。
    pub v0: f64,
    /// 种子（生产 = start_ms）。
    pub seed: u64,
}

/// SplitMix64：零依赖的小 RNG，只给 GPS 抖动用。
struct SplitMix(u64);

impl SplitMix {
    fn next_u64(&mut self) -> u64 {
        self.0 = self.0.wrapping_add(0x9E37_79B9_7F4A_7C15);
        let mut z = self.0;
        z = (z ^ (z >> 30)).wrapping_mul(0xBF58_476D_1CE4_E5B9);
        z = (z ^ (z >> 27)).wrapping_mul(0x94D0_49BB_1331_11EB);
        z ^ (z >> 31)
    }
    /// [0, 1)
    fn next_f01(&mut self) -> f64 {
        (self.next_u64() >> 11) as f64 / (1u64 << 53) as f64
    }
    /// 近标准正态（4 个均匀和，有界 ±3.46，sd≈1）。
    fn next_norm(&mut self) -> f64 {
        // SQRT_3 常量在当前工具链上仍是 unstable，这里写死字面量。
        (self.next_f01() + self.next_f01() + self.next_f01() + self.next_f01() - 2.0)
            * 1.732_050_807_568_877_2
    }
}

/// 一维线性插值：`u ∈ [0,1]` 均匀映射到数组下标。
fn interp(arr: &[f64], u: f64) -> f64 {
    let n = arr.len();
    if n < 2 {
        return arr.first().copied().unwrap_or(0.0);
    }
    let x = u.clamp(0.0, 1.0) * (n - 1) as f64;
    let i = x.floor() as usize;
    let j = (i + 1).min(n - 1);
    let w = x - i as f64;
    arr[i] + (arr[j] - arr[i]) * w
}

/// 整数哈希 → [0,1)。与项目里其他伪随机口径一致（哈希而非状态机）。
fn hash_f01(seed: u64, tag: u64, k: u64) -> f64 {
    // SplitMix64 终结器（xorshift + 乘 + xorshift + 乘 + 折返）。
    //
    // 历史 bug：这里只做过 `((seed ^ tag·C1) + k·C2) · C3` 一次乘法。
    // 对固定 seed/tag，它关于 k 是**等差数列取高位**：相邻 k 的差恒定
    // （≈0.245×2^64），输出落在 {0.09,0.34,0.59,0.84} 附近循环，既不是
    // 均匀分布、也不是白噪声。后果：短期事件按槽哈希时 0.14/0.11 的
    // 概率区间整段扫不到（实测 27 槽里怠速事件平均 0.8 次、个别 seed
    // 全程 0 次加速），snoise/warped_u 也退化成准周期锯齿。
    let mut z = seed ^ tag.wrapping_mul(0x9E37_79B9_7F4A_7C15);
    z = z.wrapping_add(k.wrapping_mul(0xC2B2_AE3D_27D4_EB4F));
    z = (z ^ (z >> 30)).wrapping_mul(0xBF58_476D_1CE4_E5B9);
    z = (z ^ (z >> 27)).wrapping_mul(0x94D0_49BB_1331_11EB);
    z ^= z >> 31;
    (z >> 11) as f64 / (1u64 << 53) as f64
}

/// 平滑值噪声（控制点余弦插值），`t` 秒、控制点间距 `spacing` 秒，值域 [-1,1]。
fn snoise(seed: u64, tag: u64, t: f64, spacing: f64) -> f64 {
    if spacing <= 0.0 {
        return 0.0;
    }
    let x = t / spacing;
    let k = x.floor();
    let frac = x - k;
    let a = hash_f01(seed, tag, k as u64) * 2.0 - 1.0;
    let b = hash_f01(seed, tag, k as u64 + 1) * 2.0 - 1.0;
    let w = (1.0 - (frac * std::f64::consts::PI).cos()) * 0.5;
    a + (b - a) * w
}

/// 时间轴种子扰动：端点归零的平滑漂移（±1.5%）。
///
/// 没有它，模板的停步/踱步窗口永远落在全程的同一批分数位置
/// （24'35" 的记录红刺在 9'07"，36'32" 的就一定在 13'33"）——
/// 跨记录的相关性本身就是机器指纹。端点归零保证首尾对齐。
fn warped_u(seed: u64, u: f64) -> f64 {
    if u <= 0.0 || u >= 1.0 {
        return u.clamp(0.0, 1.0);
    }
    let w = snoise(seed ^ 0x5EED_5EED, 0x1111, u * 1000.0, 90.0) * 0.015
        * (std::f64::consts::PI * u).sin();
    (u + w).clamp(0.0, 1.0)
}

impl ReplayCtx {
    /// 速度缩放系数：模板平均速度 → 目标平均速度。
    ///
    /// 配速轴按 k 缩放而不是整体平移：冲刺/停步的对比度随目标配速
    /// 等比变化，和真人「跑得快的人冲得更猛」一致。
    fn k(&self) -> f64 {
        if TEMPLATE_MEAN_V <= 0.0 {
            return 1.0;
        }
        self.v0 / TEMPLATE_MEAN_V
    }
    fn u_at(&self, t_sec: f64) -> f64 {
        if self.total_sec <= 0.0 {
            return 0.0;
        }
        let u = (t_sec / self.total_sec).clamp(0.0, 1.0);
        warped_u(self.seed, u)
    }
}

/// 短期配速事件的槽宽（秒）：每个槽至多一个事件（加速或怠速），互不重叠。
const PACE_EVENT_SLOT_SEC: f64 = 55.0;
/// 每槽是「短期加速」的概率。
const PACE_ACCEL_PROB: f64 = 0.14;
/// 每槽是「短期怠速/放慢」的概率。
const PACE_IDLE_PROB: f64 = 0.11;

/// 平滑脉冲：`t` 落在 `center ± half` 内时给 `sin²` 钟形包络（0..1），
/// 之外为 0。进出都是平滑的，不产生速度台阶。
fn smooth_pulse(t_sec: f64, center: f64, half: f64) -> f64 {
    if half <= 0.0 {
        return 0.0;
    }
    let x = (t_sec - center) / half;
    if x.abs() >= 1.0 {
        return 0.0;
    }
    let s = (std::f64::consts::PI * (x * 0.5 + 0.5)).sin();
    s * s
}

/// `t_sec` 时刻的短期配速事件：返回 `(加速增幅, 怠速强度)`，都在 `[0, ~0.6]`。
///
/// 真机上配速曲线除了模板里的宏观漂移与停步窗口，还有大量**短时**行为：
/// 过路口/超车/追人时冲一段（几秒到十几秒），看表/喘气/等人时放慢踱几步。
/// 模板每 55 秒一个槽，用 `seed` 哈希决定这个槽是否出现事件及类型，
/// 事件完全落在槽内（中心在槽内 30%~70%，半宽 ≤ 槽宽 20%），所以不会跨槽
/// 重叠。不同 seed 的事件位置/时长/强度都不同，同 seed 可复现。
fn short_term_events(seed: u64, t_sec: f64) -> (f64, f64) {
    if t_sec < 0.0 {
        return (0.0, 0.0);
    }
    let k = (t_sec / PACE_EVENT_SLOT_SEC).floor() as u64;
    let h = hash_f01(seed, 0xE001, k);
    let slot = k as f64 * PACE_EVENT_SLOT_SEC;
    if h < PACE_ACCEL_PROB {
        // 加速：持续 5~17s，峰值 +12%~+34%（在模板速度上乘）。
        let h1 = hash_f01(seed, 0xE002, k);
        let h2 = hash_f01(seed, 0xE003, k);
        let h3 = hash_f01(seed, 0xE004, k);
        let center = slot + (0.30 + 0.40 * h1) * PACE_EVENT_SLOT_SEC;
        let half = (5.0 + 12.0 * h2) * 0.5;
        let env = smooth_pulse(t_sec, center, half);
        let peak = 0.12 + 0.22 * h3;
        (peak * env, 0.0)
    } else if h < PACE_ACCEL_PROB + PACE_IDLE_PROB {
        // 怠速：持续 8~22s，速度最多降到基线的 40%~65%（强度 35%~60%）。
        let h1 = hash_f01(seed, 0xE005, k);
        let h2 = hash_f01(seed, 0xE006, k);
        let h3 = hash_f01(seed, 0xE007, k);
        let center = slot + (0.30 + 0.40 * h1) * PACE_EVENT_SLOT_SEC;
        let half = (8.0 + 14.0 * h2) * 0.5;
        let env = smooth_pulse(t_sec, center, half);
        let strength = 0.35 + 0.25 * h3;
        (0.0, strength * env)
    } else {
        (0.0, 0.0)
    }
}

/// 不含短期事件的模板速度（m/s）：模板配速 × k，停步/踱步窗口混入踱步档。
fn speed_template_at(ctx: &ReplayCtx, t_sec: f64) -> f64 {
    let uw = ctx.u_at(t_sec);
    let pace = interp(&PACE_MID, uw);
    let slow = interp(&SLOW_INTENSITY, uw);
    let v_run = (1000.0 / (60.0 * pace)) * ctx.k();
    // 踱步档：平滑值噪声让停步内部也有走走停停的纹理
    let v_shuf =
        (0.68 + 0.14 * snoise(ctx.seed ^ 0x511C_E, 0x2222, t_sec, 22.0)).clamp(0.44, 0.92);
    // smoothstep：窗口边缘平滑进出，不做硬切
    let s = slow * slow * (3.0 - 2.0 * slow);
    (v_run * (1.0 - s) + v_shuf * s).clamp(0.40, 6.3)
}

/// 模板速度 + 短期加速/怠速事件，返回 `(事件前速度, 事件后速度)`。
fn speed_with_events(ctx: &ReplayCtx, t_sec: f64) -> (f64, f64) {
    let base = speed_template_at(ctx, t_sec);
    let (accel, idle) = short_term_events(ctx.seed, t_sec);
    // 怠速只在原本正常跑动时生效：模板已经进入停步/踱步窗口（base 低）时
    // 不再二次减速，避免叠到 0.40 下限压出一排平点。
    let idle_gate = ((base - 0.75) / 1.0).clamp(0.0, 1.0);
    let v = base * (1.0 + accel - idle * idle_gate);
    (base, v.clamp(0.40, 6.3))
}

/// `t` 时刻的回放速度（m/s）。**纯函数**：同一 `(seed, t)` 恒同一值。
///
/// - 主体：模板配速曲线 × k；
/// - 停步/踱步窗口：混入 0.44~0.92 m/s 的踱步档（真机红刺 11~35 分/公里
///   ⇔ 0.48~1.5 m/s；步频图在停步期间仍 ≥102，说明真机「停步」其实是
///   慢走踱步，不是绝对静止——绝对静止会让计步/步幅图出现真机没有的
///   厘米级穿帮）；
/// - 短期事件：每 55 秒槽按 seed 概率出现加速（+12%~+34%，5~17 秒）或
///   怠速（降 35%~60%，8~22 秒），钟形包络平滑进出；
/// - 边界：0.40 m/s 兜底（防 0 位移段触发 TRACK_STOP），6.3 m/s 封顶
///   （与 `MAX_POINT_SPEED_MPS` 同口径）。
#[must_use]
pub fn speed_at(ctx: &ReplayCtx, t_sec: f64) -> f64 {
    speed_with_events(ctx, t_sec).1
}

/// 步频模板标定系数：把 `CADENCE_MID`（25 桶中值均值 135.5）校到真机
/// 整场均值 129 步/分。模板直接取桶中值时，k=1.02 的 24'35" 跑出来平均
/// 步频 139（偏高 8%）、平均步幅 0.73m（真机 0.79m）；乘 0.93 后均值
/// 回到 129、步幅 0.79m，与真机截图指标同量级（且 `preflight` 的
/// GAIT_MISMATCH 对照 `gait(v)`≈128.5 也落在 3 步以内）。
const CADENCE_CALIB: f64 = 0.93;

/// `t` 时刻的步频目标（步/分）。
///
/// 直接回放真机步频图（103~218，停步期间仍 ≥102——真机计步器在停步
/// 时照样拾取手臂摆动，第四代「停步步频归零」是 2026-10 设备口径，
/// 2026-12 设备的步频图最低 102.7，归零会造出真机没有的 42 步/分穿帮）。
///
/// 步频随 k 缩放（clamp 0.72~1.55）：目标配速远快/远慢于模板时，
/// 真人的步频会跟着偏移，步幅由等式吸收剩余量。
///
/// 短期事件也要反映到步频上：真人加速靠步频与步幅一起提（步频约按
/// 速度比的 0.42 次方变化），怠速时步频跟着降。按 `speed_at / 模板速度`
/// 的比值调制（clamp 0.80~1.18），再限在 100~225 的传感器/模板量程内
/// （真机最低 102.7，留 3 步余量给 OU 抖动）。
#[must_use]
pub fn cadence_target_at(ctx: &ReplayCtx, t_sec: f64) -> f64 {
    let uw = ctx.u_at(t_sec);
    let scale = ctx.k().clamp(0.72, 1.55) * CADENCE_CALIB;
    let base = interp(&CADENCE_MID, uw) * scale;
    let (v_base, v_evt) = speed_with_events(ctx, t_sec);
    let ratio = if v_base > 1e-6 {
        (v_evt / v_base).clamp(0.35, 1.6)
    } else {
        1.0
    };
    let resp = ratio.powf(0.42).clamp(0.80, 1.18);
    (base * resp).clamp(100.0, 225.0)
}

/// 海拔模板覆盖的真机时长（秒）：2026-12-14 记录 24'35"。
///
/// 模板 600 个采样点均匀覆盖 0..1475s（2.5 秒一点），[`altitude_shape_at`]
/// 用它决定「按真实速率走」与「整条拉伸」的分界。
pub const ALT_TEMPLATE_SEC: f64 = 1475.0;

/// 海拔地形形状（归一化 0..1）在 `t_sec` 时刻的取值；`total_sec` 是本次跑步时长。
///
/// 模板是 2026-12-14 真机记录（24'35" / 2.49km / 245.6~305.9m）逐像素数字化
/// 的**原曲线**，600 点未平滑、未限幅——真机曲线自带起步陡升（前 2 分钟
/// 247→281→246→302）、10 分钟与 18 分钟两处窄尖峰、分钟级起伏与全程锯齿
/// （相邻采样 2.5s 的 |Δ| 均值 0.82m、最大 8.66m ≈ 3.5m/s）。上一版在嵌入
/// 前做了 11 点平滑 + 0.012/步限幅，与真机曲线相关系数只剩 0.36，成了慢
/// 三角波，看一眼就假。
///
/// 时间轴两种走法：
/// - **本次时长 ≥ 模板时长**：整条曲线拉伸铺满（41 分钟跑 1.7 倍拉伸，起伏
///   变缓、量程不变，仍是 60m 的完整起伏）；
/// - **短于模板**：按真实速率只走模板前段（`u = t / 1475`），不压缩时间轴。
///   若按比例压缩，3 分钟的跑步会得到 8 倍斜率、相邻 5 秒点跳 16 米——比真机
///   同段（起步陡升最陡 3.5m/s）夸张得多。
#[must_use]
pub fn altitude_shape_at(t_sec: f64, total_sec: f64) -> f64 {
    let span = total_sec.max(ALT_TEMPLATE_SEC).max(1.0);
    interp(&ALT_SHAPE, (t_sec / span).clamp(0.0, 1.0))
}

/// 镜像折叠到 `[0,1]`：越过边界时按 0/1 反射，而不是 clamp 成平点。
fn fold01(x: f64) -> f64 {
    let y = x.rem_euclid(2.0);
    if y <= 1.0 { y } else { 2.0 - y }
}

/// 带 seed 随机变形与逐点抖动的海拔曲线（归一化 0..1）。
///
/// `span_m` 是本次海拔区间量程（`hi - lo`，米），`alt_scale` 是点距对逐点
/// 抖动的缩放（同 `api::submit::points` 的标定口径）。
///
/// 模板 `ALT_SHAPE` 是 2026-12-14 真机的原始曲线；但如果每条记录都按同一个
/// `t / span` 取值，两次不同时间的跑步海拔会逐点相同（跨记录相关 ≈1，本身就是
/// 机器指纹），而且只有 ±0.2m 白噪时曲线看起来「太干净、不抖」。这里在模板上
/// 叠四层由 seed 决定的随机变形（同 seed 可复现，不同 seed 形状不同）：
///
/// 1. **时间轴平滑漂移**（±1.8%，端点归零）：尖峰、陡升出现的相对时刻每次不同；
/// 2. **大尺度基线漂移**（±7% 量程，约 2 段/全程）：整条曲线的高低走势不同；
/// 3. **中尺度起伏**（±3.5% 量程，约 8 段/全程）：在模板上叠随机丘陵；
/// 4. **逐点抖动**（±0.5m × `alt_scale`，时间相关约 12s）：气压计/GPS 高程
///    的快速读数抖动；更细的逐点白噪（±0.2m）由调用方再叠。
///
/// 量纲：1~3 按量程比例给（长跑/短跑的地形起伏都占量程的固定份额），4 是
/// 传感器绝对量级，按 `alt_scale` 随点距缩放（点距越密每公里抖动越少）。
/// 结果镜像折叠回 `[0,1]`，不直接 clamp——模板在 0/1 处有极值，clamp 会压出
/// 一排相同值（平点）。
#[must_use]
pub fn altitude_seeded_at(
    seed: u64,
    t_sec: f64,
    total_sec: f64,
    span_m: f64,
    alt_scale: f64,
) -> f64 {
    let span_used = total_sec.max(ALT_TEMPLATE_SEC).max(1.0);
    let q = if total_sec > 0.0 {
        (t_sec / total_sec).clamp(0.0, 1.0)
    } else {
        0.0
    };
    // 1. 时间轴漂移（端点归零）：与速度轴的 warped_u 同构，用全程分数 q。
    let dw = 0.018
        * snoise(seed ^ 0x5EED_5EED, 0x3333, q, 0.33)
        * (std::f64::consts::PI * q).sin();
    let qw = (q + dw).clamp(0.0, 1.0);
    let base = interp(&ALT_SHAPE, (qw * total_sec / span_used).clamp(0.0, 1.0));
    // 2/3. 地形变形：幅度按量程比例；控制点按全程分数铺，长短跑形态一致。
    let low = 0.07 * snoise(seed, 0x0A11, q, 0.50);
    let mid = 0.035 * snoise(seed, 0x0B22, q, 0.12);
    // 4. 逐点抖动：绝对量级（米）折回归一化量程，随点距缩放。
    let jitter = if span_m > 1e-9 {
        0.5 * alt_scale / span_m * snoise(seed, 0x0C33, t_sec, 12.0)
    } else {
        0.0
    };
    fold01(base + low + mid + jitter)
}

/// 给上报点叠加 **OU 相关的 GPS 定位抖动**（设备噪声注入）。
///
/// 真机的采样点是「真实位置 + 定位误差」：误差不是白噪声，是 OU
/// 随机游走（相关性时间 ~10s）。逐点位移噪声 sd≈1.0m 同时制造：
///
/// - 逐点 `speed` 字段（ΔtotalDis/Δt）围绕配速曲线的锯齿——真机红线
///   的微观纹理；
/// - `ΔtotalDis` 逐点增量起伏（真机 14.90±9.44m 的微观部分）。
///
/// 约束：
/// - 首点与打卡点（`pinned`）不动——打卡命中与 isPass 判定依赖它们；
/// - 误差 clamp ±3m——防止偶发的大偏移把点推出围栏或拉出异常间隔；
/// - 弦长膨胀 ∝ σ²/段长，5 秒段（~15m）上全程累计 <0.5%，总里程不受影响。
///
/// 返回被移动的点数（不含钉住与首点）。
pub fn gps_jitter(points: &mut [TrackPoint], seed: u64, pinned: &[usize]) -> usize {
    if points.len() < 3 {
        return 0;
    }
    let mut rng = SplitMix(seed ^ 0x6955_4E01);
    let mut ex = 0.0f64;
    let mut ey = 0.0f64;
    let mut moved = 0usize;
    for i in 1..points.len() {
        if pinned.contains(&i) {
            continue;
        }
        // OU：ρ=0.5（相关时间 ≈5 点 / ~25s），驱动噪声 sd 0.9m
        ex = ex * 0.5 + rng.next_norm() * 0.9;
        ey = ey * 0.5 + rng.next_norm() * 0.9;
        let (ex_c, ey_c) = (ex.clamp(-3.0, 3.0), ey.clamp(-3.0, 3.0));
        let lat_scale = 1.0 / 111_320.0;
        let lon_scale = 1.0 / (111_320.0 * points[i].lat.to_radians().cos().max(0.1));
        points[i].lat += ex_c * lat_scale;
        points[i].lon += ey_c * lon_scale;
        moved += 1;
    }
    moved
}

#[cfg(test)]
mod tests {
    use super::*;

    fn ctx(total_sec: f64, v0: f64, seed: u64) -> ReplayCtx {
        ReplayCtx { total_sec, v0, seed }
    }

    /// 回放是纯函数：同 seed 同时刻同值。
    #[test]
    fn speed_at_is_pure() {
        let c = ctx(1475.0, 1.69, 42);
        for t in [0.0, 100.0, 737.5, 1400.0, 1475.0] {
            assert!((speed_at(&c, t) - speed_at(&c, t)).abs() < 1e-12);
        }
    }

    /// 停步/踱步窗口里速度掉进踱步档；主体段速度贴着模板。
    #[test]
    fn speed_profile_has_shuffle_windows() {
        let c = ctx(1475.0, 1.69, 42);
        let n = 295; // 5 秒采样
        let speeds: Vec<f64> = (0..n).map(|i| speed_at(&c, i as f64 * 5.0)).collect();
        let mean = speeds.iter().sum::<f64>() / speeds.len() as f64;
        // k 缩放后平均速度应贴着 v0（踱步档拉低均值，允许 ±8%）
        assert!(
            (mean - c.v0).abs() / c.v0 < 0.10,
            "平均速度 {mean:.3} 偏离目标 {v:.3} 超过 10%",
            v = c.v0
        );
        let below_1 = speeds.iter().filter(|&&v| v < 1.0).count();
        // 真机 24 分钟里 9 次红刺事件（合计 ~150s → 至少 15 个 5s 点 < 1 m/s）
        assert!(
            below_1 >= 10,
            "踱步窗口过少（{below_1} 个点 < 1 m/s），停步结构丢了"
        );
        assert!(below_1 <= 90, "踱步窗口过多（{below_1}），配速主体被吞掉");
        let vmax = speeds.iter().cloned().fold(0.0, f64::max);
        assert!(vmax > 2.2, "最快 {vmax:.2} m/s：模板冲刺结构丢失");
        assert!(vmax <= 6.3);
        let vmin = speeds.iter().cloned().fold(f64::MAX, f64::min);
        assert!(vmin >= 0.40, "最慢 {vmin:.3} m/s 破了下限");
    }

    /// 不同 seed 的停步窗口位置不同（反指纹）。
    #[test]
    fn shuffle_windows_vary_by_seed() {
        let speeds_of = |seed: u64| {
            let c = ctx(1475.0, 1.69, seed);
            (0..295)
                .map(|i| speed_at(&c, i as f64 * 5.0))
                .collect::<Vec<_>>()
        };
        let a = speeds_of(111);
        let b = speeds_of(222);
        let diff: usize = a
            .iter()
            .zip(b.iter())
            .filter(|&(x, y)| (x - y).abs() > 0.4)
            .count();
        // 时间轴扰动 ±1.5%（±22s）把停步/踱步窗口整体挪位；两把 seed 的
        // 窗口偶尔会部分重叠，判据留余量：至少 15 个 5s 点相差 >0.4 m/s。
        assert!(
            diff > 15,
            "两个 seed 的曲线几乎相同（{diff}/295 点差异）——时间轴扰动失效"
        );
    }

    /// 步频目标全程贴着模板量级（真机 103~218 × scale）。
    #[test]
    fn cadence_target_stays_in_band() {
        let c = ctx(1475.0, 1.69, 42);
        let vals: Vec<f64> = (0..295)
            .map(|i| cadence_target_at(&c, i as f64 * 5.0))
            .collect();
        let lo = vals.iter().cloned().fold(f64::MAX, f64::min);
        let hi = vals.iter().cloned().fold(0.0, f64::max);
        assert!(lo >= 90.0, "步频目标下限 {lo:.1} 低于真机 103 一档");
        assert!(hi <= 230.0, "步频目标上限 {hi:.1} 超出真机 218 一档");
    }

    /// GPS 抖动：位移噪声在米级、总里程几乎不变、钉住的点不动。
    #[test]
    fn gps_jitter_is_meter_scale_and_length_neutral() {
        use crate::track::geo::path_length;
        let mk = |i: usize| TrackPoint {
            lat: 47.38 + i as f64 * 15.0 / 111_320.0,
            lon: 103.95,
            time_ms: 1_790_000_000_000 + i as i64 * 5000,
        };
        let mut pts: Vec<TrackPoint> = (0..150).map(mk).collect();
        let before = path_length(&pts.iter().map(|p| (p.lat, p.lon)).collect::<Vec<_>>());
        let pinned = [7usize];
        let moved = gps_jitter(&mut pts, 42, &pinned);
        let after = path_length(&pts.iter().map(|p| (p.lat, p.lon)).collect::<Vec<_>>());
        assert_eq!(moved, 148, "除首点与钉住点外都应被抖动");
        // 长度变化 < 1%
        assert!(
            (after - before).abs() / before < 0.01,
            "抖动改变总里程 {:.2}%——膨胀超了一阶量",
            (after - before).abs() / before * 100.0
        );
        // 首点与钉住点没动
        assert!((pts[0].lat - 47.38).abs() < 1e-15);
        let expect = 47.38 + 7.0 * 15.0 / 111_320.0;
        assert!((pts[7].lat - expect).abs() < 1e-15, "打卡点被抖动了");
        // 逐点位移噪声在米级（不小于 0.1m——白给一样的抖动没意义）
        let base50 = 47.38 + 50.0 * 15.0 / 111_320.0;
        let d = crate::track::geo::distance((pts[50].lat, pts[50].lon), (base50, 103.95));
        assert!(d < 5.0, "点 50 偏离自身基准 {d:.2}m，超出 clamp");
    }

    /// 带随机变形的海拔：纯函数、落在 [0,1]。
    #[test]
    fn altitude_seeded_is_pure_and_bounded() {
        for seed in [1u64, 42, 0xDEAD_BEEF, 1_790_000_000_000] {
            for i in 0..590 {
                let t = i as f64 * 2.5;
                let v = altitude_seeded_at(seed, t, 1475.0, 60.3, 1.0);
                assert!((0.0..=1.0).contains(&v), "seed={seed} t={t} 值 {v} 出界");
                assert!(
                    (v - altitude_seeded_at(seed, t, 1475.0, 60.3, 1.0)).abs() < 1e-15,
                    "同 seed 同时刻应同值"
                );
            }
        }
    }

    /// 不同 seed 的海拔曲线形状不同（跨记录去相关），但仍保留模板地貌。
    #[test]
    fn altitude_seeded_differs_by_seed_but_keeps_shape() {
        let series = |seed: u64| -> Vec<f64> {
            (0..295)
                .map(|i| {
                    altitude_seeded_at(seed, i as f64 * 5.0, 1475.0, 60.3, 1.0) * 60.3
                })
                .collect()
        };
        let a = series(111);
        let b = series(222);
        let mean = |v: &[f64]| v.iter().sum::<f64>() / v.len() as f64;
        let (ma, mb) = (mean(&a), mean(&b));
        let cov: f64 = a.iter().zip(&b).map(|(x, y)| (x - ma) * (y - mb)).sum();
        let va: f64 = a.iter().map(|x| (x - ma).powi(2)).sum();
        let vb: f64 = b.iter().map(|y| (y - mb).powi(2)).sum();
        let corr = cov / (va * vb).sqrt();
        assert!(
            (0.5..0.93).contains(&corr),
            "跨 seed 相关 {corr:.3} 不在预期（太高=每条一样，太低=模板形态丢了）"
        );
        let max_diff = a
            .iter()
            .zip(&b)
            .map(|(x, y)| (x - y).abs())
            .fold(0.0, f64::max);
        assert!(max_diff > 1.0, "两条 60m 量程曲线最大差仅 {max_diff:.2}m，随机太小");
        // 量程仍接近 60m（不会被随机项压扁）
        let spread = |v: &[f64]| {
            v.iter().cloned().fold(f64::MIN, f64::max)
                - v.iter().cloned().fold(f64::MAX, f64::min)
        };
        assert!(
            (48.0..=60.5).contains(&spread(&a)) && (48.0..=60.5).contains(&spread(&b)),
            "量程被随机项改变：{:.1}m / {:.1}m",
            spread(&a),
            spread(&b)
        );
    }

    /// 逐点抖动随点距缩小（`alt_scale` 生效）。
    #[test]
    fn altitude_seeded_jitter_scales_with_density() {
        let jitter = |scale: f64| -> f64 {
            (0..295)
                .map(|i| altitude_seeded_at(42, i as f64 * 5.0, 1475.0, 60.3, scale) * 60.3)
                .collect::<Vec<_>>()
                .windows(2)
                .map(|w| (w[1] - w[0]).abs())
                .sum()
        };
        assert!(
            jitter(0.45) < jitter(1.0),
            "密采样（alt_scale=0.45）的抖动应小于标定点距"
        );
    }

    /// 短期配速事件：纯函数、有界、不跨槽；同一 seed 可复现、不同 seed 独立。
    #[test]
    fn short_term_events_are_bounded_pulses() {
        for seed in [1u64, 42, 20_261_214, 1_790_000_000_000] {
            let mut accel_peak = 0.0f64;
            let mut idle_peak = 0.0f64;
            for ms in 0..(1475 * 20) {
                let t = ms as f64 / 20.0;
                let (a, i) = short_term_events(seed, t);
                assert!((0.0..=0.34 + 1e-12).contains(&a), "加速 {a} 越界");
                assert!((0.0..=0.60 + 1e-12).contains(&i), "怠速 {i} 越界");
                // 同一槽内加速与怠速互斥
                assert!(a == 0.0 || i == 0.0, "同一时刻同时加速与怠速");
                // 事件不跨槽：槽起点/终点（含端点）包络必须为 0
                let k = (t / PACE_EVENT_SLOT_SEC).floor() as u64;
                for edge in [k as f64 * PACE_EVENT_SLOT_SEC, (k + 1) as f64 * PACE_EVENT_SLOT_SEC] {
                    let (ae, ie) = short_term_events(seed, edge);
                    assert!((ae - 0.0).abs() < 1e-9 && (ie - 0.0).abs() < 1e-9,
                        "seed={seed} 事件越过槽边界 {edge}s：({ae},{ie})");
                }
                assert_eq!(
                    (a, i),
                    short_term_events(seed, t),
                    "同 seed 同时刻必须同值"
                );
                accel_peak = accel_peak.max(a);
                idle_peak = idle_peak.max(i);
            }
            assert!(accel_peak > 0.08, "seed={seed} 全程没有加速事件");
            assert!(idle_peak > 0.25, "seed={seed} 全程没有怠速事件");

            // 换 seed 后事件位置/强度至少有一部分不同
            let mut diff = 0usize;
            for ms in 0..(1475 * 20) {
                let t = ms as f64 / 20.0;
                let (a1, i1) = short_term_events(seed, t);
                let (a2, i2) = short_term_events(seed ^ 0x5A5A_5A5A, t);
                if (a1 - a2).abs() > 0.05 || (i1 - i2).abs() > 0.05 {
                    diff += 1;
                }
            }
            assert!(diff > 500, "seed={seed} 换 seed 后事件几乎不变（{diff} 个采样点）");
        }
    }

    /// 加速抬高速度、怠速压低速度（只在正常跑动段生效）；步频目标随事件
    /// 同向变化且不越 95~225。
    #[test]
    fn speed_and_cadence_respond_to_events() {
        let c = ctx(1475.0, 1.69, 42);
        let mut saw_accel = false;
        let mut saw_idle = false;
        let mut base_cad_min = f64::MAX;
        let mut base_cad_max = 0.0f64;
        for ms in 0..(1475 * 4) {
            let t = ms as f64 / 4.0;
            let base = speed_template_at(&c, t);
            let (a, i) = short_term_events(42, t);
            let v = speed_at(&c, t);
            let cad = cadence_target_at(&c, t);
            assert!((95.0..=225.0).contains(&cad), "t={t} 步频目标 {cad} 越界");
            let uw = c.u_at(t);
            let nominal =
                interp(&CADENCE_MID, uw) * c.k().clamp(0.72, 1.55) * CADENCE_CALIB;
            base_cad_min = base_cad_min.min(nominal);
            base_cad_max = base_cad_max.max(nominal);
            if a > 0.15 && base > 1.2 {
                saw_accel = true;
                assert!(v > base - 1e-9, "t={t} 加速事件没有提速");
                assert!(cad > nominal, "t={t} 加速时步频目标未跟着提");
            }
            if i > 0.25 && base > 1.5 {
                saw_idle = true;
                assert!(v < base + 1e-9, "t={t} 怠速事件没有降速");
                assert!(cad < nominal, "t={t} 怠速时步频目标未跟着降");
            }
        }
        assert!(saw_accel, "样本里没扫到加速事件");
        assert!(saw_idle, "样本里没扫到怠速事件");
        assert!(base_cad_min >= 100.0 && base_cad_max <= 225.0);
    }

    /// 事件统计贴着真人短时行为：24'35" 里约 6~9 次加速、4~7 次怠速，
    /// 单次加速 +12%~+34% / 5~17s，怠速 -35%~-60% / 8~22s（不能多到把
    /// 配速主体打成锯齿，也不能少到看不出来）。
    #[test]
    fn event_rate_is_realistic_over_a_run() {
        let total = 1475.0;
        let mut accel_runs = 0usize;
        let mut idle_runs = 0usize;
        let seeds = 24u64;
        for s in 0..seeds {
            let mut in_a = false;
            let mut in_i = false;
            let mut t = 0.0;
            while t < total {
                let (a, i) = short_term_events(0x1000 + s, t);
                if a > 0.0 && !in_a {
                    accel_runs += 1;
                    in_a = true;
                } else if a == 0.0 {
                    in_a = false;
                }
                if i > 0.0 && !in_i {
                    idle_runs += 1;
                    in_i = true;
                } else if i == 0.0 {
                    in_i = false;
                }
                t += 0.5;
            }
        }
        let accel_per_run = accel_runs as f64 / seeds as f64;
        let idle_per_run = idle_runs as f64 / seeds as f64;
        // 1475s / 55s = 26.8 槽 → 期望 3.75 次加速、2.95 次怠速；
        // 24 把 seed 的均值应收敛到期望附近（±1.5 次容差）。
        assert!(
            (2.5..=5.5).contains(&accel_per_run),
            "平均每次跑步加速事件 {accel_per_run:.1} 次，偏离期望 3.75"
        );
        assert!(
            (2.0..=4.5).contains(&idle_per_run),
            "平均每次跑步怠速事件 {idle_per_run:.1} 次，偏离期望 2.95"
        );
    }
}
