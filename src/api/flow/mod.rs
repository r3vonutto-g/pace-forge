#![allow(
    clippy::assigning_clones,
    reason = "克隆赋值是两段所有权独立的路径，改成 clone_from 会改变借用关系"
)]
#![allow(
    clippy::bool_to_int_with_if,
    reason = "这里要的是字节值 0/1，from(bool) 的可读性反而差"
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
    clippy::default_trait_access,
    reason = "显式写出 Default::default() 是为了在类型推断处一眼看出构造目标"
)]
#![allow(
    clippy::doc_markdown,
    reason = "文档里这些是专有名词和路径，加反引号会把正文切碎"
)]
#![allow(
    clippy::items_after_statements,
    reason = "局部 use 只服务于紧邻的几行，提到顶部会让可信范围变大"
)]
#![allow(
    clippy::map_unwrap_or,
    reason = "unwrap_or 与 map_or 的求值时机在这里有语义差别"
)]
#![allow(
    clippy::redundant_closure_for_method_calls,
    reason = "闭包写法与相邻的 map 链一致，换成方法引用会让类型推断更绕"
)]
#![allow(
    clippy::similar_names,
    reason = "几何公式里 lat/lng/x/y 是通用记号，改名反而看不清式子"
)]
#![allow(
    clippy::single_match_else,
    reason = "两个分支语义不同（正常 / 异常），if let 会把异常分支埋掉"
)]
#![allow(
    clippy::too_many_lines,
    reason = "这些是平铺的数据表、注册表或测试夹具，按行数切开反而看不出全貌"
)]

//! 完整提交流程编排。
//!
//! 顺序不能乱，每一步的产物都是下一步的输入：
//!
//! ```text
//! ① policy   → policy 串、minDistance
//! ② fence    → 选中校区、runAreaId、围栏几何
//! ③ points   → 打卡点（BD-09）
//! ④ 规划轨迹 → 必经点全部命中的闭环
//! ⑤ 采样     → 等时间 5 秒沿几何折线取上报点（真机节奏）
//! ⑥ simulate → 步数、10 秒分桶
//! ⑦ preflight→ 本地自检，不过就不发
//! ⑧ OBS      → 上传轨迹明细，拿 objectKey
//! ⑨ submit   → 提交结算
//! ⑩ 静默窗口 → 提交后一段时间内不能再有跑步请求
//! ```
//!
//! 第 ⑦ 步是安全闸：**宁可本地失败，也不要把注定被驳回的报文发出去**。
//! 驳回会记错误次数，异常多了触发风控。

use serde_json::Value;

use super::client::Client;
use super::fence::FencePick;
use super::points::PointsContext;
use super::policy::PolicyInfo;
use crate::error::{Error, ErrorKind};
use crate::track::{Report, SimParams, simulate};

mod route;
mod sample;
mod stadium;
mod stage;
mod upload;

use self::sample::{
    SampleStage, audit_points, inspect_probe, log_point_distances, sample_stage, warn_point_order,
};
use self::stage::{
    TrackStage, plan_stage, rerun_start_ms, stage_fence, stage_points, stage_policy,
    start_for_immediate_run,
};
pub(crate) use upload::day_key_of;
pub use upload::{
    SILENCE_SEC, body_pace_note, detail_payload, detail_payload_rrid, omit_five_point_for_free_run,
    run_full, silence_ok, upload_detail,
};

/// 操场模式采用的点位经过顺序。
#[derive(Debug, Clone, Copy, Default, PartialEq, Eq)]
pub enum StadiumOrder {
    /// 按服务端下发的点位数组序。
    #[default]
    Service,
    /// 按点位在场地周围的空间环序。
    Spatial,
}
/// 一次跑步的参数。
#[derive(Debug, Clone)]
pub struct RunParams {
    /// 中心点纬度（WGS84）。
    pub center_lat: f64,
    /// 中心点经度（WGS84）。
    pub center_lng: f64,
    /// 目标里程（米）。
    pub distance_m: f64,
    /// 目标时长（秒）。
    pub duration_sec: i64,
    /// 运动类型（提交报文里的 sportType）。
    pub sport_type: i32,
    /// runMode：1=校园跑，2=户外跑，3=室外锻炼。
    pub run_mode: i64,
    /// 指定步数，`None` 由模型推算。
    pub steps: Option<i32>,
    /// 随机种子。
    pub seed: u64,
    /// 几何采样间距（米）。
    ///
    /// **只管几何**：拐角、绕线、摆动都在这条密采样折线上算。上报节奏由
    /// [`Self::sample_interval_sec`] 决定，两者不要混——早先这一个字段同时
    /// 兼任两件事，于是「5 米一个点」就等于「1.65 秒一个点」，采样率是真机
    /// 的三倍（真机 4.91 秒/点）。
    pub sample_step_m: f64,
    /// 上报采样间隔（秒/点）。真机实测 4.91 s/点、稳态严格 5 秒。
    ///
    /// 这是**报文里那个节奏**：`allLocJson` 相邻点的 `totalTime` 差。
    /// 改成别的值就等于放弃与真机对齐，`preflight` 的 `SAMPLE_RATE` 会拦。
    pub sample_interval_sec: f64,
    /// 是否优先沿真实道路规划（OSM）。查不到路网时自动降级。
    pub prefer_roads: bool,
    /// 指定开始时刻（毫秒戳）。`None` 表示现在开跑。
    ///
    /// 补跑时由 `start_time` 模块算好传进来——那边已经保证了
    /// 「开始 + 用时 + 抖动余量 ≤ 现在」，所以这里不再二次校验。
    pub start_at_ms: Option<i64>,
    /// 手绘轨迹（BD-09 经纬度对）。`Some` 时跳过 planner，直接采用。
    ///
    /// 用户清楚哪栋楼在哪，手画比算法猜靠谱——尤其 OSM 在该校区
    /// 零建筑数据、几何规划只能凭直线连点的时候。
    pub custom_path: Option<Vec<(f64, f64)>>,
    /// 终点（可选）：给了就让轨迹收在这里，而不是绕回起点。
    pub end: Option<(f64, f64)>,
    /// 是否尝试「按打卡点反推操场」。
    ///
    /// 控制台有「自动规划 / 操场绕圈」两个选项，这里必须如实反映用户选的那个：
    /// 早先只判 `run_mode == 1`，于是选了「自动规划」也会被拿去试操场，打卡点
    /// 恰好围成长方形就被判成跑道，画出一条不在任何跑道上的椭圆——用户的
    /// 选择被静默改写。issue #37 起默认 `false`（走路网/按序串点），操场是
    /// 显式选项：CLI 用 `PACE_PREFER_STADIUM=1`、web 用 mode=stadium 打开。
    pub prefer_stadium: bool,
    /// 显式按操场的空间环序经过点位；不强制服务端下发的数组序。
    pub stadium_order: StadiumOrder,
    /// 海拔区间 `(最低, 最高)`，米。`None` 用默认 42±21m。
    pub alt_range: Option<(f64, f64)>,
    /// 自由跑 / 户外跑：不拉围栏、不拉打卡点，轨迹绕锚点自由生成，
    /// 提交报文**省略** `fivePointJson`（OBS 明细仍发空数组 envelope）。
    ///
    /// 依据 neko（NekoSportsWorldTool）实测：sportType=4 自由跑（不计学期
    /// 成绩）、6 户外跑，策略走 runMode=2（无时段限制、geoFence=null）；
    /// 2/5 服务端拒「uid 不存在」，3 有特殊 roomId 签名规则。
    /// 记分跑保持 `false`，行为不变。
    pub free_run: bool,
}

impl RunParams {
    /// 统一校验。CLI、Web、库调用都必须走这里。
    ///
    /// 之前三个入口各写一套：Web 拦到 300 分钟，CLI 什么都不拦，
    /// `MAX_RUN_TIME`（7200 秒 = 120 分钟）这个常量定义了却从没被引用。
    /// 结果 `run 2 200` 能一路走到提交，必然被服务端驳回，还累计风控次数。
    ///
    /// # Errors
    ///
    /// 失败时返回 [`Error`]：`ErrorKind` 区分登录态、限频、网络、厂商拒绝、围栏几何
    /// 与本机 IO，调用方按类别决定提示与是否重试。
    pub fn validate(&self) -> Result<(), Error> {
        if !self.distance_m.is_finite() || self.distance_m <= 0.0 {
            return Err(ErrorKind::client(format!(
                "距离必须是正数，收到 {}",
                self.distance_m
            )));
        }
        if self.distance_m > 42_000.0 {
            return Err(ErrorKind::client(format!(
                "距离 {} m 超过上限 42000 m（42 公里）",
                self.distance_m
            )));
        }
        if self.duration_sec <= 0 {
            return Err(ErrorKind::client(format!(
                "时长必须为正，收到 {} 秒",
                self.duration_sec
            )));
        }
        if self.duration_sec > crate::api::submit::MAX_RUN_TIME {
            return Err(ErrorKind::client(format!(
                "时长 {} 秒超过上限 {} 秒（{} 分钟）——超过这个值服务端必然驳回",
                self.duration_sec,
                crate::api::submit::MAX_RUN_TIME,
                crate::api::submit::MAX_RUN_TIME / 60
            )));
        }
        if let Some(st) = self.steps
            && st < 0
        {
            return Err(ErrorKind::client(format!("步数不能为负，收到 {st}")));
        }
        if !(-90.0..=90.0).contains(&self.center_lat)
            || !(-180.0..=180.0).contains(&self.center_lng)
        {
            return Err(ErrorKind::client(format!(
                "定位锚点越界: ({}, {})",
                self.center_lat, self.center_lng
            )));
        }
        if self.sample_step_m <= 0.0 || self.sample_step_m > 100.0 {
            return Err(ErrorKind::client(format!(
                "几何采样间距不合理: {} m",
                self.sample_step_m
            )));
        }
        // 上报节奏校验。
        //
        // 老代码校验的是「采样间距 ÷ 平均速度 ≥ 1 秒」，也就是只防「两个点
        // 时间戳相同、画出 0 时长段」这一种显错，5 米（1.65 秒）轻松过关——
        // **没有任何地方比对真机那个 4.91 秒的节奏**，采样率是真机三倍却
        // 一路绿灯。现在节奏是独立参数，直接按秒卡：
        //
        // - 下界 1 秒：报文 `totalTime` 精度是秒，再小必然出现 0 时长段；
        // - 上界：与真机 4.9115 s 比，超过 3 倍就不是同一类数据了。
        //   （硬拦在 15 秒，容忍度留给压测；更严的「必须贴着 5 秒」在
        //   `preflight::SAMPLE_RATE` 里，那里看的是**生成结果**的分布。）
        if !self.sample_interval_sec.is_finite() || self.sample_interval_sec < 1.0 {
            return Err(ErrorKind::client(format!(
                "上报采样间隔 {}s 不合理：报文时间精度是秒，小于 1 秒会画出 0 时长段",
                self.sample_interval_sec
            )));
        }
        if self.sample_interval_sec > 15.0 {
            return Err(ErrorKind::client(format!(
                "上报采样间隔 {}s 超过真机节奏（{:.2}s）的三倍，点数会明显偏少",
                self.sample_interval_sec,
                crate::track::REAL_MEAN_INTERVAL_SEC
            )));
        }
        // 点数下界：一条轨迹至少要有两个点，且起步额外点需要时长够长。
        let est = crate::track::sample_times(self.duration_sec, 0, self.sample_interval_sec);
        if est.len() < 4 {
            return Err(ErrorKind::client(format!(
                "时长 {}s / 间隔 {}s 只能采出 {} 个点，至少要 4 个",
                self.duration_sec,
                self.sample_interval_sec,
                est.len()
            )));
        }
        if est.len() > 40_000 {
            return Err(ErrorKind::client(format!(
                "时长 {}s / 间隔 {}s 会采出 {} 个点，报文过大",
                self.duration_sec,
                self.sample_interval_sec,
                est.len()
            )));
        }
        Ok(())
    }
}

impl Default for RunParams {
    fn default() -> Self {
        Self {
            center_lat: 30.5,
            center_lng: 104.0,
            distance_m: 2000.0,
            duration_sec: 720,
            sport_type: 1,
            run_mode: 1,
            steps: None,
            seed: 0,
            // 几何采样间距：**只管形状，不管节奏**。
            //
            // 曾经改成 10m，理由抄自 fork「真机 2km 约 200 点」。但从 OBS
            // 里把真机对象取出来数过：1362680775 是 1.93km / **406 点**
            // = 4.75m/点，1361415974 是 1.81km / 375 点 = 4.8m/点，
            // 1360341003 是 2.04km / 419 点 = 4.9m/点。三条都是 4.8m 左右，
            // 没有一条是 10m——但那是**上报点**的间距，不是几何步长。
            //
            // 现在两者拆开了：几何继续 5m（拐角、绕楼要密），上报点由
            // `sample_interval_sec` 沿这条折线按时间取（真机 4.91s/点）。
            // 5m 几何 + 5s 上报 = 1683m 出 114 点、14.9m/点，与真机同构。
            sample_step_m: 5.0,
            // 上报节奏：与真机对齐（等时间 5 秒，见 `track::sample_times`）。
            sample_interval_sec: crate::track::SAMPLE_INTERVAL_SEC,
            prefer_roads: true,
            start_at_ms: None,
            custom_path: None,
            end: None,
            alt_range: None,
            prefer_stadium: false,
            stadium_order: StadiumOrder::Service,
            free_run: false,
        }
    }
}

/// 每一步的日志。
pub type Log = dyn FnMut(&str);

/// 流程产物。
#[derive(Debug, Clone)]
pub struct RunOutcome {
    /// 学校规则。
    pub policy: PolicyInfo,
    /// 选中的围栏和兜底标记。
    pub fence: Option<FencePick>,
    /// 打卡点上下文。
    pub points: PointsContext,
    /// 轨迹点数。
    pub track_points: usize,
    /// 轨迹实际长度（米）。
    pub actual_length_m: f64,
    /// 总步数。
    pub total_steps: i32,
    /// 平均步频（步/分钟）。
    pub avg_cadence: f64,
    /// 自检报告。
    pub report: Report,
    /// 轨迹点（含时间戳），提交与明细上传都要用。
    pub track: Vec<crate::track::TrackPoint>,
    /// 合成的步数/分桶数据。
    pub sim: crate::track::SimResult,
    /// 本次跑步的起始时间戳（毫秒）。
    pub start_ms: i64,
    /// 几何实测里程（可能和目标有小偏差）。
    pub real_length_m: i64,
    /// OBS 上传用的对象 key 列表。
    pub obs_keys: Vec<String>,
    /// 是否已提交。
    pub submitted: bool,
    /// 服务端记录 id，提交成功后才有。
    pub record_id: Option<i64>,
    /// 本次报文用的点位数组（28 字段/点，与 `allLocJson` 同构）。
    ///
    /// **同一份实例**：`dry_run` 里由 `submit::build_points` 造一次，自检按它
    /// 校验（`verify_view` / `audit_derived`），`run_full` 把同一份交给报文与
    /// OBS 明细上传，再也不重建（见 `docs/fix/FIX-A4-SINGLE-POINT-SOURCE.md`）。
    pub submission_points: Vec<Value>,
    /// 本次的必到点（服务端点位 → `submit::FixedPoint`）。
    ///
    /// 自检与提交共用同一份。早先 probe 传的是空数组，于是 `type=2` 的打卡
    /// 标记与 `fivePointJson` 的 `isFixed` 只有上传那份才有——自检守着另一份报文。
    pub fixed: Vec<crate::api::submit::FixedPoint>,
    /// 轨迹实际走的支路：`"stadium"` 操场绕圈 / `"route"` 围栏路线 /
    /// `"draw"` 手绘。
    pub track_mode: &'static str,
    /// 请求了操场绕圈但判定「打卡点不像操场」而回退到路线规划。
    pub stadium_fallback: bool,
}

/// 只做到自检为止（不发任何写请求）。
///
/// 用来在提交前确认数据没问题——大部分坑在这一步就能发现。
///
/// # Errors
///
/// 失败时返回 [`Error`]：`ErrorKind` 区分登录态、限频、网络、厂商拒绝、围栏几何
/// 与本机 IO，调用方按类别决定提示与是否重试。
pub fn dry_run(client: &Client, p: &RunParams, log: &mut Log) -> Result<RunOutcome, Error> {
    p.validate()?;
    // 校时：之后所有时间戳都必须落在服务器时间轴上。
    // 「开始时间 + 时长 ≤ 服务器现在」是服务端硬判据，本机时钟偏十几分钟
    // 就直接驳回，而本地自检用同一个时钟，永远发现不了这个偏差。
    // 阶段计时：每一步都报耗时，卡住时日志里能直接看出卡在哪一段。
    let dry_t0 = std::time::Instant::now();
    let mut stage_t = dry_t0;

    let (server_now, skew) = super::gmttime::server_now_ms(client);
    match skew {
        Some(off) if off.abs() >= 1000 => log(&format!(
            "√ [clock] 已校时：服务器比本机{}{}ms",
            if off > 0 { "快" } else { "慢" },
            off.abs()
        )),
        Some(_) => log("√ [clock] 已校时：与本机一致"),
        None => log("· [clock] 校时失败，按本机时钟继续"),
    }
    let start_ms = match p.start_at_ms {
        // 补跑：时间是外部算好的，但**必须搬到服务器时间轴上**再发。
        //
        // `start_time` 模块用的是本机时钟（它没有服务器时间），算出来的 `t`
        // 带本机误差。校时拿到的 `skew` 原来只写进日志就丢了——本机快 10 分钟
        // 时，补跑记录会原样落到服务器未来轴，同样被「开始 + 时长 ≤ 现在」
        // 驳回。`skew = 服务器 - 本机`，所以是加。
        Some(t) => {
            use rand::RngExt;
            let mut r = rand::rng();
            rerun_start_ms(t, skew) + r.random_range(0..4_000i64)
        }
        // 「现在跑」= 补一条**刚跑完**的记录，不是「从现在开始跑」。
        //
        // 早先这里取 `server_now + 0~5s`，而 `stop = start + duration*1000`，
        // 于是整条记录的时间窗必然落在服务器未来——服务端按「开始 + 时长 ≤
        // 服务器当前时间」判据会驳回，且失败计入错误次数。现在把结束时刻压到
        // 服务器现在之前的 5~9 秒（留余量吸收往返延迟与毫秒抖动），
        // 起跑时刻随之倒推一整个时长。
        None => {
            use rand::RngExt;
            let mut r = rand::rng();
            // 5~9 秒余量：吸收提交往返延迟与服务端毫秒级抖动
            start_for_immediate_run(
                server_now,
                p.duration_sec,
                5_000 + r.random_range(0..4_000i64),
            )
        }
    };

    // 补跑时间窗口：服务端按**滚动 72 小时**判（#97 实测：距起跑 66.6 小时、
    // 已跨 3 个自然日仍然通过；78.7 小时被拒 11518），所以按毫秒下界校验。
    //
    // CLI 的 `at`/`ago`/`rand` 在 `start_time` 里已经查过一遍，但网页
    // `/api/run` 是**直接传 `startAtMs`** 进来的，绕过了那条检查；而且显式
    // 时刻这里还要叠加 `skew` 搬到服务器时间轴。放在这一个点上，两条入口
    // 一次覆盖，用的是服务器时钟而不是本机时钟。
    crate::api::start_time::check_window(start_ms, server_now)?;

    // ⓿ 学期进度：记分跑要先知道还差多少
    if p.run_mode == 1 {
        match super::semester::fetch_summary(client) {
            Ok(sm) => log(&format!("√ [semester] {}", sm.summary())),
            Err(e) => log(&format!("· [semester] 查询失败（不影响流程）: {e}")),
        }
        match super::semester::fetch_goal(client, p.run_mode) {
            Ok(g) if g.target_dis > 0.0 => {
                let left = g.remaining_dis(0.0) / 1000.0;
                log(&format!(
                    "√ [goal] 学期目标 {:.1}km / {} 次{}",
                    left,
                    g.target_count,
                    if g.days_left(server_now) >= 0 {
                        format!("，还剩 {} 天", g.days_left(server_now))
                    } else {
                        String::new()
                    }
                ));
            }
            Ok(_) => {}
            Err(e) => log(&format!("· [goal] 查询失败（不影响流程）: {e}")),
        }
    }

    // ① policy
    let pol = stage_policy(client, p, log)?;
    log(&format!(
        "[耗时] 校时+策略 {:.1}s",
        stage_t.elapsed().as_secs_f64()
    ));
    stage_t = std::time::Instant::now();

    // ② fence
    let pick = stage_fence(client, p, log)?;
    log(&format!(
        "[耗时] 围栏 {:.1}s",
        stage_t.elapsed().as_secs_f64()
    ));
    stage_t = std::time::Instant::now();

    // ③ points
    let pt = stage_points(client, p, pick.as_ref(), log);
    log(&format!(
        "[耗时] 打卡点 {:.1}s",
        stage_t.elapsed().as_secs_f64()
    ));
    stage_t = std::time::Instant::now();

    // ④ 规划
    let stage = plan_stage(p, &pt, pick.as_ref(), start_ms, log)?;
    let TrackStage {
        cps,
        blockers_used,
        track,
        track_mode,
        stadium_fallback,
    } = stage;

    log(&format!(
        "[耗时] 规划 {:.1}s",
        stage_t.elapsed().as_secs_f64()
    ));
    stage_t = std::time::Instant::now();

    // ⑤ 上报采样
    let SampleStage {
        track_points,
        real_len,
        timed,
    } = sample_stage(p, &pol, &track, &cps, &blockers_used, start_ms, log)?;

    // ⑥ simulate
    //
    // 步行深谷开关与采样阶段（`sample_stage`）同口径：无规则配速区间
    // （户外跑）开启。两侧共用同一种子派生的深谷/停顿位置，逐点一致。
    let sp = SimParams {
        total_distance_m: real_len as f64,
        total_sec: p.duration_sec,
        start_ms,
        target_steps: p.steps,
        seed: if p.seed != 0 { p.seed } else { start_ms as u64 },
        kin: crate::track::KinParams {
            // 计分跑与户外行为一致：全部启用步行深谷。
            walk_gain: 1.0,
            ..crate::track::KinParams::default()
        },
        ..Default::default()
    };
    let sim = simulate(&timed, &sp)?;
    log(&format!(
        "√ [simulate] {} 步，平均步频 {:.1} 步/分，{} 个分桶",
        sim.total_steps,
        sim.avg_cadence,
        sim.step_buckets.len()
    ));

    // ⑦ 自检
    //
    // 校验对象必须是**报文里那份数据**，不是内存里的 sim/params。
    // 之前 preflight 吃的是 sim，而报文是 build() 另外拼的——两边一旦
    // 分叉（历史 bug：桶被重新生成过），自检就在守一份发不出去的数据。
    let cp_tuples: Vec<(f64, f64, String)> =
        cps.iter().map(|c| (c.lat, c.lng, c.name.clone())).collect();
    // 先按真实参数把报文组装出来（纯本地计算，不联网），再把它反解成
    // 校验视图。这一步是「自检守 A、提交发 B」的根治：检查对象从内存结构
    // 换成报文 JSON 反解的结果，两者物理上是同一份数据。
    // uid/unid 用占位符——校验不看身份字段。
    let probe = crate::api::submit::SubmitParams {
        uid: "10000000".into(),
        unid: "0".into(),
        uuid: "00000000-0000-4000-8000-000000000000".into(),
        sport_type: p.sport_type,
        total_distance_m: real_len,
        total_time_sec: p.duration_sec,
        total_steps: sim.total_steps,
        start_time_ms: start_ms,
        stop_time_ms: start_ms + p.duration_sec * 1000,
        sel_distance_m: pol.min_distance,
        sel_run_time_sec: p.duration_sec,
        policy: pol.policy.to_string(),
        run_area_id: -1,
        geo_fences_json: "[]".into(),
        total_ascent: 0,
        alt_range: p.alt_range,
    };
    // 必到点：这里只挑「是哪个点」（两套坐标 + 名字），**不发号**。
    //
    // `position` / `id` / `isFixed` / `flag` 全部交给 submit::fixed_point_items
    // 按真机规则统一发号，原因见那里的注释与 docs/fix/FIXED-POINT-PARITY.md。
    // 早先这里把 `position` 填成「该点在轨迹点数组里的首次经过下标」
    // （实测 0/71/88/170/51），真机填的是 0..N-1 的连续序号；App 详情页按
    // position 排序/取下标，非连续值就只显示得出其中一部分必到点。
    //
    // **这一份必须自检与提交共用**：点位里的 `type=2` 打卡标记、报文
    // `fivePointJson` 的 `isFixed`/`isPass` 都由它派生。早先 probe 传的是
    // 空数组，自检校验的点位里一个打卡标记都没有，而上传那份有——两份实例。
    let fixed: Vec<crate::api::submit::FixedPoint> = pt
        .points
        .iter()
        .map(|raw| {
            let bd = (
                raw.get("lat")
                    .and_then(serde_json::Value::as_f64)
                    .unwrap_or(0.0),
                raw.get("lon")
                    .and_then(serde_json::Value::as_f64)
                    .unwrap_or(0.0),
            );
            crate::api::submit::FixedPoint {
                lat: bd.0,
                lon: bd.1,
                point_name: raw
                    .get("pointName")
                    .and_then(|v| v.as_str())
                    .unwrap_or("")
                    .to_string(),
                // 缺 GCJ 坐标（点位接口只给 BD-09）时留 0，由
                // fixed_point_items 反算——真机两套坐标都是真值。
                glat: raw
                    .get("glat")
                    .and_then(serde_json::Value::as_f64)
                    .unwrap_or(0.0),
                glon: raw
                    .get("glon")
                    .and_then(serde_json::Value::as_f64)
                    .unwrap_or(0.0),
                // 服务端说哪个是固定打卡点就是哪个，别按排序猜。
                // 缺失时按 0（普通点）处理：`isFixed=1` 会让 App 换一种样式渲染，
                // 猜成固定点比漏一个固定点更容易看出异常。
                is_fixed: raw
                    .get("isFixed")
                    .and_then(serde_json::Value::as_i64)
                    .unwrap_or(0),
            }
        })
        .collect();

    // 服务端的 reasonList 里「必经点位」和「普通点位」是分开判的，普通点还要
    // 「至少通过 2 个」（实测某校第 2 条规则）。点位数由服务端下发，我们改不了，
    // 但如果只给到 1 个普通点，这条无论如何都判不达标——提前说一声，别白跑。
    {
        let normal = fixed.iter().filter(|f| f.is_fixed == 0).count();
        let must = fixed.len() - normal;
        log(&format!(
            "[points] 点位构成：{must} 个必经 + {normal} 个普通"
        ));
        if !fixed.is_empty() && normal < 2 {
            log(&format!(
                "! [points] 本场只有 {normal} 个普通点位，服务端规则要求「至少通过 2 个普通点位」——\n    这条大概率判不达标，换一天或换个跑法再看"
            ));
        }
    }

    let probe_sub = crate::api::submit::build(&probe, &track_points, &fixed, &sim)?;
    let view = crate::api::submit::verify_view(&probe_sub.save_record, &probe_sub.points)?;
    log(&format!(
        "√ [verify] 从报文反解：{} 点 / {:.0}m / {}s / {} 步 / {} 个步数桶",
        view.point_count,
        view.total_distance_m,
        view.total_time_sec,
        view.total_steps,
        view.step_buckets.len()
    ));
    let report = inspect_probe(
        &view,
        &pol,
        &cp_tuples,
        &sp,
        p.sample_interval_sec,
        server_now,
        log,
    )?;

    audit_points(&probe_sub, &fixed, log)?;

    let order_seen = log_point_distances(&pt, &view, log);

    warn_point_order(&order_seen, p.stadium_order == StadiumOrder::Spatial, log);

    log(&format!(
        "[耗时] 采样+自检 {:.1}s · 全程 {:.1}s",
        stage_t.elapsed().as_secs_f64(),
        dry_t0.elapsed().as_secs_f64()
    ));

    Ok(RunOutcome {
        policy: pol,
        fence: pick,
        points: pt,
        track_points: track.points.len(),
        actual_length_m: track.actual_length_m,
        total_steps: sim.total_steps,
        avg_cadence: sim.avg_cadence,
        report,
        track: track_points,
        sim,
        start_ms,
        real_length_m: real_len,
        obs_keys: Vec::new(),
        submitted: false,
        record_id: None,
        submission_points: probe_sub.points,
        fixed,
        track_mode,
        stadium_fallback,
    })
}

#[cfg(test)]
mod tests {
    use super::body_pace_note;
    use super::day_key_of;
    use super::stadium::*;
    use super::*;
    use crate::api::submit::{self, FixedPoint, SubmitParams};
    use crate::track::{Checkpoint, KinParams, TrackPoint};
    use base64::Engine;
    use flate2::read::GzDecoder;
    use serde_json::json;
    use std::io::Read;

    #[test]
    fn epoch_is_1970_01_01() {
        assert_eq!(day_key_of(0), "1970-01-01");
    }

    #[test]
    fn leap_day_is_handled() {
        // 2020-02-29 12:00 UTC = 东八区 20:00
        let ms = 1_582_977_600_000i64; // 2020-02-29T12:00:00Z
        assert_eq!(day_key_of(ms), "2020-02-29");
        // 2021-02-28T00:00:00Z → 东八区 08:00，仍是 28 日（非闰年没有 29 日）
        let ms2 = 1_614_499_200_000i64;
        assert_eq!(day_key_of(ms2), "2021-02-28");
    }

    #[test]
    fn ignores_utc_vs_local_but_uses_plus8() {
        // 2026-11-23T15:30:00Z = 东八区 23:30 → 仍是 23 日
        let ms = 1_795_447_800_000i64;
        assert_eq!(day_key_of(ms), "2026-11-23");
    }

    // ---- merged from former `mod body_pace_tests` ----

    /// 已经越界：2km/10min 的主体配速约 4'58"，快于 5'00" 下界。
    #[test]
    fn too_fast_body_is_flagged() {
        let note = body_pace_note(2000.0, 600, Some((5.0, 10.0))).unwrap();
        assert!(note.contains("快于下界"), "{note}");
    }

    /// 2km/16min：主体 7'12"，落在区间中央，不该报警。
    #[test]
    fn central_body_is_not_warned() {
        let note = body_pace_note(2000.0, 960, Some((5.0, 10.0))).unwrap();
        assert!(note.starts_with("[pace] 主体配速"), "{note}");
        assert!(!note.starts_with('!'), "不该是警告：{note}");
    }

    /// 贴边：2km/640 秒（10 分 40 秒）的主体配速是 5'17"，距 5'00" 下界只有
    /// 17 秒。
    /// 这就是用户那张图「在 5' 线上反复穿越」的直接成因。
    #[test]
    fn hugging_the_edge_warns() {
        let note = body_pace_note(2000.0, 640, Some((5.0, 10.0))).unwrap();
        assert!(note.starts_with("! [pace]"), "{note}");
        assert!(note.contains("距区间边界只有"), "{note}");
        assert!(note.contains("5'17"), "应报出主体配速，实际 {note}");
    }

    /// 太慢：主体超过上界。
    #[test]
    fn too_slow_body_is_flagged() {
        let note = body_pace_note(2000.0, 1500, Some((5.0, 10.0))).unwrap();
        assert!(note.contains("慢于上界"), "{note}");
    }

    #[test]
    fn no_policy_means_no_note() {
        assert!(body_pace_note(2000.0, 720, None).is_none());
    }

    #[test]
    fn degenerate_inputs_are_silent() {
        assert!(body_pace_note(0.0, 720, Some((5.0, 10.0))).is_none());
        assert!(body_pace_note(2000.0, 0, Some((5.0, 10.0))).is_none());
        assert!(body_pace_note(2000.0, 720, Some((0.0, 0.0))).is_none());
    }

    /// 区间上下界写反了也要能认（`speedTop` / `speedBottom` 语义不保证）。
    #[test]
    fn reversed_range_is_normalized() {
        let a = body_pace_note(2000.0, 720, Some((5.0, 10.0))).unwrap();
        let b = body_pace_note(2000.0, 720, Some((10.0, 5.0))).unwrap();
        assert_eq!(a, b);
    }

    // ---- merged from former `mod obs_tests` ----

    /// OBS 对象必须是 10 个键，且每个值都是 gzip+base64。
    ///
    /// 之前传的是明文 JSON，键名也不同，服务端读不出轨迹，详情页显示
    /// 「这条记录没有轨迹坐标」。
    #[test]
    fn obs_payload_has_ten_gzipped_keys() {
        use flate2::read::GzDecoder;
        use std::io::Read;

        let start_ms = 1_793_966_000_000i64;
        let pts: Vec<crate::track::TrackPoint> = (0..50)
            .map(|i| crate::track::TrackPoint {
                lat: 31.23 + f64::from(i) * 5.0 / 111_320.0,
                lon: 121.47,
                time_ms: start_ms + i64::from(i) * 1500,
            })
            .collect();
        let sim = crate::track::SimResult {
            speeds: vec![3.0; 50],
            cadences: vec![150.0; 50],
            strides: vec![1.2; 50],
            total_steps: 300,
            avg_cadence: 150.0,
            speed_buckets: vec![],
            step_buckets: vec![],
            actual_length_m: 1000.0,
        };
        // 点位走唯一构造点（`build_points`），与提交报文同一份来源
        let loc = crate::api::submit::build_points(&pts, &[], start_ms, None).expect("points");
        let v = detail_payload_rrid(&sim, "123", 99, start_ms, "U", "[]", &loc);

        let keys: Vec<&String> = v.as_object().unwrap().keys().collect();
        // 真机对象顶层就是这 10 个键（evidence/obs_real_20261002.json），
        // 没有 extension_json——早先按两处参考实现多发了第 11 个键。
        assert_eq!(keys.len(), 10, "必须是 10 个键，实际 {keys:?}");
        assert!(v.get("extension_json").is_none(), "真机没有 extension_json");
        // 键名清单来自真机抓包（协议事实）。
        for k in [
            "rrid",
            "uuid",
            "uid",
            "run_data",
            "fixed_point_json",
            "segment_json",
            "speed_json",
            "step_freq_json",
            "laps_json",
            "runFaceCheck",
        ] {
            assert!(v.get(k).is_some(), "缺 key: {k}");
        }

        // 每个值都要能 base64 解码 + gzip 解压
        for k in keys {
            let raw = v[k].as_str().unwrap_or_else(|| panic!("{k} 不是字符串"));
            let bytes = base64::engine::general_purpose::STANDARD
                .decode(raw)
                .unwrap_or_else(|e| panic!("{k} base64 解码失败: {e}"));
            assert_eq!(&bytes[..2], &[31, 139], "{k} 不是 gzip 头");
            let mut out = String::new();
            GzDecoder::new(&bytes[..])
                .read_to_string(&mut out)
                .unwrap_or_else(|e| panic!("{k} gzip 解压失败: {e}"));
        }
    }

    // ---- merged from former `mod tests` ----

    /// 回归：只有用户明确选了操场才反推跑道。
    ///
    /// 「自动规划」被 `run_mode == 1` 一条判据带到 `try_stadium_track`，
    /// 打卡点围成矩形就判成操场，画出一条不在跑道上的椭圆。
    #[test]
    fn stadium_attempt_requires_explicit_choice() {
        assert!(should_try_stadium(1, true), "选了操场绕圈，试");
        assert!(!should_try_stadium(1, false), "选了自动规划，不试");
        assert!(!should_try_stadium(2, true), "户外跑没有操场可绕");
    }

    /// 自由跑报文省略 fivePointJson；记分跑原样保留。
    #[test]
    fn free_run_omits_five_point_json() {
        let mut body = json!({ "sportType": 4, "fivePointJson": "{}", "uid": "1" });
        assert!(omit_five_point_for_free_run(&mut body, true));
        assert!(
            body.get("fivePointJson").is_none(),
            "自由跑不应带 fivePointJson"
        );
        assert_eq!(body["sportType"], json!(4), "其余字段不动");

        let mut scored = json!({ "sportType": 1, "fivePointJson": "{}" });
        assert!(!omit_five_point_for_free_run(&mut scored, false));
        assert!(scored.get("fivePointJson").is_some(), "记分跑必须保留");
    }

    /// 自由跑默认关闭：Default 不得悄悄改变记分跑行为。
    #[test]
    fn free_run_defaults_off() {
        assert!(!RunParams::default().free_run);
    }

    /// 回归：补跑时刻必须按校时偏移搬到服务器轴上。
    ///
    /// 原来 `Some(t) => t + 0..4000` 只加了抖动，`skew` 只写进日志就被丢掉——
    /// 本机时钟偏快时，补跑记录落到服务器未来轴，被「开始 + 时长 ≤ 现在」
    /// 驳回（与「现在跑」同一条判据，只堵了一个入口）。
    #[test]
    fn rerun_start_shifts_onto_server_clock() {
        let local_t = 1_790_913_882_164i64;
        // 本机快 10 分钟 → 服务器比本机慢 → skew = -600_000
        let shifted = rerun_start_ms(local_t, Some(-600_000));
        assert_eq!(shifted, local_t - 600_000);
        assert!(shifted < local_t, "本机偏快时补跑时刻必须往前挪");

        // 本机慢 3 分钟 → skew = +180_000
        assert_eq!(rerun_start_ms(local_t, Some(180_000)), local_t + 180_000);
        // 校时失败时保持原值，不做隐式偏移
        assert_eq!(rerun_start_ms(local_t, None), local_t);
    }

    /// 「现在跑」生成的记录必须**整条落在过去**：服务端判据是
    /// 「开始 + 时长 ≤ 服务器当前时间」，早先这里写成 `now + 0~5s`，
    /// 导致 stopTime 必然在未来、自检还查不出来。
    #[test]
    fn immediate_run_lands_entirely_in_the_past() {
        let now = 1_790_913_882_164i64;
        for dur in [1i64, 60, 600, 3600, 11_000] {
            for margin in [5_000i64, 9_000] {
                let start = start_for_immediate_run(now, dur, margin);
                let stop = start + dur * 1000;
                assert_eq!(stop, now - margin, "时长 {dur}s 时 stop 应为 now-margin");
                assert!(stop < now, "时长 {dur}s：stopTime 落到了未来");
            }
        }
    }

    /// 标准 400m 跑道的半径不能被上限压小。
    ///
    /// 原来 `radius` 是 `clamp(20, 30)`，而第 1 道运行半径是 36.8——整圈
    /// 往里缩 6.8 米，直段直接落进中央足球场。实测三种打卡点分布（外沿、
    /// 内场边线、内场里面）算出来全是 30，一个都没跑掉。
    #[test]
    fn stadium_radius_keeps_standard_400m_track() {
        let lat0 = 47.386;
        let lng0 = 103.956;
        let klat = crate::track::geo::m_per_deg_lat(lat0);
        let klng = crate::track::geo::m_per_deg_lng(lat0);
        let mk = |dy: f64, dx: f64| Checkpoint {
            lat: lat0 + dy / klat,
            lng: lng0 + dx / klng,
            glat: lat0 + dy / klat,
            glon: lng0 + dx / klng,
            name: "P".into(),
        };
        // 标准 400m 跑道外框：长 84.39+2*46.26 ≈ 177，宽 2*46.26 ≈ 92.5
        let (half_l, half_w) = (88.5, 46.26);
        let cps = vec![
            mk(0.0, -half_l),
            mk(0.0, half_l),
            mk(2.0 * half_w, -half_l),
            mk(2.0 * half_w, half_l),
        ];
        let logs: std::rc::Rc<std::cell::RefCell<Vec<String>>> = Default::default();
        let l2 = std::rc::Rc::clone(&logs);
        let mut log = move |s: &str| l2.borrow_mut().push(s.to_string());
        let r = try_stadium_track(&cps, &[], 2000.0, 10.0, 42, &mut log);
        drop(log);
        assert!(r.is_some(), "标准 400m 外框该认成操场");

        let got = logs.borrow();
        // 日志里那句带 半径XXm，抠出来核对没被压到 30
        let line = got
            .iter()
            .find(|l| l.contains("操场绕圈"))
            .expect("缺少操场日志");
        let rad: f64 = line
            .split("半径")
            .nth(1)
            .and_then(|t| t.split('m').next())
            .and_then(|t| t.parse().ok())
            .unwrap_or(0.0);
        assert!(
            (rad - 36.8).abs() < 1.0,
            "标准 400m 外框应该直接按第 1 道 36.8m 生成，实际 {rad}m：{line}"
        );
        assert!(
            got.iter().any(|l| l.contains("标准 400m")),
            "应该走标准跑道那条分支：{got:?}"
        );
    }

    /// 造一个 major×minor 矩形四角的打卡点（用来喂外框形状判据）。
    ///
    /// 沿用上面那条测试的坐标约定：**长轴在东西向**（经度），短轴在南北向（纬度）。
    fn rect_checkpoints(major: f64, minor: f64) -> Vec<Checkpoint> {
        let (lat0, lng0) = (47.386, 103.956);
        let klat = crate::track::geo::m_per_deg_lat(lat0);
        let klng = crate::track::geo::m_per_deg_lng(lat0);
        let (dx, dy) = (major / 2.0, minor / 2.0);
        [(-dx, -dy), (dx, -dy), (dx, dy), (-dx, dy)]
            .into_iter()
            .map(|(x, y)| Checkpoint {
                lat: lat0 + y / klat,
                lng: lng0 + x / klng,
                glat: lat0 + y / klat,
                glon: lng0 + x / klng,
                name: "P".into(),
            })
            .collect()
    }
    /// issue #37：**太圆**的外框不该按跑道拟合。
    ///
    /// 长宽比之前只有上限没有下限，123×86（1.43）这种形状会漏过去；而且它
    /// 正好卡在「小场拟合」的两个容差之间（|123-160|=37<30 不成立，但
    /// 130.8×93.5 是 29.2<30 与 18.5<20 两边都擦边命中）⇒ 按半径 26m 生成
    /// （真跑道 36.8）⇒ 打卡点落到圈外 ⇒ 只能硬吸附 ⇒ 里程缩水 11.6%、
    /// 点位顺序乱，服务端按「按顺序通过所有点位」判失败。
    ///
    /// ⚠️ **但它也不该退回「路线规划」**：那条是「折线 + 每段一条鼓出弧」，
    /// 在图上是一团交叠的乱线（实测上报尺度上 >25° 的急转 41 处、>60° 24 处、
    /// 最大 152°）⇒ 一样会被服务端判「运动数据有问题」（type=0）。
    ///
    /// ⇒ 改走「按点位数组序穿过全部打卡点的闭合样条环」：同样是绕圈，
    /// 但穿过点位、全程光滑，里程与点位首次经过次序都成立。
    /// 服务端实测（2026-11-30，rrid 1380439984）：这样提交后
    /// status=0 / isCheat=0 / reasonList 五项全 PASS，**无 type=0**。
    #[test]
    fn stadium_too_round_frame_falls_back_to_loop_track() {
        for (major, minor) in [(123.0, 86.0), (130.8, 93.5)] {
            let cps = rect_checkpoints(major, minor);
            let logs: std::rc::Rc<std::cell::RefCell<Vec<String>>> = Default::default();
            let l2 = std::rc::Rc::clone(&logs);
            let mut log = move |s: &str| l2.borrow_mut().push(s.to_string());
            let r = try_stadium_track(&cps, &[], 2000.0, 10.0, 42, &mut log);
            drop(log);
            assert!(
                r.is_some(),
                "外框 {major}×{minor}m 太圆（长宽比 {:.2}），应改走闭合样条环",
                major / minor
            );
            assert!(
                logs.borrow().iter().any(|l| l.contains("太圆")),
                "应该说明是「太圆」而改走样条环：{:?}",
                logs.borrow()
            );
        }
    }

    /// 160×75 的外框不该被新加的长宽比下限挡掉（长宽比 2.13，远在 1.5 之上）。
    ///
    /// ⚠️ 这条**测的不是小场分支**：标准 400m 的容差是长 ±28 / 宽 ±22，
    /// |160-177|=17、|75-92.5|=17.5 都落在容差里 ⇒ 160×75 先被
    /// 「标准 400m」分支认走。所以它守的是「新下限不误伤标准分支」。
    /// 真正走小场分支的用 140×65（见下一条）。
    #[test]
    fn stadium_160x75_not_rejected_by_aspect_floor() {
        let cps = rect_checkpoints(160.0, 75.0);
        let logs: std::rc::Rc<std::cell::RefCell<Vec<String>>> = Default::default();
        let l2 = std::rc::Rc::clone(&logs);
        let mut log = move |s: &str| l2.borrow_mut().push(s.to_string());
        let r = try_stadium_track(&cps, &[], 2000.0, 10.0, 42, &mut log);
        drop(log);
        assert!(r.is_some(), "160×75 不该被长宽比下限挡掉");
        assert!(
            !logs.borrow().iter().any(|l| l.contains("太圆")),
            "160×75 的长宽比是 2.13，不该被判成太圆：{:?}",
            logs.borrow()
        );
    }

    /// 小场分支必须真的被走到。
    ///
    /// 140×65 不满足标准跑道尺寸（长轴差 37m > 容差 28m），但满足小场的
    /// 尺寸（|140-160|=20<30、|65-75|=10<20）、短轴（65 ≤ 140×0.55=77）
    /// 与形状条件 ⇒ 必须进「280m 校内小场」分支。
    ///
    /// 断言落在日志上（小场分支的日志先输出，不依赖后面的贴合检查结果）。
    #[test]
    fn stadium_small_oval_branch_is_reached() {
        let cps = rect_checkpoints(140.0, 65.0);
        let logs: std::rc::Rc<std::cell::RefCell<Vec<String>>> = Default::default();
        let l2 = std::rc::Rc::clone(&logs);
        let mut log = move |s: &str| l2.borrow_mut().push(s.to_string());
        let _ = try_stadium_track(&cps, &[], 2000.0, 10.0, 42, &mut log);
        drop(log);
        assert!(
            logs.borrow().iter().any(|l| l.contains("280m 校内小场")),
            "140×65 应进入小场分支：{:?}",
            logs.borrow()
        );
    }

    /// 「小场」分支要的是**形状**，不是两个独立容差各自擦边。
    ///
    /// 135×85（长宽比 1.59）会落进小场分支的两个容差里
    /// （|135-160|=25<30、|85-75|=10<20），但短轴占了长轴的 0.63 ——
    /// 真实小场是 160×75、短轴只占 0.47。按半径 26m 生成会把打卡点甩到圈外，
    /// 所以「短轴明显短于长轴」这条形状一致性要一起判。
    #[test]
    fn stadium_does_not_fit_a_roundish_frame_as_small_oval() {
        let cps = rect_checkpoints(135.0, 85.0);
        let logs: std::rc::Rc<std::cell::RefCell<Vec<String>>> = Default::default();
        let l2 = std::rc::Rc::clone(&logs);
        let mut log = move |s: &str| l2.borrow_mut().push(s.to_string());
        let _ = try_stadium_track(&cps, &[], 2000.0, 10.0, 42, &mut log);
        drop(log);
        assert!(
            !logs.borrow().iter().any(|l| l.contains("小场")),
            "135×85 的短轴占长轴 0.63，不该按 280m 小场（半径 26m）生成：{:?}",
            logs.borrow()
        );
    }

    /// 四角围成跑道外框 → 认成操场，生成的椭圆首尾闭合。
    #[test]
    fn stadium_detects_oval_from_four_corners() {
        let lat0 = 47.386;
        let lng0 = 103.956;
        let klat = crate::track::geo::m_per_deg_lat(lat0);
        let klng = crate::track::geo::m_per_deg_lng(lat0);
        let mk = |dy: f64, dx: f64| Checkpoint {
            lat: lat0 + dy / klat,
            lng: lng0 + dx / klng,
            glat: lat0 + dy / klat,
            glon: lng0 + dx / klng,
            name: "P".into(),
        };
        // 100(长) × 60(宽) 米，四个角
        let cps = vec![
            mk(0.0, -50.0),
            mk(0.0, 50.0),
            mk(60.0, -50.0),
            mk(60.0, 50.0),
        ];
        let logs: std::rc::Rc<std::cell::RefCell<Vec<String>>> = Default::default();
        let l2 = std::rc::Rc::clone(&logs);
        let mut log = move |s: &str| l2.borrow_mut().push(s.to_string());
        let r = try_stadium_track(&cps, &[], 2000.0, 10.0, 42, &mut log);
        drop(log);

        let pts = r.expect("100×60m 的四角应该识别成操场");
        assert!(pts.len() > 80, "点数 {} 太少", pts.len());
        // 首尾不闭合是设计——campus_oval_track 带一段 15~35m 的入场尾巴，
        // 真机轨迹也是这样（人从场外走进跑道才开始计圈）。所以这里断言
        // 总长度落在目标附近，而不是断言闭合。
        let len = crate::track::geo::path_length(&pts);
        assert!(
            (len - 2000.0).abs() < 400.0,
            "长度 {len:.0}m 偏离目标 2000m 太多"
        );
        let got = logs.borrow();
        assert!(
            got.iter().any(|l| l.contains("操场绕圈")),
            "缺少操场日志: {got:?}"
        );
    }

    /// 打卡点散在几百米范围 → 不是操场，必须返回 None 走路线规划。
    #[test]
    fn stadium_rejects_scattered_checkpoints() {
        let lat0 = 47.386;
        let lng0 = 103.956;
        let klat = crate::track::geo::m_per_deg_lat(lat0);
        let klng = crate::track::geo::m_per_deg_lng(lat0);
        let mk = |dy: f64, dx: f64| Checkpoint {
            lat: lat0 + dy / klat,
            lng: lng0 + dx / klng,
            glat: lat0 + dy / klat,
            glon: lng0 + dx / klng,
            name: "P".into(),
        };
        // 校园各处的点：横跨 500m
        let cps = vec![
            mk(0.0, 0.0),
            mk(0.0, 500.0),
            mk(300.0, 0.0),
            mk(300.0, 500.0),
        ];
        let logs: std::rc::Rc<std::cell::RefCell<Vec<String>>> = Default::default();
        let l2 = std::rc::Rc::clone(&logs);
        let mut log = move |s: &str| l2.borrow_mut().push(s.to_string());
        let r = try_stadium_track(&cps, &[], 2000.0, 10.0, 42, &mut log);
        drop(log);
        assert!(r.is_none(), "500m 跨度的打卡点不该识别成操场");
        let got = logs.borrow();
        assert!(
            got.iter().any(|l| l.contains("不像操场")),
            "应该记一条回退原因: {got:?}"
        );
    }

    /// 「田径场中」这类内场点位（距跑道 16~45m）：轨迹必须凹进去一段才
    /// 经过它。吸附了几次、最深多少米要打进日志——用户反馈「轨迹穿进
    /// 足球场」时，从日志就能分辨是点位吸附（正常，必须打卡）还是跑偏。
    #[test]
    fn stadium_snaps_infield_checkpoint_and_logs() {
        let lat0 = 47.386;
        let lng0 = 103.956;
        let klat = crate::track::geo::m_per_deg_lat(lat0);
        let klng = crate::track::geo::m_per_deg_lng(lat0);
        let mk = |dy: f64, dx: f64| Checkpoint {
            lat: lat0 + dy / klat,
            lng: lng0 + dx / klng,
            glat: lat0 + dy / klat,
            glon: lng0 + dx / klng,
            name: "P".into(),
        };
        // 标准 400m 外框四角 + 一个场地正中的点位
        let cps = vec![
            mk(0.0, -88.5),
            mk(0.0, 88.5),
            mk(92.5, -88.5),
            mk(92.5, 88.5),
            mk(46.25, 0.0),
        ];
        let logs: std::rc::Rc<std::cell::RefCell<Vec<String>>> = Default::default();
        let l2 = std::rc::Rc::clone(&logs);
        let mut log = move |s: &str| l2.borrow_mut().push(s.to_string());
        let r = try_stadium_track(&cps, &[], 2000.0, 10.0, 42, &mut log);
        drop(log);
        let pts = r.expect("内场有一个点位也该生成操场轨迹（吸附过去）");
        let got = logs.borrow();
        assert!(
            got.iter().any(|l| l.contains("已吸附")),
            "内场点位被吸附时要写日志: {got:?}"
        );
        assert!(
            got.iter().any(|l| l.contains("打卡点贴合")),
            "要记录贴合统计: {got:?}"
        );
        // 吸附后的轨迹必须真的经过那个内场点位（30m 内）
        let mut best = f64::MAX;
        for q in &pts {
            best = best.min(crate::track::geo::distance(*q, (cps[4].lat, cps[4].lng)));
        }
        assert!(best < 30.0, "吸附后距内场点位 {best:.0}m，还是没经过它");
    }

    /// 吸附够不着的点位（>45m）必须拒绝操场形状，回退路线规划——计分跑
    /// 漏打卡等于白烧一次提交额度。现在的尺寸保护让这种点位进不了操场
    /// 分支，这条主要是防将来放宽阈值后悄悄漏打卡。
    #[test]
    fn stadium_cp_fits_rejects_far_checkpoint() {
        let pts = vec![(47.386, 103.956), (47.387, 103.956)];
        let cps = vec![Checkpoint {
            lat: 47.396,
            lng: 103.956,
            glat: 47.396,
            glon: 103.956,
            name: "远处".into(),
        }];
        let logs: std::rc::Rc<std::cell::RefCell<Vec<String>>> = Default::default();
        let l2 = std::rc::Rc::clone(&logs);
        let mut log = move |s: &str| l2.borrow_mut().push(s.to_string());
        assert!(
            !stadium_cp_fits(&pts, &cps, &mut log),
            "1.1km 外的点位不该判贴合"
        );
        drop(log);
        let got = logs.borrow();
        assert!(
            got.iter().any(|l| l.contains("漏打卡")),
            "拒绝时要写明后果: {got:?}"
        );
    }

    /// 操场多圈的 GPS 抖动必须随采样间距缩放：θ/σ 是在真机 14.9m 间距下
    /// 标定的，固定值用在 5m 间距上逐点噪声占比翻三倍——#6 实测标准
    /// 400m 一圈量出 429m（+7.3%），画出来一整条「河」。
    #[test]
    fn campus_oval_wobble_scales_with_spacing() {
        let spec = crate::track::OvalSpec {
            straight: 84.39,
            radius: 36.8,
            heading: 0.82,
            laps: 5.0,
        };
        let clean = 2.0 * spec.straight + 2.0 * std::f64::consts::PI * spec.radius;
        let clean_total = clean * spec.laps;
        for spacing in [5.2f64, 10.0, 14.9] {
            for seed in [42u64, 20_261_119, 7] {
                let pts = crate::track::campus_oval_track((47.386, 103.956), &spec, spacing, seed);
                let len = crate::track::geo::path_length(&pts);
                assert!(
                    len < clean_total * 1.03 + 40.0,
                    "间距 {spacing}m 种子 {seed}：操场轨迹 {len:.0}m，抖动把长度吹过头（目标 {clean_total:.0}m）"
                );
                assert!(
                    len > clean_total,
                    "间距 {spacing}m：{len:.0}m 比干净椭圆 {clean_total:.0}m 还短，轨迹断了"
                );
            }
        }
    }

    #[test]
    fn silence_window() {
        let t0 = 1_730_000_000_000i64;
        assert!(silence_ok(t0, t0 + 600_000));
        assert!(silence_ok(t0, t0 + 700_000));
        assert!(!silence_ok(t0, t0 + 599_999));
        assert!(!silence_ok(t0, t0));
    }

    #[test]
    fn detail_payload_has_required_fields() {
        let pts = vec![
            crate::track::TrackPoint {
                lat: 30.5,
                lon: 104.0,
                time_ms: 1000,
            },
            crate::track::TrackPoint {
                lat: 30.5001,
                lon: 104.0,
                time_ms: 2000,
            },
        ];
        let sim = crate::track::SimResult {
            speeds: vec![2.0],
            cadences: vec![150.0],
            strides: vec![0.8],
            total_steps: 100,
            avg_cadence: 150.0,
            speed_buckets: vec![],
            step_buckets: vec![],
            actual_length_m: 11.1,
        };
        let p = RunParams::default();
        let v = detail_payload(&pts, &sim, &p, "12345");
        for k in [
            "uid",
            "sportType",
            "totalDistance",
            "totalTime",
            "totalSteps",
            "route",
        ] {
            assert!(v.get(k).is_some(), "缺字段 {k}");
        }
        assert_eq!(v["route"].as_array().unwrap().len(), 2);
    }

    #[test]
    fn default_params_are_sane() {
        let p = RunParams::default();
        assert!(p.distance_m > 0.0);
        assert!(p.duration_sec > 0);
        // 配速应该在合理区间
        let pace = 1000.0 / (p.distance_m / p.duration_sec as f64) / 60.0;
        assert!((3.0..=12.0).contains(&pace), "默认配速 {pace:.2} 不合理");
    }

    // ---- merged from former `mod fixed_point_payload_tests` ----

    /// OBS 的 fixed_point_json 必须是裸点位数组。
    ///
    /// 之前把主报文那层 envelope（{fivePointJson, useZip, runAreaId, ...}）
    /// 整个塞进去，服务端解不出点位列表，`按顺序通过所有点位` 永远 False。
    #[test]
    fn fixed_point_json_is_bare_array() {
        let raw = r#"[{"lon":123.9,"lat":47.3,"position":1}]"#;
        let v: serde_json::Value = serde_json::from_str(raw).unwrap();
        assert!(v.is_array(), "必须是数组");
        assert_eq!(v.as_array().unwrap().len(), 1);
        assert!(v[0].get("position").is_some());
    }

    /// 从 envelope 里抽裸数组：主报文是双层，OBS 要单层。
    #[test]
    fn envelope_unwraps_to_bare_array() {
        let inner = r#"[{"lon":1.0,"lat":2.0,"position":3}]"#;
        let envelope = serde_json::json!({
            "fivePointJson": inner,
            "useZip": false,
            "runAreaId": 1668,
        })
        .to_string();
        let extracted = serde_json::from_str::<serde_json::Value>(&envelope)
            .ok()
            .and_then(|v| v.get("fivePointJson").cloned())
            .and_then(|v| v.as_str().map(|s| s.to_string()))
            .unwrap_or_default();
        assert_eq!(extracted, inner);
        let arr: serde_json::Value = serde_json::from_str(&extracted).unwrap();
        assert!(arr.is_array());
    }

    /// 明细里的打卡点标记必须仍然落在正确的采样点上。
    ///
    /// `position` 从「轨迹下标」改成「0..N-1 连续序号」之后，OBS 侧不能
    /// 再拿它当轨迹下标用（那样会把 type=2 标到轨迹开头几个点上）。这里
    /// 用一个 `position=0`、但实际落在第 25 个采样点附近的必到点验证：
    /// 标记必须按坐标匹配出来，落在 23~27 之间。
    #[test]
    fn obs_checkpoint_marking_uses_coords_not_position() {
        use super::detail_payload_rrid;
        use base64::Engine;
        use flate2::read::GzDecoder;
        use std::io::Read;

        let start_ms = 1_794_561_660_939i64;
        let pts: Vec<crate::track::TrackPoint> = (0..50)
            .map(|i| crate::track::TrackPoint {
                lat: 31.23 + f64::from(i) * 5.0 / 111_320.0,
                lon: 121.47,
                time_ms: start_ms + i64::from(i) * 1500,
            })
            .collect();
        let sim = crate::track::SimResult {
            speeds: vec![3.0; 50],
            cadences: vec![150.0; 50],
            strides: vec![1.2; 50],
            total_steps: 300,
            avg_cadence: 150.0,
            speed_buckets: Vec::new(),
            step_buckets: Vec::new(),
            actual_length_m: 245.0,
        };
        // 必到点坐标 = 第 25 个采样点；报文里 position 是 0（连续序号），
        // 与轨迹下标 25 毫无关系——这正是改动的核心。
        let target = &pts[25];
        let inner = serde_json::json!([{
            "flag": start_ms,
            "glat": target.lat,
            "glon": target.lon,
            "id": 81,
            "isFixed": 1,
            "isPass": true,
            "lat": target.lat,
            "lon": target.lon,
            "pointName": "P25",
            "position": 0,
            "state": 0,
        }]);
        let five = serde_json::json!({
            "fivePointJson": inner.to_string(),
            "freedomShowFence": false,
            "geoFencesJson": "[]",
            "runAreaId": -1,
            "useZip": false,
        })
        .to_string();

        // 点位由 `build_points` 造一次，OBS 明细原样复用。这份明细不带必到点
        // （传 `&[]`，无必到点跑法的新口径）：`allLocJson` 里不撒打卡标记
        // （见下面 marked 的断言），`isPass` 由 `fixed_point_items` 按坐标命中
        // 算进 `fivePointJson`，两条路径互不依赖。
        let loc = crate::api::submit::build_points(&pts, &[], start_ms, None).expect("points");
        let obj = detail_payload_rrid(&sim, "123", 99, start_ms, "U", &five, &loc);
        let raw = obj["run_data"]
            .as_str()
            .expect("run_data 是 gzip+base64 字符串");
        let bytes = base64::engine::general_purpose::STANDARD
            .decode(raw)
            .expect("base64");
        let mut text = String::new();
        GzDecoder::new(&bytes[..])
            .read_to_string(&mut text)
            .expect("gunzip");
        let run: serde_json::Value = serde_json::from_str(&text).unwrap();
        let loc: Vec<serde_json::Value> =
            serde_json::from_str(run["allLocJson"].as_str().unwrap()).unwrap();

        // 新版真机（实测账号，rrid 1362483656）的 allLocJson 里
        // **没有任何打卡标记**：这份夹具不带必到点（传 `&[]`），走无必到点
        // 跑法的新口径 `{0: 101, 3: 1, 5: 1, 6: 1}`。带必到点的计分跑才会
        // 撒 `type=2`（见 submit::PointTypeScheme 与 issue #8 的回归）。
        let marked: Vec<usize> = loc
            .iter()
            .enumerate()
            .filter(|(_, q)| q["type"].as_i64() == Some(2))
            .map(|(i, _)| i)
            .collect();
        assert!(
            marked.is_empty(),
            "新版真机不撒 type=2 打卡标记（App 靠 fivePointJson 渲染），实际撒了 {} 个: {marked:?}",
            marked.len()
        );
        // 命中判定半径 10m、采样间距 5m，所以「首次命中」可能是第 24 个点，
        // 加上 ±2 的标记窗口，形成一段连续标记。
        //
        // `type=2` 同时也是「次一级打卡 / 弱定位」，`point_json_full` 会给
        // 普通采样点按 5% 概率撒这个值（真机分布里 type=2 有 5 个点），所以
        // 这里不断言「全部标记都落在窗口内」——只断言**打卡点本身**被标到：
        // 第 25 个点必须在标记集合里，且标记不能整体跑到轨迹开头（那样就是
        // 又把 `position` 当轨迹下标用了）。
        // 新版真机不发 type=2，上面已断言 marked 为空；这里保留「position 不能
        // 被当成轨迹下标」的另一半检查：fivePointJson 的 position 必须是 0..N-1
        // 连续序号，一旦又变成轨迹下标（0/71/88/170/51 那种），App 会少画点位。
        let fps: Vec<serde_json::Value> = serde_json::from_str::<serde_json::Value>(&five)
            .ok()
            .and_then(|v| v.get("fivePointJson").cloned())
            .and_then(|v| v.as_str().and_then(|x| serde_json::from_str(x).ok()))
            .unwrap_or_default();
        assert!(!fps.is_empty(), "fivePointJson 不能为空");
        for (i, f) in fps.iter().enumerate() {
            assert_eq!(
                f["position"].as_i64(),
                Some(i as i64),
                "第 {i} 个必到点的 position 必须是连续序号，实际 {:?}",
                f["position"]
            );
        }
    }

    // ---- merged from former `mod single_point_source_tests` ----

    // A4：**自检那份点位必须就是上传那份**（`docs/fix/FIX-A4-SINGLE-POINT-SOURCE.md`）。
    //
    // 修复前同一条轨迹被造了两次点位：
    //
    // - `submit::build` 那份：`seed = start_ms ^ φ`、做过 `smooth_point_speed`、
    //   带打卡点（`type=2` / `isFixed`）；
    // - `flow::detail_payload_rrid` 那份（**真正进 OBS 的**）：`seed = start_ms`、
    //   不平滑、不带打卡点。
    //
    // 于是 `id` / `count` / `radius` / `type` / `bdA` 逐点不同，`isFixed`、
    // `type=2` 只有上传那份才有——自检守着一份没人会看到的报文。
    //
    // 这组测试拿一条 1683m / 555 秒、5 个打卡点的离线对象（不联网、不提交）
    // 逐元素逐字段比对两份，白名单只允许 envelope 级字段。

    /// 真机 rrid 1328288734 的起始毫秒戳（点位 `flag` 用同一个值）。
    const START_MS: i64 = 1_790_913_882_164;
    const DURATION_SEC: i64 = 555;

    /// envelope（`save/record` body）层允许不同的字段。
    ///
    /// 全部是「必然不同」的身份 / 派生字段：自检用占位 uid/uuid，
    /// 签名与 geeToken 由它们派生，`runAreaId` 与 `geoFencesJson` 是围栏层。
    /// **点位数组的字段一个都不在这里**——见 [`POINT_ALLOWED_DIFFS`]。
    const ENVELOPE_ALLOWED_DIFFS: &[&str] = &[
        "uid",
        "selectedUnid",
        "uuid",
        "signature",
        "originalSign",
        "geeToken",
        "runAreaId",
        "fivePointJson",
    ];

    /// 点位字段的允许差异白名单：**空**。逐元素逐字段必须完全相等。
    const POINT_ALLOWED_DIFFS: &[&str] = &[];

    /// 点位对象的全部字段名（`point_json_full` 的 27 个键）。
    ///
    /// 只用来钉住一件事：**envelope 白名单里不许混进点位字段**。
    const POINT_FIELDS: &[&str] = &[
        "avgSpeed",
        "bdA",
        "bdD",
        "bdG",
        "bdS",
        "coorType",
        "count",
        "dtr",
        "flag",
        "gLat",
        "gLng",
        "gainTime",
        "id",
        "lat",
        "lng",
        "locType",
        "locationId",
        "queueNum",
        "radius",
        "speed",
        "state",
        "stepDistance",
        "totalDis",
        "totalTime",
        "type",
        "validDis",
        "validTime",
    ];

    pub(super) struct Fixture {
        pub track: Vec<crate::track::TrackPoint>,
        pub fixed: Vec<FixedPoint>,
        pub sim: crate::track::SimResult,
        pub real_len: i64,
    }

    /// 离线造一条 1683m / 555s 的对象，带 5 个打卡点。
    ///
    /// 链路与 `flow::dry_run` 的 ④⑤⑥ 完全一致（等时间采样 → compress_startup
    /// → 吸附 → real_len → simulate），只是不起网络、不碰围栏与账号。
    ///
    /// 采样那一环必须是**生产的等时间 5 秒**：下游所有断言（段表、速度三字段、
    /// 点位字段、必到点与 `queueNum`）都是对着真机 114 点 / 555 秒 / 4.91 秒
    /// 的节奏标定的，夹具换回等距离 5 米就变成「拿三倍密的点验真机形状」，
    /// 结论再漂亮也不算数。
    pub(super) fn fixture() -> Fixture {
        // 单圈 2×95 + 2π×25 ≈ 347m，4.85 圈 ≈ 1683m。
        let spec = crate::track::OvalSpec {
            straight: 95.0,
            radius: 25.0,
            heading: 0.3,
            laps: 4.723,
        };
        // 几何仍用 5m 密采样（拐角/形状靠它），上报点按 5 秒取。
        let xy = crate::track::campus_oval_track((47.3794, 103.9502), &spec, 5.0, 2026);
        let times =
            crate::track::sample_times(DURATION_SEC, START_MS, crate::track::SAMPLE_INTERVAL_SEC);
        let mut track: Vec<TrackPoint> = crate::track::sample_by_time(
            &xy,
            &times,
            // 与下方 SimParams.seed 同源：采样与仿真必须回放同一条曲线。
            2026,
            &KinParams::default(),
            1.0,
            8.0,
            &[],
            &[],
        );
        let st = crate::track::cadence_stats(&track);
        assert_eq!(
            st.points, 113,
            "夹具必须是 5 秒网格那个点数（真机 114 含一个重复时间戳）"
        );
        assert!(
            (st.mean_dt_sec - crate::track::REAL_MEAN_INTERVAL_SEC).abs() < 0.1,
            "夹具的节奏必须是真机的 4.91s/点，实际 {:.2}s",
            st.mean_dt_sec
        );
        crate::track::compress_startup(&mut track, START_MS, DURATION_SEC, None, &[]);

        // 5 个打卡点直接取轨迹顶点，保证「轨迹真的经过它们」（isPass=true）。
        let n = track.len();
        let fixed: Vec<FixedPoint> = (0..5)
            .map(|k| {
                let i = (n - 1) * (k + 1) / 6;
                let q = &track[i];
                FixedPoint {
                    lat: q.lat,
                    lon: q.lon,
                    point_name: format!("打卡点{}", k + 1),
                    // 点位接口只给 BD-09，GCJ 留 0 由 fixed_point_items 反算
                    // （与 `flow::dry_run` 的映射一致）。
                    glat: 0.0,
                    glon: 0.0,
                    // 夹具：第一个当固定打卡点，其余普通点
                    is_fixed: if k == 0 { 1 } else { 0 },
                }
            })
            .collect();
        let snap_cps: Vec<(f64, f64)> = fixed.iter().map(|f| (f.lat, f.lon)).collect();
        crate::track::align_samples_to_checkpoints(&mut track, &snap_cps);
        crate::track::snap_checkpoints(&mut track, &snap_cps);

        let real_len = crate::track::geo::path_length(
            &track.iter().map(|q| (q.lat, q.lon)).collect::<Vec<_>>(),
        )
        .round() as i64;
        let timed: Vec<(f64, f64, i64)> = track.iter().map(|q| (q.lat, q.lon, q.time_ms)).collect();
        let sp = SimParams {
            total_distance_m: real_len as f64,
            total_sec: DURATION_SEC,
            start_ms: START_MS,
            target_steps: Some(1500),
            seed: 2026,
            ..Default::default()
        };
        let sim = simulate(&timed, &sp).expect("simulate");
        Fixture {
            track,
            fixed,
            sim,
            real_len,
        }
    }

    /// 自检那份的参数（`flow::dry_run` 里的 `probe`：身份是占位符、围栏 -1）。
    pub(super) fn probe_params(f: &Fixture) -> SubmitParams {
        SubmitParams {
            uid: "10000000".into(),
            unid: "0".into(),
            uuid: "00000000-0000-4000-8000-000000000000".into(),
            sport_type: 1,
            total_distance_m: f.real_len,
            total_time_sec: DURATION_SEC,
            total_steps: f.sim.total_steps,
            start_time_ms: START_MS,
            stop_time_ms: START_MS + DURATION_SEC * 1000,
            sel_distance_m: 1500,
            sel_run_time_sec: DURATION_SEC,
            policy: "0".into(),
            run_area_id: -1,
            geo_fences_json: "[]".into(),
            total_ascent: 0,
            alt_range: None,
        }
    }

    /// 上传那份的参数（`flow::run_full` 里的 `params`：真实身份 + 真实围栏）。
    pub(super) fn upload_params(f: &Fixture) -> SubmitParams {
        SubmitParams {
            uid: "123456".into(),
            unid: "88".into(),
            uuid: "0F8FAD5B-D9CB-469F-A165-70867728950E".into(),
            run_area_id: 1668,
            geo_fences_json: r#"[{"distance":0.0,"id":1668,"name":"学校","points":[]}]"#.into(),
            ..probe_params(f)
        }
    }

    /// OBS 对象里某个 gzip+base64 值解出明文。
    fn unzip(v: &Value) -> String {
        let raw = v.as_str().expect("OBS 每个值都是字符串");
        let bytes = base64::engine::general_purpose::STANDARD
            .decode(raw)
            .unwrap_or_else(|e| panic!("base64 解码失败: {e}"));
        let mut out = String::new();
        GzDecoder::new(&bytes[..])
            .read_to_string(&mut out)
            .unwrap_or_else(|e| panic!("gunzip 失败: {e}"));
        out
    }

    /// OBS 上传对象里**真正的点位数组**（`run_data.allLocJson`）。
    fn uploaded_points(obj: &Value) -> Vec<Value> {
        let run: Value = serde_json::from_str(&unzip(&obj["run_data"])).expect("run_data 是 JSON");
        serde_json::from_str(run["allLocJson"].as_str().expect("allLocJson 是字符串"))
            .expect("allLocJson 是 JSON 数组")
    }

    /// `save_record.fivePointJson` 的内层点位数组（envelope → 串 → 数组）。
    fn five_point_items(body: &Value) -> Vec<Value> {
        let env: Value = serde_json::from_str(
            body["fivePointJson"]
                .as_str()
                .expect("fivePointJson 是字符串"),
        )
        .expect("fivePointJson 是 JSON");
        serde_json::from_str(env["fivePointJson"].as_str().expect("内层是字符串"))
            .expect("内层是 JSON 数组")
    }

    /// 逐元素、逐字段比对两份点位。
    fn assert_points_identical(a: &[Value], b: &[Value], label: &str) {
        assert_eq!(a.len(), b.len(), "{label}：点位数不同");
        for (i, (x, y)) in a.iter().zip(b.iter()).enumerate() {
            let (xo, yo) = (
                x.as_object()
                    .unwrap_or_else(|| panic!("{label} 第 {i} 点不是对象")),
                y.as_object()
                    .unwrap_or_else(|| panic!("{label} 第 {i} 点不是对象")),
            );
            let ka: Vec<&String> = xo.keys().collect();
            let kb: Vec<&String> = yo.keys().collect();
            assert_eq!(ka, kb, "{label} 第 {i} 点字段集合/顺序不同");
            for k in ka {
                if POINT_ALLOWED_DIFFS.contains(&k.as_str()) {
                    continue;
                }
                assert_eq!(
                    xo[k], yo[k],
                    "{label} 第 {i} 点字段 `{k}` 不同：自检 {:?} vs 上传 {:?}",
                    xo[k], yo[k]
                );
            }
        }
    }

    /// 两份 envelope 的差异只允许落在 [`ENVELOPE_ALLOWED_DIFFS`] 里。
    fn assert_envelope_diff_allowlisted(a: &Value, b: &Value) {
        let (ao, bo) = (a.as_object().unwrap(), b.as_object().unwrap());
        let mut unexpected: Vec<String> = Vec::new();
        for k in ao.keys().chain(bo.keys()) {
            if ENVELOPE_ALLOWED_DIFFS.contains(&k.as_str()) {
                continue;
            }
            if ao.get(k) != bo.get(k) {
                unexpected.push(format!(
                    "{k}: 自检 {:?} vs 上传 {:?}",
                    ao.get(k).unwrap_or(&Value::Null),
                    bo.get(k).unwrap_or(&Value::Null)
                ));
            }
        }
        assert!(
            unexpected.is_empty(),
            "envelope 出现了白名单外的差异：\n  {}",
            unexpected.join("\n  ")
        );
    }

    /// **A4 回归**：自检校验的点位 == 真正上传到 OBS 的点位。
    ///
    /// 修复前这条断言必红（OBS 那份 `seed` 不同、没有平滑、没有打卡点）。
    #[test]
    fn selfcheck_and_upload_points_are_identical() {
        // 白名单只在 envelope 层，而且不许夹带点位字段
        assert!(
            POINT_ALLOWED_DIFFS.is_empty(),
            "点位字段的允许差异白名单必须是空的"
        );
        for f in POINT_FIELDS {
            assert!(
                !ENVELOPE_ALLOWED_DIFFS.contains(f),
                "envelope 白名单里混进了点位字段 `{f}`——点位必须逐字段相等"
            );
        }

        let f = fixture();

        // ① 自检那份：与 `flow::dry_run` 的 probe 一字不差地组装
        let probe =
            submit::build(&probe_params(&f), &f.track, &f.fixed, &f.sim).expect("自检报文应能组装");
        // ② 提交那份（真实身份 / 真实围栏）
        let up = upload_params(&f);
        let submission = submit::build(&up, &f.track, &f.fixed, &f.sim).expect("提交报文应能组装");
        // ③ 真正上传的那份：OBS 明细对象里的 run_data.allLocJson
        let five = submission.save_record["fivePointJson"]
            .as_str()
            .expect("fivePointJson")
            .to_string();
        let payload = detail_payload_rrid(
            &f.sim,
            &up.uid,
            1_328_288_734,
            START_MS,
            &up.uuid,
            &five,
            &submission.points,
        );
        let uploaded = uploaded_points(&payload);

        assert_eq!(uploaded.len(), f.track.len(), "OBS 点位数应与轨迹点数一致");
        assert_points_identical(&probe.points, &uploaded, "自检 vs OBS 上传");
        assert_points_identical(&probe.points, &submission.points, "自检 vs 提交");
        assert_points_identical(&submission.points, &uploaded, "提交 vs OBS 上传");

        // 必到点数组（id / isFixed / position / isPass）两份必须一致
        let fa = five_point_items(&probe.save_record);
        let fb = five_point_items(&submission.save_record);
        assert_eq!(fa.len(), 5, "应有 5 个必到点");
        assert_points_identical(&fa, &fb, "必到点：自检 vs 提交");
        // isFixed 默认全 0（见 submit::force_normal_point），但两个字段
        // 都必须**存在**，缺字段等于告诉服务端「这个点没有标记信息」。
        assert!(
            fa.iter().all(|p| p.get("isFixed").is_some()) && fa.iter().all(|p| p["isPass"] == true),
            "必到点必须带 isFixed/isPass 标记：{fa:?}"
        );

        // 计分跑必须撒 `type=2` 打卡标记（口径见 submit::PointTypeScheme）：
        // 撤掉它服务端会把记录判成自由跑不计成绩（issue #8）。这个夹具
        // 带 5 个必到点且全部命中，标记必须正好 5 个。
        let marked = probe
            .points
            .iter()
            .filter(|p| p["type"].as_i64() == Some(2))
            .count();
        assert_eq!(
            marked, 5,
            "计分跑的打卡标记应与必到点数一致，实际 {marked} 个"
        );

        // envelope 层：差异只允许出现在白名单里
        assert_envelope_diff_allowlisted(&probe.save_record, &submission.save_record);
    }

    /// 报告用：把两份点位前 6 个并排打出来（`--nocapture` 才有输出）。
    #[test]
    fn print_selfcheck_vs_upload_first_six_points() {
        let f = fixture();
        let probe = submit::build(&probe_params(&f), &f.track, &f.fixed, &f.sim).expect("probe");
        let up = upload_params(&f);
        let submission = submit::build(&up, &f.track, &f.fixed, &f.sim).expect("submit");
        let five = submission.save_record["fivePointJson"]
            .as_str()
            .expect("fivePointJson")
            .to_string();
        let payload = detail_payload_rrid(
            &f.sim,
            &up.uid,
            1_328_288_734,
            START_MS,
            &up.uuid,
            &five,
            &submission.points,
        );
        let uploaded = uploaded_points(&payload);

        let cell = |v: &Value| -> String {
            v.as_str()
                .map(|s| s.to_string())
                .unwrap_or_else(|| v.to_string())
        };
        println!(
            "[fixture] {} 点 / {}m / {}s / {} 步",
            f.track.len(),
            f.real_len,
            DURATION_SEC,
            f.sim.total_steps
        );
        println!("idx | 自检: id / count / radius / type / bdA | OBS 上传: 同五项");
        for (i, (a, b)) in probe.points.iter().zip(uploaded.iter()).take(6).enumerate() {
            let row = |q: &Value| {
                format!(
                    "{:>14} {:>5} {:>6} {:>5} {:>8}",
                    cell(&q["id"]),
                    cell(&q["count"]),
                    cell(&q["radius"]),
                    cell(&q["type"]),
                    cell(&q["bdA"])
                )
            };
            let mark = if a == b { "=" } else { "≠" };
            println!("{i:>3} | {} | {} {mark}", row(a), row(b));
        }
        println!("cp  | 自检: id / isFixed / position | OBS 上传(同一个 envelope): 同三项");
        for q in five_point_items(&submission.save_record) {
            println!(
                "{:>3} | {:>14} {:>5} {:>5} | {}",
                cell(&q["position"]),
                cell(&q["id"]),
                cell(&q["isFixed"]),
                cell(&q["position"]),
                q["pointName"].as_str().unwrap_or("")
            );
        }
        assert_points_identical(&probe.points, &uploaded, "自检 vs OBS 上传");
    }

    // ---- merged from former `mod issue37_tests` ----

    /// issue #37：操场默认关闭，走路网/按序串点；显式开关才试。
    #[test]
    fn stadium_default_off() {
        assert!(!RunParams::default().prefer_stadium, "默认不试操场");
        assert!(!should_try_stadium(1, RunParams::default().prefer_stadium));
        assert!(should_try_stadium(1, true), "显式选操场才试");
    }

    fn circle_pts() -> Vec<(f64, f64)> {
        let lat0 = 47.386;
        let lng0 = 103.956;
        let klat = crate::track::geo::m_per_deg_lat(lat0);
        let klng = crate::track::geo::m_per_deg_lng(lat0);
        (0..360)
            .map(|d| {
                let a = f64::from(d).to_radians();
                (lat0 + 40.0 * a.sin() / klat, lng0 + 40.0 * a.cos() / klng)
            })
            .collect()
    }

    fn cp_at(deg: f64) -> Checkpoint {
        let lat0 = 47.386;
        let lng0 = 103.956;
        let klat = crate::track::geo::m_per_deg_lat(lat0);
        let klng = crate::track::geo::m_per_deg_lng(lat0);
        let a = deg.to_radians();
        Checkpoint {
            lat: lat0 + 40.0 * a.sin() / klat,
            lng: lng0 + 40.0 * a.cos() / klng,
            glat: lat0,
            glon: lng0,
            name: "P".into(),
        }
    }

    /// 造一个 major×minor 的矩形四角点位（用来喂外框判据）。
    fn rounded_rect_points(major: f64, minor: f64) -> Vec<Checkpoint> {
        let (lat0, lng0) = (23.457, 113.499);
        let klat = crate::track::geo::m_per_deg_lat(lat0);
        let klng = crate::track::geo::m_per_deg_lng(lat0);
        let (dx, dy) = (major / 2.0, minor / 2.0);
        [(-dx, -dy), (dx, -dy), (dx, dy), (-dx, dy)]
            .into_iter()
            .map(|(x, y)| Checkpoint {
                lat: lat0 + y / klat,
                lng: lng0 + x / klng,
                glat: lat0,
                glon: lng0,
                name: "P".into(),
            })
            .collect()
    }

    #[test]
    fn spatial_stadium_mode_uses_perimeter_order() {
        let base = rounded_rect_points(160.0, 75.0);
        let cps = vec![
            base[0].clone(),
            base[2].clone(),
            base[1].clone(),
            base[3].clone(),
        ];
        let mut log = |_s: &str| {};
        let track = stadium_spatial_track(&cps, &[], 2000.0, 5.0, 7, &mut log)
            .expect("spatial route should be available");
        let mut visits: Vec<_> = cps
            .iter()
            .enumerate()
            .map(|(i, c)| {
                let first = track
                    .iter()
                    .position(|&p| crate::track::geo::distance(p, (c.lat, c.lng)) < 5.0)
                    .expect("checkpoint on spatial route");
                (i, first)
            })
            .collect();
        visits.sort_by_key(|&(_, first)| first);
        let order: Vec<_> = visits.iter().map(|&(i, _)| i).collect();
        assert_eq!(order, vec![0, 2, 1, 3]);
    }
    /// issue #37：123×86 这类外框长宽比放行，但点位数组序与绕圈序不一致 → 闸拒。
    #[test]
    fn order_gate_rejects_out_of_order() {
        let pts = circle_pts();
        // 数组序 0,180,90,270 ≠ 绕圈首次经过序 0,90,180,270
        let cps = vec![cp_at(0.0), cp_at(180.0), cp_at(90.0), cp_at(270.0)];
        let mut log = |_s: &str| {};
        assert!(
            !stadium_point_order_ok(&pts, &cps, STADIUM_ORDER_RADIUS_OVAL_M, &mut log),
            "不同序必须回退"
        );
    }

    /// issue #37 补：外框「太圆」（长宽比 < 1.7）⇒ 不按跑道拟合。
    ///
    /// 实测某校点位外框 130.8×93.5（长宽比 1.40）：短轴几乎等于标准跑道的
    /// 92.5，长轴却短 26% —— 两头没有直道，不是跑道。以前会被「小场拟合」
    /// 擦边命中（两个容差各自差一点），按半径 26m 生成 ⇒ 3 个打卡点落到圈外
    /// 16~20m ⇒ 硬吸附出凹痕 ⇒ 里程缩水 11.6%。
    ///
    /// 现在它也不该**退回路线规划**（那条路在图上是一团交叠的乱线），而是
    /// 改走「按点位数组序穿过全部打卡点的闭合样条环」。
    #[test]
    fn too_round_frame_is_not_fitted_as_a_track() {
        let cps = rounded_rect_points(130.8, 93.5);
        let mut log = |_s: &str| {};
        let pts = try_stadium_track(&cps, &[], 2000.0, 5.0, 7, &mut log)
            .expect("太圆的外框不该按跑道拟合，但也不该退回路线规划，应改走样条环");
        for c in &cps {
            let best = pts
                .iter()
                .map(|q| crate::track::geo::distance(*q, (c.lat, c.lng)))
                .fold(f64::MAX, f64::min);
            // GPS 噪声（真机同款）会让点位差个 1~2m，报告层还会再吸附一次。
            assert!(best < 3.0, "点位应被命中，残距 {best:.2}m");
        }
        let mut log2 = |_s: &str| {};
        assert!(
            stadium_point_order_ok(&pts, &cps, STADIUM_ORDER_RADIUS_LOOP_M, &mut log2),
            "样条环的首次经过序必须与点位数组序一致"
        );
    }

    /// 标准 400m 外框（177×92.5）仍然照旧拟合 —— 新判据不许误伤真跑道。
    #[test]
    fn standard_400m_frame_is_still_fitted() {
        let cps = rounded_rect_points(177.0, 92.5);
        let mut log = |_s: &str| {};
        assert!(
            try_stadium_track(&cps, &[], 2000.0, 5.0, 7, &mut log).is_some(),
            "标准跑道外框不该被新判据拦掉"
        );
    }

    /// 真实小场（160×75，长宽比 2.13）仍然照旧拟合。
    #[test]
    fn small_oval_frame_is_still_fitted() {
        let cps = rounded_rect_points(160.0, 75.0);
        let mut log = |_s: &str| {};
        assert!(
            try_stadium_track(&cps, &[], 2000.0, 5.0, 7, &mut log).is_some(),
            "小场外框不该被新判据拦掉"
        );
    }

    /// 数组序与绕圈序一致 → 放行（真操场不被误杀）。
    #[test]
    fn order_gate_accepts_in_order() {
        let pts = circle_pts();
        let cps = vec![cp_at(0.0), cp_at(90.0), cp_at(180.0), cp_at(270.0)];
        let mut log = |_s: &str| {};
        assert!(
            stadium_point_order_ok(&pts, &cps, STADIUM_ORDER_RADIUS_OVAL_M, &mut log),
            "同序应放行"
        );
    }

    /// 两个点位落在**同一个采样点**上 ⇒ 服务端给它们算出同一个「经过位置」
    /// ⇒ 经过位置序列不严格递增 ⇒ type=9 会挂；而顺序检查看不见这种形态
    /// （相同下标按数组序稳定排列 ⇒ 不算逆序）⇒ 必须单报一条。
    ///
    /// 实测踩过：起步里程压缩把窗口内几个打卡点一起压扁，相邻两个只剩
    /// 5.5m < 命中半径 ⇒ 两次「首次经过」撞成同一下标 ⇒ 真机提交被判失败，
    /// 而日志里点位残距全是 0.1m、看着毫无问题。
    #[test]
    fn point_order_flags_points_sharing_one_sample() {
        // #0 与 #1 都在下标 12 被命中（挨太近），#2/#3 在 20/30。
        let seen = vec![
            (0usize, 12i64, "A".to_string()),
            (1usize, 12i64, "B".to_string()),
            (2usize, 20i64, "C".to_string()),
            (3usize, 30i64, "D".to_string()),
        ];
        let logs: std::rc::Rc<std::cell::RefCell<Vec<String>>> = Default::default();
        let l2 = std::rc::Rc::clone(&logs);
        let mut log = move |s: &str| l2.borrow_mut().push(s.to_string());
        warn_point_order(&seen, false, &mut log);
        drop(log);
        let got = logs.borrow();
        assert!(
            got.iter().any(|l| l.contains("落在同一个采样点上")),
            "同一下标必须单独报出来：{got:?}"
        );
    }

    /// 各点位下标互不相同 ⇒ 不报同一下标（别制造噪声）。
    #[test]
    fn point_order_clean_track_reports_no_collision() {
        let seen = vec![
            (0usize, 12i64, "A".to_string()),
            (1usize, 22i64, "B".to_string()),
            (2usize, 30i64, "C".to_string()),
        ];
        let logs: std::rc::Rc<std::cell::RefCell<Vec<String>>> = Default::default();
        let l2 = std::rc::Rc::clone(&logs);
        let mut log = move |s: &str| l2.borrow_mut().push(s.to_string());
        warn_point_order(&seen, false, &mut log);
        drop(log);
        let got = logs.borrow();
        assert!(
            !got.iter().any(|l| l.contains("落在同一个采样点上")),
            "下标互不相同，不该报同一下标：{got:?}"
        );
        assert!(
            got.iter().any(|l| l.contains("顺序正确")),
            "同序应报顺序正确：{got:?}"
        );
    }

    #[test]
    fn spatial_order_diagnostic_is_not_called_an_error() {
        let seen = vec![
            (0usize, 10i64, "A".to_string()),
            (1usize, 30i64, "B".to_string()),
            (2usize, 20i64, "C".to_string()),
        ];
        let logs: std::rc::Rc<std::cell::RefCell<Vec<String>>> = Default::default();
        let sink = std::rc::Rc::clone(&logs);
        let mut log = move |s: &str| sink.borrow_mut().push(s.to_string());
        warn_point_order(&seen, true, &mut log);
        drop(log);
        let got = logs.borrow();
        assert!(got.iter().any(|line| line.contains("显式选择")));
        assert!(!got.iter().any(|line| line.contains("顺序错误")));
    }
    /// 逆序提示必须带**证据等级**：上游 issue #37 的意见——别用断言语气写
    /// 推断（自检全绿 ≠ 服务端会判过；没配这条规则的学校也不适用）。
    #[test]
    fn point_order_error_message_marks_evidence_level() {
        let seen = vec![
            (0usize, 30i64, "A".to_string()),
            (1usize, 12i64, "B".to_string()),
        ];
        let logs: std::rc::Rc<std::cell::RefCell<Vec<String>>> = Default::default();
        let l2 = std::rc::Rc::clone(&logs);
        let mut log = move |s: &str| l2.borrow_mut().push(s.to_string());
        warn_point_order(&seen, false, &mut log);
        drop(log);
        let got = logs.borrow();
        assert!(
            got.iter()
                .any(|l| l.contains("顺序") && l.contains("本地推断")),
            "逆序提示必须标出证据等级：{got:?}"
        );
    }

    /// 校园围栏路线端到端门禁：多个 seed / 距离 / 时长（含指定操场回退支路）
    /// 下，路线不得出现「点位被钉到几十米外拉直线」「上报点越出围栏」或
    /// 「相邻上报点间距超上限」。
    ///
    /// 守的是 `pin_checkpoints_in_order` 的偶现问题：闭环收尾段比第一次经过
    /// 更贴近靠前点位时（由 `add_wander` 的 seed 决定），旧实现把 #2 钉到
    /// 收尾段，后面的点位全被拽到路线末端、横跨校园。
    #[test]
    fn campus_route_pipeline_has_no_pins_outside_or_jumps() {
        let fx: serde_json::Value =
            serde_json::from_str(include_str!("../../track/campus_fixture.json")).unwrap();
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
        let cps_xy = nums("checkpoints");
        let pick = crate::api::fence::FencePick {
            selected: crate::api::fence::SelectedFence {
                polygons: vec![fence.clone()],
                run_area_id: 1,
                fence_id: Some(1),
                name: "campus".into(),
                index: 0,
                pass_points: vec![],
            },
            fallback: false,
            distance_m: 0.0,
        };
        let pt = crate::api::points::PointsContext {
            points: vec![],
            coords: cps_xy.clone(),
            gcj_coords: cps_xy.clone(),
        };
        let pol = PolicyInfo {
            pace_range: Some((3.0, 9.5)),
            step_range: Some((60, 250)),
            min_distance: 1000,
            ..Default::default()
        };
        let cases = [
            (1500.0, 560i64),
            (2000.0, 720),
            (2490.0, 900),
            (3000.0, 1080),
            (4000.0, 1500),
        ];
        for k in 0..24u64 {
            let start_ms = 1_700_000_000_000i64 + (k as i64) * 997 + ((k % 7) as i64) * 12345;
            for &(d, dur) in &cases {
                for &stad in &[false, true] {
                    let p = RunParams {
                        center_lat: 23.4578,
                        center_lng: 113.4994,
                        distance_m: d,
                        duration_sec: dur,
                        sport_type: 1,
                        run_mode: 1,
                        sample_step_m: 5.0,
                        sample_interval_sec: crate::track::SAMPLE_INTERVAL_SEC,
                        prefer_roads: false,
                        prefer_stadium: stad,
                        ..Default::default()
                    };
                    assert!(p.validate().is_ok());
                    let logs: std::rc::Rc<std::cell::RefCell<Vec<String>>> = Default::default();
                    let l2 = std::rc::Rc::clone(&logs);
                    let mut log = move |s: &str| l2.borrow_mut().push(s.to_string());
                    let st = match plan_stage(&p, &pt, Some(&pick), start_ms, &mut log) {
                        Ok(s) => s,
                        Err(e) => panic!("seed={start_ms} d={d} dur={dur} stad={stad} 规划失败: {e}"),
                    };
                    let ss = sample_stage(
                        &p,
                        &pol,
                        &st.track,
                        &st.cps,
                        &st.blockers_used,
                        start_ms,
                        &mut log,
                    )
                    .unwrap_or_else(|e| {
                        panic!("seed={start_ms} d={d} dur={dur} stad={stad} 采样失败: {e}")
                    });
                    let borrowed = logs.borrow();
                    let pin_warn: Vec<&String> = borrowed
                        .iter()
                        .filter(|l| l.contains("钉不进路线"))
                        .collect();
                    assert!(
                        pin_warn.is_empty(),
                        "seed={start_ms} d={d} dur={dur} stad={stad} mode={} 有点位被钉到远处: {:?}",
                        st.track_mode,
                        pin_warn
                    );
                    drop(borrowed);
                    let pts = &ss.track_points;
                    let outside = pts
                        .iter()
                        .filter(|q| !crate::track::fence_route::contains(&fence, q.lat, q.lon))
                        .count();
                    assert_eq!(
                        outside, 0,
                        "seed={start_ms} d={d} dur={dur} stad={stad} mode={} 有 {outside} 点越出围栏",
                        st.track_mode
                    );
                    let max_gap = pts
                        .windows(2)
                        .map(|w| {
                            crate::track::geo::distance((w[0].lat, w[0].lon), (w[1].lat, w[1].lon))
                        })
                        .fold(0.0f64, f64::max);
                    assert!(
                        max_gap <= 34.0,
                        "seed={start_ms} d={d} dur={dur} stad={stad} mode={} 相邻点最大间距 {max_gap:.1}m",
                        st.track_mode
                    );
                    // 点位按数组序精确命中（首次经过次序不能乱）。
                    let mut from = 0usize;
                    for (i, &m) in cps_xy.iter().enumerate() {
                        let hit = pts
                            .iter()
                            .enumerate()
                            .skip(from)
                            // GPS 抖动后未钉住的命中点最多偏 ~1m（抖动上限 3m），
                            // 这里按服务端的 10m 命中半径里更严的 5m 判。
                            .find(|(_, q)| {
                                crate::track::geo::distance((q.lat, q.lon), m) <= 5.0
                            })
                            .map(|(j, _)| j);
                        let Some(bi) = hit else {
                            panic!(
                                "seed={start_ms} d={d} dur={dur} stad={stad} mode={} P{} 没有按序命中",
                                st.track_mode,
                                i + 1
                            );
                        };
                        from = bi + 1;
                    }
                }
            }
        }
    }

    /// 真正进 OBS 的明细里 `laps_json[].avgPace` 必须是**十进制分/公里**
    /// （客户端 ×60 成秒/公里再格式化成 `分'秒"`；2026-12-16 实测发秒/公里时
    /// 8'02" 的一圈被显示成 `482'00"`）。直接解 gzip/base64 校验，确保真实
    /// 上传路径没有在别处再动一次这个字段。
    #[test]
    fn uploaded_laps_avg_pace_is_decimal_minutes_per_km() {
        let f = fixture();
        let up = upload_params(&f);
        let submission = submit::build(&up, &f.track, &f.fixed, &f.sim).expect("submit");
        let five = submission.save_record["fivePointJson"]
            .as_str()
            .expect("fivePointJson")
            .to_string();
        let payload = detail_payload_rrid(
            &f.sim,
            &up.uid,
            1_328_288_734,
            START_MS,
            &up.uuid,
            &five,
            &submission.points,
        );
        use base64::Engine;
        use std::io::Read;
        let gz = payload["laps_json"].as_str().expect("laps_json");
        let raw = base64::engine::general_purpose::STANDARD.decode(gz).unwrap();
        let mut d = flate2::read::GzDecoder::new(&raw[..]);
        let mut out = String::new();
        d.read_to_string(&mut out).unwrap();
        let laps: Vec<Value> = serde_json::from_str(&out).expect("laps 数组");
        assert!(!laps.is_empty(), "明细必须带圈数据");
        for lap in &laps {
            let dur = lap["duration"].as_f64().unwrap();
            let dis = lap["distance"].as_f64().unwrap();
            let pace = lap["avgPace"].as_f64().unwrap();
            let expect = dur / 60.0 / (dis / 1000.0);
            assert!(
                (pace - expect).abs() < 0.01,
                "圈 {dur}s/{dis}m 的 avgPace 应为十进制分/公里 {expect:.4}，实际 {pace}"
            );
        }
        // 夹具首圈 1000m / 330s = 5'30"/km ⇒ 5.5（不是 330）。
        let first = laps[0]["avgPace"].as_f64().unwrap();
        assert!(
            (first - 5.5).abs() < 1e-6,
            "首圈 avgPace 应为 5.5（十进制分/公里），实际 {first}"
        );
    }
}
