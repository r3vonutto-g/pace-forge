//! 等时间采样、探针与审计。
//!
//! 把几何折线按固定间隔取成上报点，再自检一遍：探测点位是否落在禁区、
//! 审计点位顺序、统计相邻间距。

use serde_json::Value;

use super::upload::body_pace_note;
use super::{Log, RunParams};
use crate::api::points::PointsContext;
use crate::api::policy::PolicyInfo;
use crate::error::{Error, ErrorKind};
use crate::track::{Check, Checkpoint, KinParams, SimParams, inspect_at};

/// ⑤ 上报采样：等时间 5 秒一格，几何仍取密采样折线。
///
/// 采样率、压平、吸附、拐角补位、间隔上限这些都在这里；`dry_run` 只拿
/// `track_points` / `real_len` / `timed` 三样东西。
pub(super) fn sample_stage(
    p: &RunParams,
    pol: &PolicyInfo,
    track: &crate::track::PlanResult,
    cps: &[Checkpoint],
    blockers_used: &[Vec<(f64, f64)>],
    start_ms: i64,
    log: &mut Log,
) -> Result<SampleStage, Error> {
    // ⑤ 上报采样：**等时间** 5 秒（真机节奏），几何仍走密采样。
    //
    // 这一步换掉的是「按距离采样 + 由几何反推时间」的老做法。
    //
    // 真机对象 `evidence/obs_real_20261002.json`（114 点 / 555 秒 / 1683.83m）
    // 逐点算出来的是：`ΔtotalTime` 109/113 恰好 5 秒（均值 4.9115），
    // `ΔtotalDis` 在 0~31 m 之间跳（均值 14.90、标准差 9.44，只有 38.9%
    // 落在 10~20 m）。时间恒定、距离起伏 → 设备是**按时间取样**的。
    //
    // 我们原来按距离取样（5 m/点）：同一条轨迹出 337 个点、1.65 秒/点，
    // 采样率是真机的三倍。形状对、节奏错，服务端看一眼 `ΔtotalTime`
    // 的分布就能分辨。
    //
    // `sample_by_time` 只决定**上报哪几个点**，几何不跟着变：拐角、绕楼、
    // 摆动都还在密采样的折线上算（`sample_step_m`），所以「拐角要更密」
    // 与「节奏要 5 秒」不再互斥。
    //
    // 速度上下界由**服务端策略**的配速区间反推，不再硬编码 1.0~8.0。
    // 8.0 m/s = 2:05 配速，学生账号规则通常只给到 3~10 分/公里，
    // 硬编码会生成超出区间的配速，自检却因为 pace_range=None 报通过。
    let (v_floor, v_ceil) = match pol.pace_range {
        Some((a, b)) => {
            // 分/公里 → m/s；配速越小越快
            let fast = a.min(b).max(0.1);
            let slow = a.max(b).max(fast + 0.01);
            let hi = 1000.0 / (fast * 60.0);
            let lo = 1000.0 / (slow * 60.0);
            log(&format!(
                "[policy] 配速区间 {fast:.1}~{slow:.1} 分/km → 速度 {lo:.2}~{hi:.2} m/s"
            ));
            (lo.clamp(0.5, 10.0), hi.clamp(0.5, 10.0))
        }
        None => (1.0, 8.0),
    };
    // ⓹.4 主体配速预检（判定逻辑见 `body_pace_note`）。
    if let Some(note) = body_pace_note(p.distance_m, p.duration_sec, pol.pace_range) {
        log(&note);
    }

    let xy: Vec<(f64, f64)> = track.points.iter().map(|q| (q.lat, q.lon)).collect();
    // 采样点在弧长空间就对齐到打卡点（详见 `track::sample_by_time`）：
    // 5 秒网格的相邻点可以差 20m 以上，事后再靠吸附瞬移会扯出大间隔。
    let cp_pairs: Vec<(f64, f64)> = cps.iter().map(|c| (c.lat, c.lng)).collect();
    let times = crate::track::sample_times(p.duration_sec, start_ms, p.sample_interval_sec);
    // 步行深谷全部启用（计分跑与户外行为一致）。`simulate` 那边用同一份
    // kin，两侧的深谷/停顿位置由同一种子决定，保持逐点一致。
    let kin = KinParams {
        walk_gain: 1.0,
        ..KinParams::default()
    };
    if kin.walk_gain > 0.0 {
        log("[walk] 步行深谷已启用（全模式统一形态）".into());
    }
    // 回放种子必须与 ⑥ simulate 完全同口径：`p.seed` 非 0 时优先用它，
    // 否则用 `start_ms`。历史 bug：采样侧固定用 `start_ms`、仿真侧用
    // `p.seed`，一旦显式传了 seed，两侧的回放曲线（含短期加速/怠速）
    // 完全不同源——位置按 A 曲线铺、速度字段按 B 曲线写，报文的
    // 「位移 ÷ 时间」与 `speed` 字段逐点对不上。
    let replay_seed = if p.seed != 0 { p.seed } else { start_ms as u64 };
    let mut track_points = crate::track::sample_by_time(
        &xy,
        &times,
        replay_seed,
        &kin,
        v_floor,
        v_ceil,
        blockers_used,
        &cp_pairs,
    );
    if track_points.len() < 2 {
        return Err(ErrorKind::client("上报采样失败：时间轴或几何为空".into()));
    }
    log(&format!(
        "[sample] 等时间采样 {:.1}s → {} 点（几何折线 {} 点 / 步长 {:.1}m）",
        p.sample_interval_sec,
        track_points.len(),
        xy.len(),
        p.sample_step_m
    ));

    // ⑤.5 起步窗口压平。
    //
    // 时间轴（retime 的结果）不能动：它已经把 15% 的时长分给了起步期。
    // 能动的是**几何**——真机起步 86 秒只走了 18.4m，我们原来在这 15% 的
    // 时长里匀速跑掉了 15% 的里程，`.totalDis` 眼看着涨到两百多米而首段
    // `distance` 也同步虚高。这里把这批点沿路径压到起始的一小段弧长上，
    // 时间戳原样保留，于是「15% 时长 / 1.1% 里程」两个比例同时成立。
    //
    // 顺序很关键：retime 必须看**压平前**的几何（它是按路径长度分配时间的，
    // 看压平后的点会把时间也一起压没），所以压平放在 retime 之后。
    let snap_cps: Vec<(f64, f64)> = cps.iter().map(|c| (c.lat, c.lng)).collect();
    crate::track::compress_startup(
        &mut track_points,
        start_ms,
        p.duration_sec,
        Some(v_ceil),
        &snap_cps,
    );

    // ⑤.5 压缩之后沿轨迹**重新对齐一次**采样点。
    //
    // 压平会把整条网格按目标弧长重铺（窗口外的点也一起动），起点附近的
    // 采样点能整体挪出几十米；只靠 ⑤.6 的「吸附」（把点直接拽到点位坐标）
    // 去救，位移会大到扯出 40m 的相邻间距。先在**弧长空间**把最近的那个
    // 采样点挪到点位在轨迹上的投影（位移 ≤ 半个步长），吸附只需要收尾。
    let aligned = crate::track::align_samples_to_checkpoints(&mut track_points, &snap_cps);
    if aligned > 0 {
        log(&format!(
            "√ [align] 压缩后按轨迹重新对齐打卡点 {aligned} 个"
        ));
    }

    // ⑤.6 压缩之后**重新吸附打卡点**。
    //
    // `compress_startup` 对**所有**点按目标弧长重新插值（窗口外的点也一样），
    // 而 `planner` / `resample_with_checkpoints` 是靠「把某个采样点精确放在
    // 打卡点上」来满足服务端「经过点位」的。压缩一过，那批精确命中的顶点被
    // 挪到别的弧长位置，最近采样点变成新网格间距内的随机值（实测 0.33~2.24m），
    // `preflight` 的 `CP_MISS`（0.5m，Fatal）当场把整个提交流程拦死——
    // `run_full` 第一句就是 `dry_run(...)?`，有必到点的跑一单都发不出去。
    //
    // 所以吸附必须放在**压缩之后**（压缩前吸一次没用，会被再打散），而且必须
    // 放在 `real_len` 重算**之前**：吸附会动坐标，totalDis 得跟最终几何同源。
    let snap = crate::track::snap_checkpoints(&mut track_points, &snap_cps);
    if !snap.items.is_empty() {
        log(&format!(
            "√ [snap] 压缩后重新吸附打卡点 {}/{}：最近距离 {:.3}m → {:.4}m，单点最大位移 {:.2}m，相邻最大间距 {:.1}m",
            snap.moved(),
            snap.items.len(),
            snap.worst_before(),
            snap.worst_after(),
            snap.max_shift_m,
            snap.max_gap_m
        ));
        for ci in &snap.skipped {
            log(&format!(
                "⚠ [snap] 打卡点 P{} 距轨迹超过 {:.0}m，不做吸附（轨迹没经过它）",
                ci + 1,
                crate::track::CHECKPOINT_SNAP_MAX_M
            ));
        }
    }
    // ⑤.7 吸附把邻居拉开了就压回来。
    //
    // 上一步的 `nudge_to` 是按 1/(k+1) 衰减平移的，挪完没复查间距：原本贴着
    // 上限的（6.3 m/s × 5s = 31.5m）再被拉开就成了 38.7m / 7.74 m/s，超了
    // 服务端的单点速度上限，App 上是一条斜穿场地的直线。这里只动非打卡点。
    // 保护名单必须包含**所有命中点位**的采样点，不只是 `shifted` 的那些：
    // 已经被 `sample_by_time`/`align_samples_to_checkpoints` 精确放到点位上的点
    // 吸附前后残距为 0 ⇒ `shifted=false`，但它同样是打卡点的唯一命中点。
    // 早先只收 `shifted` ⇒ 这些精确命中点不在保护名单里 ⇒ 被 `nudge_to_corners`
    // 挪去补拐角 / 被 GPS 抖动挪走，命中点偏移 5m 以上 ⇒ 服务端「首次经过」
    // 落到后面几圈，顺序乱、甚至判漏打卡。判据统一用「吸附前的残距在容忍内」
    // （`skipped` 对应残距 > CHECKPOINT_SNAP_MAX_M）。
    let pinned: Vec<usize> = snap
        .items
        .iter()
        .filter(|s| s.before_m <= crate::track::CHECKPOINT_SNAP_MAX_M)
        .map(|s| s.index)
        .collect();
    let max_gap = crate::api::submit::MAX_POINT_SPEED_MPS * crate::track::SAMPLE_INTERVAL_SEC;
    let clamped = crate::track::clamp_sample_gaps(&mut track_points, &pinned, max_gap);
    // ⓹.6 拐角补位：把跨过拐角的上报点挪到拐角上（插点会被 SAMPLE_RATE_SHORT 拦）。
    //
    // 5 秒一采，相邻点隔 15~31m，中间的拐角全被直线抹掉——画出来就是斜着
    // 切过楼角。这里只在「密折线偏离直线超过 12m」时移动那一个点，绝大多数
    // 段落不动，`ΔtotalTime` 一个都不改。
    //
    // 挪点会改变折线里程，而里程自检比的是「折线 vs 报文声明」——两边一起变
    // 就拦不住。所以这里再加一道兜底：挪完量一次总长，偏差超 1.5% 就整段
    // 回退。实测没有兜底时 2km/12min 会被顶到 2.64km。
    let len_of = |p: &[crate::track::TrackPoint]| -> f64 {
        p.windows(2)
            .map(|w| crate::track::distance((w[0].lat, w[0].lon), (w[1].lat, w[1].lon)))
            .sum()
    };
    let len_before = len_of(&track_points);
    let snapshot = track_points.clone();
    // `pinned` = 被吸附钉在打卡点上的点：拐角补位不许挪它们（挪了打卡点的
    // 命中点就没了 ⇒ 服务端看到的「首次经过」会落到后面几圈 ⇒ 顺序判失败）。
    let nudged = crate::track::nudge_to_corners(&mut track_points, &xy, 12.0, &pinned);
    if nudged > 0 {
        let len_after = len_of(&track_points);
        let drift = if len_before > 0.0 {
            (len_after - len_before).abs() / len_before
        } else {
            0.0
        };
        if drift > 0.015 {
            track_points = snapshot;
            log(&format!(
                "[track] 拐角补位会改里程 {:.2}%（{} 个点），已整段回退",
                drift * 100.0,
                nudged
            ));
        } else {
            log(&format!(
                "[track] 拐角补位：{nudged} 个上报点挪到拐角上（里程变 {:.2}%）",
                drift * 100.0
            ));
        }
    }
    // 拐角补位是把点**挪走**，挪完间距可能又超了——上面那次 `clamp_sample_gaps`
    // 跑在补位之前，管不到这里。实测有一条轨迹补位后第 130 点间距 50.1m，
    // 本地体检直接把它判成「不像走出来的」拦掉提交。补位后再压一次。
    let clamped_after_corner = crate::track::clamp_sample_gaps(&mut track_points, &pinned, max_gap);
    let clamped = clamped + clamped_after_corner;
    if clamped > 0 {
        log(&format!(
            "√ [snap] 吸附/补位后 {clamped} 处相邻间距超过 {max_gap:.1}m（{:.1} m/s 上限），已压回",
            crate::api::submit::MAX_POINT_SPEED_MPS
        ));
    }
    // 压完再核一遍：`clamp_sample_gaps` 对「两端都是打卡点」的段会跳过（钉住动不了），
    // 那种段仍可能超限，明确打出来，别让本地体检替它背锅。
    if let Some((i, gap)) = track_points
        .windows(2)
        .enumerate()
        .map(|(i, w)| {
            (
                i,
                crate::track::distance((w[0].lat, w[0].lon), (w[1].lat, w[1].lon)),
            )
        })
        .filter(|(_, g)| *g > max_gap * 1.05)
        .max_by(|a, b| a.1.total_cmp(&b.1))
    {
        log(&format!(
            "! [snap] 第 {} 点间距仍有 {:.1}m（上限 {:.1}m）——这一段的端点被钉住了，压不动",
            i + 1,
            gap,
            max_gap
        ));
    }
    // 上报点最后再推一次。
    //
    // `sample_by_time` 已经会在弦压到楼上时改用折线顶点，但「区间里没有可用
    // 顶点」时它只能如实穿过去；而且等时间采样取的点落在原折线的弦上，两条
    // 弦的交点会切进多边形角部。实测修好坐标系之后，158 个上报点里仍有 2 个
    // 落在禁区里、最近边界 0.6m——视觉上就是线还擦着楼角。这里逐点做一次
    // 最小位移推出，**点数不变**，所以下面按索引对时间戳的映射依然成立。
    if !blockers_used.is_empty() {
        let mut flat: Vec<(f64, f64)> = track_points.iter().map(|q| (q.lat, q.lon)).collect();
        let moved = crate::track::fence_route::nudge_outside(&mut flat, blockers_used, 2.0);
        if moved > 0 {
            for (tp, (la, ln)) in track_points.iter_mut().zip(flat.iter()) {
                tp.lat = *la;
                tp.lon = *ln;
            }
            log(&format!(
                "√ [block] {moved} 个上报点擦到禁区边界，已推出 2m"
            ));
        }
    }

    // 几何质量足够时，在打卡点之间沿最终折线重新分配主体采样位置。
    // 时间戳、打卡点和走过的折线都保持；几何路线本身已严重缩水时不靠
    // 采样补救，避免把路线规划的错误伪装成配速问题。
    //
    // 真机模板回放模式下**整段跳过**：重分配把锚点之间的采样点按弧长
    // 均匀重铺（等价于段内匀速），会把回放进几何的配速形状（漂移、
    // 停步/踱步窗口）抹平。回放剖面的逐点速度本来就在真机实测范围内，
    // 不需要这道「坏段修复」。
    if !crate::track::replay::replay_enabled() {
        let before_smooth = len_of(&track_points);
        if (before_smooth - p.distance_m).abs() / p.distance_m.max(1.0) <= 0.10 {
            let fixed: Vec<usize> = snap
                .items
                .iter()
                .filter(|s| s.after_m <= 0.5)
                .map(|s| s.index)
                .collect();
            let moved = crate::track::redistribute_body_samples(
                &mut track_points,
                start_ms,
                p.duration_sec,
                &fixed,
                p.distance_m,
                v_floor,
                v_ceil,
            );
            if moved > 0 {
                log(&format!(
                    "√ [pace] 沿原轨迹重分配主体采样位置 {moved} 点，保留打卡点与时间戳"
                ));
            }
        }
    }

    // 设备噪声注入：OU 相关的 GPS 定位抖动（真机模板回放的关键组成部分）。
    //
    // 真机采样点是「真实位置 + 定位误差」，误差 OU 相关（相关时间 ~25s），
    // 逐点位移噪声 sd≈1m：它同时制造逐点 speed 字段围绕配速曲线的锯齿
    // （红线纹理）与 ΔtotalDis 的逐点起伏（真机 14.90±9.44m 的微观部分）。
    // 必须放在**全部几何修正之后、real_len 重算之前**：抖动改变坐标，
    // totalDis 要与最终几何同源；打卡点（pinned）不抖，命中判定不受影响。
    if crate::track::replay::replay_enabled() {
        // 与 `sample_by_time` 同一个 seed（`replay_seed`）：回放剖面与抖动同源可复现。
        let jittered = crate::track::replay::gps_jitter(&mut track_points, replay_seed, &pinned);
        if jittered > 0 && !blockers_used.is_empty() {
            // 抖动可能把个别点擦回禁区边缘，按 1.2m 余量推出去（点数不变）。
            let mut flat: Vec<(f64, f64)> =
                track_points.iter().map(|q| (q.lat, q.lon)).collect();
            let pushed = crate::track::fence_route::nudge_outside(&mut flat, blockers_used, 1.2);
            for (tp, (la, ln)) in track_points.iter_mut().zip(flat.iter()) {
                tp.lat = *la;
                tp.lon = *ln;
            }
            if pushed > 0 {
                log(&format!(
                    "√ [block] GPS 抖动后 {pushed} 个点擦到禁区边界，已推出 1.2m"
                ));
            }
        }
        log(&format!(
            "√ [noise] GPS 定位抖动注入 {jittered} 点（OU σ0.9m/轴，逐点位移噪声 sd≈1m）"
        ));
    }

    // 压平后点都落在原折线上，弧长总和几乎不变，但报文的 totalDis 必须
    // 与 `allLocJson` 末点的 totalDis 同源，所以在这里重算一次。
    // 吸附改过坐标，这一次重算同时把吸附引起的几米变化算进去。
    let real_len = crate::track::geo::path_length(
        &track_points
            .iter()
            .map(|q| (q.lat, q.lon))
            .collect::<Vec<_>>(),
    )
    .round() as i64;

    // 长度漂移诊断：目标里程 vs 几何压缩/吸附后的实测里程。两者差得远
    // （粗采样、急剧转弯、被禁区推挤）时，报文里的 totalDis 就会和表单
    // 上填的公里数对不上，先在这一行里看见，不用等提交后回看。
    {
        let drift = (real_len as f64 - p.distance_m) / p.distance_m.max(1.0) * 100.0;
        log(&format!(
            "[length] 目标 {:.0}m → 实测 {real_len}m（{:+.1}%）",
            p.distance_m, drift
        ));
    }
    let timed: Vec<(f64, f64, i64)> = track_points
        .iter()
        .map(|q| (q.lat, q.lon, q.time_ms))
        .collect();
    // 上报节奏的实测（与真机 4.9115 s / 14.90 m 对照）。
    //
    // 这条日志是给「采样率跑偏」留的现场：点数、平均时间间隔、平均距离间隔
    // 三个数一摆，是不是真机那个节奏一眼就能看出来。硬判定在
    // `preflight` 的 `SAMPLE_RATE`（Fatal），这里只是记录。
    let cad = crate::track::cadence_stats(&track_points);
    log(&format!(
        "√ [cadence] {} 点 / 平均 {:.2}s·{:.2}m（真机 {:.2}s·{:.2}m）/ Δt 中位 {:.0}s / 5±0.5s 占 {:.0}% / 平均 {:.3} m/s",
        cad.points,
        cad.mean_dt_sec,
        cad.mean_dd_m,
        crate::track::REAL_MEAN_INTERVAL_SEC,
        14.90,
        cad.median_dt_sec,
        cad.dt_within_5s * 100.0,
        real_len as f64 / p.duration_sec as f64
    ));
    Ok(SampleStage {
        track_points,
        real_len,
        timed,
    })
}

/// [`sample_stage`] 的产出。
pub(super) struct SampleStage {
    /// 上报点（按 5 秒时间网格取的采样点）。
    pub(super) track_points: Vec<crate::track::TrackPoint>,
    /// 吸附/压平后重算的实测里程（米），报文的 `totalDis` 与它同源。
    pub(super) real_len: i64,
    /// 采样点的 `(lat, lng, time_ms)`，给仿真用。
    pub(super) timed: Vec<(f64, f64, i64)>,
}

/// 只做到自检为止（不发任何写请求）。
///
/// 用来在提交前确认数据没问题——大部分坑在这一步就能发现。
/// ⑦ 自检：把报文反解的视图交给 preflight，拦在本地。
pub(super) fn inspect_probe(
    view: &crate::api::submit::VerifyView,
    pol: &PolicyInfo,
    cp_tuples: &[(f64, f64, String)],
    sim_params: &SimParams,
    sample_interval_sec: f64,
    server_now: i64,
    log: &mut Log,
) -> Result<crate::track::preflight::Report, Error> {
    let view_sim = view.as_sim();
    let check = Check {
        points: &view.points,
        sim: &view_sim,
        params: sim_params,
        checkpoints: cp_tuples,
        total_distance_m: view.total_distance_m as i64,
        total_time_sec: view.total_time_sec,
        total_steps: view.total_steps,
        start_time_ms: view.start_time_ms,
        stop_time_ms: view.stop_time_ms,
        pace_range: pol.pace_range,
        step_range: pol.step_range,
        expected_interval_sec: Some(sample_interval_sec),
    };
    let report = inspect_at(&check, Some(server_now));
    if report.blocked() {
        for line in report.lines() {
            log(&format!("  {line}"));
        }
        return Err(ErrorKind::client(format!(
            "自检未通过：{}",
            report.summary()
        )));
    }
    log(&format!("√ [preflight] {}", report.summary()));
    for line in report.lines() {
        log(&format!("  {line}"));
    }

    Ok(report)
}

/// 自检点位数组的三道校验：必到点齐、isPass 全 true、type=2 数量对得上。
pub(super) fn audit_points(
    sub: &crate::api::submit::Submission,
    fixed: &[crate::api::submit::FixedPoint],
    log: &mut Log,
) -> Result<(), Error> {
    // 自检与上传必须共用同一份点位。
    //
    // 早先这里是数 `type=2` 打卡标记的个数，用来兜「`fixed` 传空」——
    // 后来口径分了流（见 submit::PointTypeScheme）：带必到点的跑法才撒
    // `type=2`，没有必到点的跑法不发。数标记就不再可靠，改成直接数必到点
    // 数组，不依赖采样点 `type` 的口径。
    let fp_items: Vec<Value> = sub
        .save_record
        .get("fivePointJson")
        .and_then(|v| v.as_str())
        .and_then(|x| serde_json::from_str::<Value>(x).ok())
        .and_then(|v| v.get("fivePointJson").cloned())
        .and_then(|v| {
            v.as_str()
                .and_then(|x| serde_json::from_str::<Vec<Value>>(x).ok())
        })
        .unwrap_or_default();
    let n_fixed = fp_items.len();

    // isPass 必须全 true —— App 详情页就按它画绿点。
    //
    // 少一个就少画一个绿点（4 绿 1 橙）。成因通常是：起点(`type=7`) 或起步
    // 窗口的灰点(`type=-1`) 把某个必到点 10m 命中圈里唯一的采样点占掉了，
    // `type=2` 还能靠 Relaxed 兜到圈外，但 `isPass` 用的是严格 10m，于是 false。
    //
    // 这种记录发出去等于白跑一次（App 里那个点是橙的），所以拦在本地。
    let not_passed: Vec<String> = fp_items
        .iter()
        .filter(|p| p.get("isPass").and_then(serde_json::Value::as_bool) == Some(false))
        .map(|p| {
            p.get("pointName")
                .and_then(|v| v.as_str())
                .unwrap_or("(未命名)")
                .to_string()
        })
        .collect();
    if !not_passed.is_empty() {
        return Err(ErrorKind::client(format!(
            "有 {} 个必到点是 isPass=false：{}。\n    App 详情页会显示成橙点，这次打卡等于没算。\n    成因通常是起点或起步窗口的采样点占掉了该点位 10m 内唯一的采样点。\n    处理：把「纬度/经度」锚点挪到离这些点位 20m 以外再跑，或者换一个场地。",
            not_passed.len(),
            not_passed.join("、")
        )));
    }

    // type=2 的数量必须等于必到点数。
    //
    // `isPass` 管成绩（服务端判「经过没有」），`type=2` 管**显示**：App 详情页
    // 按 type=2 的点位画绿点，少一个就少画一个（issue #11：起点压在打卡点上时
    // 5 个点只标出 4 个）。两者都得齐，缺 display 那层用户会以为没跑成。
    let marked = sub
        .points
        .iter()
        .filter(|p| p.get("type").and_then(serde_json::Value::as_i64) == Some(2))
        .count();
    if !fixed.is_empty() && marked < fixed.len() {
        // **只警告，不拦**。
        //
        // 这是显示层问题：服务端判 `complete=true`、成绩照算，只是 App 详情页
        // 少画一个绿点。拦下来等于用户跑不了——代价比少画一个点大得多。
        // 拦过一版，实测刘的号也被挡住（他的点位批次同样会命中），说明这个
        // 条件在某些围栏形状下是常态，不适合当门槛。
        eprintln!(
            "! [points] 必到点 {} 个，报文里只有 {marked} 个 type=2 标记：App 详情页会少画 {} 个绿点（成绩不受影响）",
            fixed.len(),
            fixed.len().saturating_sub(marked)
        );
    }
    if !fixed.is_empty() && n_fixed != fixed.len() {
        return Err(ErrorKind::client(format!(
            "自检点位里必到点数量对不上（报文 {n_fixed} 个，应有 {} 个）：probe 的 fixed 传空了？",
            fixed.len()
        )));
    }
    log(&format!(
        "√ [points] 自检与上传共用同一份点位：{} 点 / {} 个必到点",
        sub.points.len(),
        n_fixed
    ));

    Ok(())
}

/// 打印每个点位两套坐标系下的最近距离与首次经过下标，返回首次经过序列。
pub(super) fn log_point_distances(
    pt: &PointsContext,
    view: &crate::api::submit::VerifyView,
    log: &mut Log,
) -> Vec<(usize, i64, String)> {
    // 服务端「经过点位」到底比哪套坐标？BD-09 的 lat/lon 与 GCJ-02 的
    // glat/glon 差 ~850m，选错一套整条记录的点位项就全是 False。
    let mut order_seen: Vec<(usize, i64, String)> = Vec::new();
    for (i, raw) in pt.points.iter().enumerate() {
        let name = raw.get("pointName").and_then(|v| v.as_str()).unwrap_or("");
        let bd = (
            raw.get("lat")
                .and_then(serde_json::Value::as_f64)
                .unwrap_or(0.0),
            raw.get("lon")
                .and_then(serde_json::Value::as_f64)
                .unwrap_or(0.0),
        );
        let gcj = (
            raw.get("glat")
                .and_then(serde_json::Value::as_f64)
                .unwrap_or(0.0),
            raw.get("glon")
                .and_then(serde_json::Value::as_f64)
                .unwrap_or(0.0),
        );
        let d_bd = view
            .points
            .iter()
            .map(|p| crate::track::geo::distance((p.lat, p.lon), bd))
            .fold(f64::MAX, f64::min);
        let d_gcj = view
            .points
            .iter()
            .map(|p| {
                let (a, o) = crate::api::coord::bd09_to_gcj02(p.lat, p.lon);
                crate::track::geo::distance((a, o), gcj)
            })
            .fold(f64::MAX, f64::min);
        // 首次经过索引：服务端「按顺序通过所有点位」看的就是这个。
        // 距离 0.1m 只说明穿过了，顺序错了一样判 False。
        let first_bd = view
            .points
            .iter()
            .position(|p| crate::track::geo::distance((p.lat, p.lon), bd) < 10.0)
            .map_or(-1, |x| x as i64);
        log(&format!(
            "[point-dist] #{i} {name}: BD-09 {d_bd:.1}m / GCJ-02 {d_gcj:.1}m / 首次经过 idx={first_bd}"
        ));
        // 记录每个点位"首次经过"的索引，下面统一检查顺序
        if first_bd >= 0 {
            order_seen.push((i, first_bd, name.to_string()));
        }
    }

    order_seen
}

/// 点位顺序自检：轨迹实际穿过点位的次序必须与点位数组同序。
pub(super) fn warn_point_order(
    order_seen: &[(usize, i64, String)],
    spatial_order: bool,
    log: &mut Log,
) {
    // 点位顺序自检。
    //
    // 服务端的「按顺序通过所有点位」不是看 `fixed_point_json` 里的
    // position，而是自己从轨迹里找出每个点位被经过的位置，再检查这个
    // 序列是否和点位数组同序。也就是说：**position 传得再对也没用，
    // 轨迹本身必须按顺序穿过它们**。
    //
    // 实测踩过的坑：从 #0 到 #1 的那段路径向外扩得太远，中途擦过了 #4。
    // 轨迹实际经过顺序变成 0,4,1,2,3,4,0，服务端直接判 false，而日志里
    // 五个点位距离全是 0.1m、detect 满分区 100%，看起来毫无问题。
    //
    // **证据等级**（别把这条当成铁律）：
    // - 实测（我们自己的账号，8 条历史记录的 `reasonList`）：服务端的规则集里
    //   「按顺序通过所有点位」（type=9）与「经过必经点位 / 至少通过2个普通点位」
    //   （type=2/3）**互斥**——**有必经点**的场次判 type=2/3（**不判顺序**），
    //   **全按普通点发**的场次才判 type=9（**判顺序**）。⇒ 「顺序」只在后者成立。
    // - 我们学校**唯一**观测到 type=9 的 3 条**全部 `complete=true`** ⇒
    //   「乱序 ⇒ 服务端判失败」在我们学校**从没坐实**（我们那 3 条被判「可疑」的
    //   记录，唯一失败项是 `type=0 运动数据有问题`）。
    // - `docs/notes/TYPE9-NOTES.md` 记着「逐段避让后续点位、连续 5 次规划全绿
    //   ⇒ type=9 仍 false」⇒ **自检全绿 ≠ 服务端会判过**（必要非充分）。
    // - `docs/fix/FIXED-POINT-PARITY.md` 也写着「目前没有证据说它比对的是
    //   报文里的顺序」。
    // ⇒ 这条自检是**我们自己的**一致性检查（命中归属 + 上报一致），
    //   **不是**对服务端判定的预测。
    if order_seen.len() >= 2 {
        let mut sorted = order_seen.to_vec();
        sorted.sort_by_key(|x| x.1);
        let bad: Vec<String> = sorted
            .windows(2)
            .filter(|w| w[1].0 < w[0].0)
            // w[0] 是索引更小的那个，所以是它抢在了 w[1] 前面
            .map(|w| format!("#{} {} 先于 #{} {} 被经过", w[0].0, w[0].2, w[1].0, w[1].2))
            .collect();
        // **同一下标**：两个点位被**同一个采样点**命中（相距 < 命中半径，
        // 与报文层 `FIXED_POINT_HIT_M` 同一口径）⇒ 两个点位的「首次经过位置」
        // 是同一个 ⇒ **命中归属不清**：上报的 `isPass`/`position` 会把这一份
        // 命中分给两个点位。而顺序检查按数组序稳定排序 ⇒ 相同下标**不算逆序**
        // ⇒ 只会报「顺序正确」。这条必须单报，否则等于自检给自己开绿灯。
        let mut dup: Vec<String> = Vec::new();
        for w in sorted.windows(2) {
            if w[0].1 == w[1].1 {
                dup.push(format!(
                    "#{} {} 与 #{} {}（都在下标 {}）",
                    w[0].0, w[0].2, w[1].0, w[1].2, w[0].1
                ));
            }
        }
        if spatial_order {
            let sequence = sorted
                .iter()
                .map(|x| format!("#{}@{}", x.0, x.1))
                .collect::<Vec<_>>()
                .join(" → ");
            log(&format!(
                "[point-order] 已按操场空间顺序经过：{sequence}；与点位编号顺序不同是本次显式选择"
            ));
        } else if bad.is_empty() {
            let seq: Vec<String> = sorted.iter().map(|x| format!("#{}@{}", x.0, x.1)).collect();
            log(&format!("[point-order] 顺序正确：{}", seq.join(" → ")));
        } else {
            // `isFixed` 全发 0 之后服务端认为「本场没有必经点」，也就不再
            // 判「按顺序通过所有点位」——那时这条日志纯属吓人。只有真的带上
            // 必经点（PACE_FORCE_NORMAL_POINT=0）才需要它。
            if crate::api::submit::force_normal_point() {
                log(&format!(
                    "[point-order] 顺序乱了（{}），但点位全部按普通点发出（本地推断：服务端没收到必经点 ⇒ 改判「按顺序通过所有点位」而不是「经过必经点位」这类命中判定）",
                    bad.join("；")
                ));
            } else {
                log(&format!(
                    "[point-order] 顺序错误：{}（本地推断：服务端是否按数组序比对「按顺序通过所有点位」**未坐实** ⇒ 这条只保证我们自己的命中归属与上报一致，不保证服务端判定）",
                    bad.join("；")
                ));
                log("[point-order] 重新规划或调整手绘轨迹，让轨迹只按点位次序穿过每个点");
            }
        }
        if !dup.is_empty() {
            log(&format!(
                "[point-order] ⚠ 有 {} 组点位落在同一个采样点上：{} ⇒ 两个点位的「首次经过位置」相同 ⇒ 命中归属不清（上报的 isPass/position 与「经过必经点位 / 至少通过2个普通点位」这类判定都受影响）",
                dup.len(),
                dup.join("；")
            ));
        }
    }
}
