#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""差速车（Gen5）直线控制用的配置和算法块，路线 / 场地作业的直线、圆弧（path_tracker.PathTracker）在用。纯计算，不依赖 ROS。

    CascadeConfig       直线内外环参数（IMU 航向保持内环 + 喷头横偏外环），differential_config 从这里取
    ImuFirstConfig      直线 IMU 为主、卫星拟合慢慢修（rtk_fit）的全部参数；用户定的门槛在 user_rules
    ImuFirstGuide       上面那套的实现：开头换算、拟合、跳点、天线挑选、侧滑、草地（每条线自己的，不跨线带，2026-11-27）
    learn_heading_offset / lateral_heading_step / imu_first_target 等   路线直线每拍调用的计算

2026-11-22 删掉了 A→B 定点画线的控制器 ImuLineTracker（App 早就不发记点、开始；路线、场地作业不用它）。
为什么用 IMU 航向内环而不是按曲率跟线：Gen5 底盘转向晚约 0.44 s（2026-09-30 实测），按曲率跟 0.8 m/s 来回大摆；
IMU 直行（heading_hold.HeadingHold，带 Smith 预估）实车 0.8 m/s 车头稳在目标 ±0.8° 内。

参数来源：内环现参数（kp 2.2 / ki 1.0 / kd 0.4，延迟 0.44 s）与 ±3° 是在 09-30 实测底盘模型上仿真挑的
（tests/test_line_cascade.py）；内环换成更温和的参数反而变差。外环 2026-10-02 由 k_e 0.6 / k_i 0.05 改为 0.8 / 0.3
（用户要水泵横偏 1.5 cm 以内）：旧外环纠不回每趟 −0.5～+1.2° 的测向偏差，按 10-02 实车数据校准的四种底盘仿真
95% 约 1.25 cm、整条线平均偏 0.8 cm；新外环 95% 约 0.45–0.55 cm、最大约 1 cm，测向偏 2° 时最大 1.4 cm。
k_e 1.3 / k_i 0.4（路线长直线外环那组）精度只好 0.05 cm，但底盘延迟到 0.5 s 就会因内环偏离 5° 中止，0.8 / 0.3
到 0.5 s 仍不中止（实测延迟 0.28–0.44 s）。停车瞄准 B 本身（end_aim_m），车速延迟按 10-01 实测 0.33 s 预估。
"""
import math
from collections import deque
from dataclasses import dataclass, field

from heading_hold import HoldConfig
from line_tracker import wrap
import user_rules as rules

DEG = math.pi / 180.0

# 中止 / 起步不了的原因（mission 的 message 用；off_line 等与 LineTracker 相同的代码由 app 翻译）
REASON_TEXT = {
    'imu_deviation': 'IMU 航向偏离目标超过 5°（被推歪、IMU 重启归零或装反）',
    'imu_stale': 'IMU 数据中断',
    'no_imu': '没有 IMU 航向（/imu/data）',
    # 路线 / 场地作业（path_tracker.SectionTracker）的中止原因；原来直接把英文代码显示给用户（2026-10-04）
    'pivot_timeout': '原地转向没转到位（转了 20 s，或补转 2 次仍差 5° 以上）',
    'not_stopped_at_cusp': '换向前车没停稳',
    'off_line': '偏离路线太远',
    'paint_start_unready': '起步尚未收稳，已停止起喷；请继续作业预览重新接入原线头',
    'paint_start_off_line': '到线头时喷头离线超过 5 cm',
}


@dataclass(frozen=True)
class CascadeConfig:
    cruise_mps: float = 0.8
    # 以下几项与 LineConfig 同名同义（原来 A→B 定点画线从 LineConfig 抄，2026-11-22 删了）
    accel_mps2: float = 0.5
    decel_mps2: float = 0.5
    min_mps: float = 0.06            # 终点前的蠕行速度，保证真的走到 B
    track_x_m: float = 0.0           # 沿线距离 s、起止按这个点（车体系 x），与记 A、B 的点相同
    track_y_m: float = 0.0           # 同上，车体系 y（左为正）
    start_max_offset_m: float = 0.5
    start_max_heading_rad: float = math.radians(30.0)
    start_before_a_m: float = 3.0    # 允许从 A 点后方最多这么远起步（助跑）
    abort_offset_m: float = 0.5
    abort_heading_rad: float = math.radians(45.0)
    slow_offset_m: float = 0.10      # 横偏超过它开始降速
    stop_tol_m: float = 0.02         # 与 LineConfig 同名；这里不再用来判到达（按 end_aim_m 瞄准 B 停）
    min_line_m: float = 1.0
    # 外环
    nozzle_x_m: float = 0.30         # 横偏量喷头：后轴前多少米
    nozzle_y_m: float = 0.0          # 喷头在车中线左多少米（右为负）
    # 2026-10-02 用户要水泵横偏 1.5 cm 以内：0.6 / 0.05 太软，每趟 −0.5～+1.2° 的测向偏差纠不回来（按 10-02 实车数据
    # 校准的四种底盘仿真：95% 1.25 cm、整条线平均偏 0.8 cm）；改成与路线作业长直线外环同一组（path_tracker
    # differential_config straight_outer_k_e / k_i）后 95% 约 0.5 cm、最差一趟 0.65 cm
    k_e: float = 0.8                 # 横偏 → 目标航向偏置，1/m
    k_i: float = 0.3                 # 横偏积分，1/m²
    max_bias_deg: float = 3.0        # 目标航向偏置限幅
    integ_band_m: float = 0.10       # |e| 小于它才积分（切入阶段不积）
    integ_max_deg: float = 2.5       # 积分项贡献的航向偏置上限（要盖得住测向偏差，实车见过 1.2°）
    offset_tau_s: float = 10.0       # 融合航向 − IMU 偏航的低通时间常数
    # 航向冲突期间不学习偏移；能否继续由融合质量和任务层喷头误差预算判断
    jump_deg: float = 0.5            # 开始 / 继续时参考航向离融合航向超过它就直接重定偏移
    # 目标限速转向（起步 / 继续时从当时的车头转到线方向）
    turn_rate_deg_s: float = 3.0     # 慢走时内环不积分，跟 r 的斜坡落后约 r/kp + r × 延迟 ≈ 2.7°（6°/s 会过 5° 停车）
    align_deg: float = 1.0           # 目标还差这么多没转到位就算「在对准」
    align_radius_m: float = 1.0      # 对准时车速上限 = 这个半径 × turn_rate（约 0.1 m/s）
    speed_delay_s: float = 0.33      # 底盘车速响应延迟，到 B 的刹停按它预估（2026-10-01 实车 26 次段尾停车等效延迟中位 0.33 s，
                                     # 四分位 0.29–0.37；09-30 估的 0.40 s 偏大，加上按 B 前 stop_tol 停，水泵平均停在 B 前约 4 cm）
    end_aim_m: float = 0.0           # 水泵停车瞄准 B 后多少米（0 = 正好停在 B；以前按 B 前 stop_tol_m 停，系统性少画 2 cm）
    hold: HoldConfig = field(default_factory=HoldConfig)    # 内环参数（与 IMU 直行相同）


def learn_heading_offset(offset, count, difference, dt, tau):
    """A/B 与路线直线共用的 IMU/绝对航向偏移学习；先平均，再低通。"""
    count += 1
    alpha = max(min(1.0, dt / tau), 1.0 / count)
    correction = alpha * difference
    return wrap(offset + correction), count, correction


def lateral_heading_step(cfg, e, distance, integral, target, line_yaw, offset, dt, frozen):
    """A/B 的横偏积分、目标偏角和目标限速；distance 必须是沿线位置增量。"""
    if not frozen and cfg.k_i > 0.0 and abs(e) < cfg.integ_band_m:
        lim = cfg.integ_max_deg * DEG / cfg.k_i
        integral = max(-lim, min(lim, integral + e * distance))
    bias = -math.atan(cfg.k_e * e) - cfg.k_i * integral
    lim = cfg.max_bias_deg * DEG
    bias = max(-lim, min(lim, bias))
    desired = wrap(line_yaw - offset + bias)
    step = cfg.turn_rate_deg_s * DEG * dt
    target = wrap(target + max(-step, min(step, wrap(desired - target))))
    aligning = abs(wrap(desired - target)) > cfg.align_deg * DEG
    return integral, bias, target, aligning


# ---- 直线 IMU 为主、卫星辅助（路线 / 场地作业的前进长直线） ----
# 2026-10-06 用户：IMU 直行（只按 IMU 航向开）中途车头稳在 ±1° 内，比卫星为主的直线走得好；「只要和 IMU 推算对不上，
# 直线上也听 IMU 的，靠 imu 走」，IMU 默认不漂。上面的 A/B 控制律里卫星从三处拧车头：IMU 与融合航向的偏移一直按
# 10 s 低通跟着卫星测向学、横偏 1 cm 车头就偏约 0.5°（最多 3°、每秒最快 3°）、横偏积分。这里改成：
#   1. 偏移 = 融合航向 − IMU 偏航，只在接管前学（车头几乎不转时取平均，离平均超过 offset_reject_deg 的样本丢掉），
#      攒够 lock_samples 个就锁住，这条线上不再跟卫星测向变；连续丢 offset_reject_lock 个（融合车头整段跳了一截）
#      就用跳之前已攒的平均锁住（够 offset_min_samples 个），助跑里再按卫星轨迹对角度；
#   2. 喷头横偏按「IMU 航向 × 走过的路」推算，卫星横偏只按距离尺度慢慢融进来（互补滤波），同时从卫星轨迹估出 IMU
#      参考航向还差多少（β），车头目标把 β 减掉。每条线都要靠卫星轨迹重新对：10-06 上午 18 趟路线 27 段直线实测，
#      双天线测向比实际走出来的方向偏 −0.66～+0.63°（往东 −0.2°、往西 +0.2°，跟方向有关，平均不掉），IMU 与实际
#      方向的差同一条线上变化 < 0.1°，但每次原地掉头 180° 后变 0.3–0.5°（转得多，刻度差一点点就出来）。所以助跑
#      和推算开始 fast_m 内按 fast_observer_m 快对准，上线以后按 observer_m；
#   3. 卫星横偏和推算差超过 jump_m 就当卫星跳了：不再用卫星，按 IMU 推算接着开、接着喷，不报错、不停；
#      差回到 rejoin_m 以内并持续 rejoin_s 才重新用；一直对不上就这条线按 IMU 走完，下一条线重新对；
#   4. 往回拉按推算横偏（deadband_m 以内不拉），车头最多偏 max_bias_deg，上线以后目标车头每秒最多改 rate_deg_s；
#      开喷后 head_m 内按 head_k_e / head_max_bias_deg（见 paint_pull）。
# 卫星位置不可信（推算中、降权、正在接回）时同 3，修正冻结。融合与地图显示不变，仍以卫星为准。
# 参数按 10-02 实车校准的仿真挑（会话 scratchpad sim/：A/C/E 三种底盘、0.8/0.5 m/s、1.2 m 助跑、测向每趟偏 ±0.6°）：
# 正常时真喷头 p95 与原 A/B 持平（0.57–0.68 vs 0.63–0.71 cm）、最差一趟 0.74–1.01 vs 1.09–1.27 cm、线头最差
# 1.03–1.26 vs 1.26–1.46 cm，车身小摆略小；测向偏到 −1～+1.2° 时 p95 0.63–0.70 vs 1.00–1.09 cm；卫星横跳 5 cm
# 3 s 或一直不回来，原 A/B 跟着拐、真喷头偏到 7 cm，这里 ≤ 1.6 cm；测向跳 3° 2 s 1.42 → 0.98 cm。
# 卫星噪声加倍（4 mm）时中位略差（0.8 m/s 1.04–1.07 vs 0.95 cm）、最差一趟仍好。


@dataclass(frozen=True)
class ImuFirstConfig:
    observer_m: float = 1.0          # 卫星横偏融进 IMU 推算的距离尺度，m：越大越信 IMU
    fast_observer_m: float = 0.4     # 对准阶段（助跑、推算开始 fast_m 内）的距离尺度：卫星快速把 IMU 方向对到线上
    fast_m: float = 2.0              # 推算开始后这么远内算对准阶段（另：助跑还没到线头也算）
    max_heading_fix_deg: float = 3.0  # β（卫星轨迹看出来的参考航向误差）上限
    # 喷头横偏（推算）在这以内不往回拉：助跑、线头段、不在喷时用 deadband_m（照旧 2 mm），画线时线头段之后按 paint_deadband_m
    # （和 k_e 一样在 head_blend_m 内过渡，见 paint_deadband）。11-21 用户「去死区」：2 mm 让平地整条线停在 +0.2–0.3 cm
    # 不回 0。线头段不去：起步模型（test_launch_settle）里线头也去掉死区时线头中位 0.37 → 0.50 cm（线头不能变差，用户规矩）
    deadband_m: float = rules.DEADBAND_M
    paint_deadband_m: float = rules.PAINT_DEADBAND_M
    # 画线时（线头之后）往回拉：横偏 → 车头偏置 k_e（1/m），车头最多偏 max_bias_deg。10-08 用户「慢慢修」：原来 0.8 / 1°，
    # 10-06 23:47 那条 37.8 m 线 22–24 m 推算偏右 1 cm 多，车头目标 2 m 内转 +0.55°，3 m 横挪约 2.5 cm，地上看得见一个弯；
    # 卫星那几米读大了约 1 cm，又冲到左边。改成 0.4 / 0.3°，1.5–2 cm 的偏差 4–6 m 内平缓收回。
    # 11-21 用户「去死区 + k_e 0.8」：草地中途侧滑拉不回（偏差 0.5–1 cm、最大 2–2.5 cm），改 0.8 / 0.6°。
    # 仿真（0.36 s 延迟车模型 + 卫星噪声 + 草地侧滑）：草地平均 0.89→0.70 cm、p95 1.9→1.5，平地 0.24→0.19；
    # 代价是卫星读偏 1 cm 持续 3 m 时线跟着多偏（最大 0.76→0.91 cm）
    k_e: float = rules.K_E
    max_bias_deg: float = rules.MAX_BIAS_DEG
    rate_deg_s: float = 1.0          # 上线以后目标车头每秒最多改这么多（原 A/B 3°/s）
    target_accel_deg_s2: float = 4.0  # RTK 拟合模式的目标角加速度；及时响应，同时避免拟合点更新时突变
    # 线头段：这条直线开喷处（线头 / 弯道出口 / 暂停后继续处）后 head_m 内仍按原来的 head_k_e / head_max_bias_deg
    # （线头精度不能变差，用户规矩），再 head_blend_m 内线性过渡到上面的 k_e / max_bias_deg；不在喷（转场段、停喷后的收尾）一直按原来的
    head_k_e: float = rules.HEAD_K_E
    head_max_bias_deg: float = rules.HEAD_MAX_BIAS_DEG
    head_m: float = rules.HEAD_M
    head_blend_m: float = rules.HEAD_BLEND_M
    jump_m: float = 0.02             # 卫星横偏和推算差超过它：卫星跳了，不用
    rejoin_m: float = 0.01           # 差回到这以内……
    rejoin_s: float = 1.0            # ……持续这么久才重新用卫星
    trust_from_m: float = 0.5        # 推算开始后这么远内卫星都用（先贴上卫星，不判跳）
    offset_reject_deg: float = 0.5   # 学偏移时离当前平均超过它的样本丢掉（卫星测向跳了）
    offset_min_samples: int = 10     # 攒够这么多才开始丢
    lock_samples: int = 50           # 攒够这么多（50 Hz 约 1 s）锁住偏移，开始推算
    # 已攒够 offset_min_samples、又连续丢这么多个（50 Hz 约 0.2 s）且丢的彼此差 ≤ offset_reject_deg：融合车头整段跳了
    # 一截，不是零星一两帧、也不是来回乱抖（乱抖照旧丢、不锁）。用跳之前攒的
    # 平均锁住开始推算（source partial），角度误差交给助跑里的卫星轨迹拟合（runup_fit）。原来一直丢、一直不锁：
    # 2026-11-28 054118 圆弧进线出来攒到 24 个，线头前 1.86 m 融合车头跳 +0.73°（σyaw 1.89 → 0.89 那一拍的位移校正），
    # 0.81 m 处又跳回 −0.67°，中间 105 个样本全丢，线头前 0.57 m 才锁住接管，接管后转向 ±4°/s 摆一下，线头后偏到
    # −2.45 cm；跳回来以后的平均（−17.51°）和跳之前（−17.53°）一样
    offset_reject_lock: int = 10
    # 车头转得比它快的样本不学偏移（挡原地转）。原来 2°/s（怕卫星测向比 IMU 晚）：10-06 晚 9 趟实车融合航向和 IMU 对
    # 陀螺回归，滞后 −4～+2 ms、高频差 0.02–0.03°（融合本来就用同一个陀螺推），不用挡；而助跑起步车头来回甩 3–5°/s、
    # 峰值 10°/s，2°/s 把样本大多丢掉，偏移喷线后 0.4–1.4 m 才锁住，线头 1 m 多由原路径跟踪开，跟着来回摆
    # （线头 2 m 弯 0.6–1.5 cm，线中 0.1–0.4 cm）
    gyro_max_deg_s: float = 15.0
    # 2026-10-06 下午用户：「基线变成 0.4 以下还在用卫星校正导致画出蛇形」。15:57 / 16:01 两趟双天线基线掉到
    # 0.32–0.38 m（标称 0.41），测向和 IMU 来回差 7–12°，跑的是 8411c884（还没有基线门槛）：卫星修正跟着纠，横偏来回 7.6–9.3 cm。用户又定：高于 0.42 m
    # 同样处理。基线不在 [min_baseline_m, max_baseline_m]（或刚出过、baseline_hold_s 内）：卫星修正全部冻结、偏移不学，
    # 只按 IMU 走（照常喷，同卫星跳点）
    # 2026-11-22 用户：「学开头换算还是按 0.40–0.44」（原 0.42：这台车基线中位 0.418、σ 0.0035，23–51 % 的帧 > 0.42，
    # 开头换算常学得晚）。rtk_fit 开着时卫星纠偏另按 fit_min/max_baseline_m，这一对只管学开头换算（直线、圆弧）
    min_baseline_m: float = rules.START_LEARN_BASELINE_M[0]
    max_baseline_m: float = rules.START_LEARN_BASELINE_M[1]
    baseline_hold_s: float = rules.START_LEARN_HOLD_S
    # 连续这么多帧测向出界才冻结（10-06 傍晚实车：基线中位 0.412 m，零星一两帧 0.395–0.399 / 0.420–0.432，每帧冻 1 s
    # 冻掉直线上中位 37%、开头 57–72%；零星出界那段卫星横偏去趋势 std 0.46 cm，和基线正常 0.41 cm 差不多，连续出界尾巴
    # 1.44 cm（95%）明显差）。3：冻结中位 37% → 14%，下午那种连续掉到 0.32–0.38 m 照样第三帧（约 0.4 s）就冻
    baseline_bad_frames: int = rules.BASELINE_BAD_FRAMES
    # 一条线开头基线就不对、偏移学不到：这段已攒够 offset_min_samples 个就用它先开，基线正常了再按卫星轨迹纠（用户 10-06 定的）；
    # 一个都没攒到就不接管、照原控制开。原来还能借上一条线对好的角度，2026-11-27 用户「就不能有什么记忆这种东西，一旦出错就
    # 乱套」删掉：每条线的换算只从这条线开头的融合车头（IMU + RTK 位移，gnss_fusion dual_heading_init_only）来
    # 2026-10-06 晚用户：「直接靠 imu 画线，卫星只看啥时候停水泵，不考虑 imu 偏移」。False：IMU 接管以后卫星不再修正
    # 横偏、不估 β，喷头横偏只按 IMU 航向 × 走过的路推算；IMU → 线方向的换算只用接管前按融合车头学的偏移。
    # 接管前（助跑、弯道出来那段本来就由卫星开）卫星照常定横偏，β 不估。
    # 沿线走到哪、什么时候停水泵、什么时候停车仍按卫星位置
    rtk_trim: bool = True
    # 2026-10-06 晚用户：「中途卫星好的时候接入修正，让数据在两者更好」。rtk_trim 关着、rtk_fit 开：卫星不逐拍拉横偏，
    # 把这条线到目前为止「卫星横偏 − IMU 推算」按走过的路攒起来（每 fit_bin_m 平均成一个点），拟合 起点横偏 a +
    # 角度差 b × 路程（卡尔曼，先验 a ~ fit_prior_m、b ~ fit_prior_deg）；喷头横偏 = IMU 推算 + a + b × 路程，β = b。
    # 数据越多越稳，角度纠准以后基本不动，线保持 IMU 那样直。卫星不可信 / 基线不对 / 跳点（同上）时不攒，只按 IMU
    rtk_fit: bool = False
    fit_bin_m: float = 0.25
    fit_noise_m: float = 0.004       # 一个点（fit_bin_m 平均）的卫星横偏误差；卫星噪声前后相关，取得比单拍大
    fit_prior_m: float = 0.005
    # 开头换算的误差：双天线测向比实际方向偏 −0.66～+0.63°（10-06 上午实测）、起步换算实测会差 0.3–0.9°（10-07）；
    # 原来按跨线带过来的误差收小（下限 0.5°），11-27 删跨线记忆后固定这么大
    fit_prior_deg: float = rules.FIT_PRIOR_DEG   # 11-28 晚 0.5 → 1.0°，见 user_rules.FIT_PRIOR_DEG
    # rtk_fit 的跳点只认「短距离内突然跳开」：和 jump_window_m 以前（中间断过就取断之前）最近用过的点比，扣掉已拟合的角度，
    # 差超过 jump_m + tan(jump_slope_deg) × 两点间距才算跳。10-06 傍晚实车 B→A 三趟：掉头后基线冻结前 3–5 m，换算错
    # 0.4–0.9°，卫星和推算按距离均匀拉开，基线一好差已 3.5–4.5 cm，原来按「差 > 2 cm」判成跳点，整条线没再用卫星，偏到 18–38 cm
    jump_window_m: float = 0.4
    jump_slope_deg: float = 1.5
    # 2026-10-06 傍晚 eaf2d772 两趟 101 m 线：App 上喷线（卫星）已明显偏离路线，车却不纠——一条线攒 150+ 点后拟合误差
    # 只剩 0.0007°，不再改；本场 IMU 换算漂约 −0.37°/min。用户：「喷的轨迹偏移了卫星轨迹却没有修正」要解决，同时保持 IMU
    # 的直线度。拟合改成跟踪：修正量 c（真实喷头横偏 − IMU 推算）和角度 b 都允许按距离随机游走（fit_walk_*），角度跟得上
    # 慢漂；用到推算上的修正和角度再按距离限速（fit_rate_m / fit_beta_rate_deg），一个坏点拉不动车，真实偏移一直在纠。
    # 卫星用不用：固定解 + 双天线基线在 [fit_min_baseline_m, fit_max_baseline_m]（用户定的可信规则 0.35–0.45 m，11-21 由 0.30–0.50 收紧，连续
    # baseline_bad_frames 帧出界才停），加上和 IMU 对不上的突然跳点不用；0.40–0.44 只管学开头换算
    # 修正量、角度本身的随机游走收小（漂移交给下面的漂移速度 r）：仿真今天的 101 m 线 IMU 不漂 / 漂 −0.4°/min 都是
    # p95 0.65 cm（游走 2 mm / 0.03° 时不漂 1.4 cm——卫星噪声被当成真变化）
    fit_walk_c_m: float = 0.0005      # 修正量随机游走，m/√m
    fit_walk_b_deg: float = 0.005     # 角度随机游走，°/√m
    # 角度本身每米变多少（IMU 漂移速度）也一起估：卫星好的时候学出来，进了卫星差的地方按它往前推（傍晚仿真今天的 101 m 线：
    # 坏区 60–97 m、IMU 漂 −0.4°/min 时，角度停在进坏区那一刻，到 97 m 又漂 0.3°、横偏 11 cm；IMU 不漂时学出来≈0）
    # 仿真今天的 101 m 线（坏区 60–97 m）：先验 0.01 / 游走 0.001 → IMU 漂 −0.4°/min p95 12.9 → 2.6 cm，但不漂时
    # 1.0 → 1.7 cm（把卫星噪声当漂移）；0.005 / 0.0003 → 5.9 / 1.4 cm（折中）；6 cm 鼓包 30 m 后都回 0
    fit_prior_rate_deg: float = 0.005  # 漂移速度先验，°/m（0.4°/min ≈ 0.008°/m）
    fit_walk_r_deg: float = 0.0003     # 漂移速度随机游走，°/m/√m
    fit_max_rate_deg: float = 0.05    # 漂移速度上限，°/m
    # 推算上的修正每走 1 m 最多变这么多，m。10-08 用户：每 0.8 m 最多 1.5 cm（原来每 1 m 1 cm）
    fit_rate_m: float = rules.FIT_RATE_M
    fit_beta_rate_deg: float = 0.15   # 用到目标车头上的角度每走 1 m 最多变这么多，°
    # 前 fit_start_m（推算开始算，含助跑）角度每米最多变 fit_start_beta_rate_deg：10-07 上午起步换算差 0.9°，拟合早就看出来了，
    # 按 0.15°/m 用了 6 m 才用上，线头后 2 m 偏到 2.8 cm。拟合点攒够 fit_start_points_m 以后才放快（一两个点定不了角度）
    fit_start_m: float = 6.0
    fit_start_beta_rate_deg: float = 0.5
    fit_start_points_m: float = 1.0
    # 直线助跑里（ImuFirstGuide.runup_fit，还没开喷，不管直线度）拟合点攒够 fit_start_points_m 以后，角度每米最多变
    # fit_runup_beta_rate_deg：2026-11-22 仿真，开头按双天线定、测向误差 ±1.5° 时，拟合在助跑里已经看出角度，按 0.5°/m 到线头
    # 才用上 0.1–0.6°；放到 2°/m 线头 0.3 m 内最差 1.16 → 0.81 cm（测向偏 +1.5°）。原来只给重启后第一条（没有跨线记忆），
    # 11-27 删掉跨线记忆后每条直线都这样（见 path_tracker._straight_first）
    fit_runup_beta_rate_deg: float = 2.0
    # 拟合起点（第一拍的卫星横偏）那一拍卫星不可信、第一个可信点和「起点 + 角度先验」的预测差超过 fit_anchor_sigma 倍标准差：
    # 起点错了，这一点重新当起点（见 ImuFirstGuide._fit_anchor）。10-07 仿真（遮挡较多 100 m）：暂停后重开那拍在多路径区、
    # 起点错 10 cm，第一个可信点把它算成角度错 2.3°，车斜着开出去。不一概重定：倒车助跑里第一拍常被判不可信但其实是准的，
    # 它和后面几米一起推起步角度（坏区前段·第二条线仿真：一概重定 3 m 后中位 3.5 → 5.5 cm）
    fit_anchor_sigma: float = 3.0
    # 10-07 用户：「app 地图显示已经偏离轨迹，但是没有及时纠正」。游走小（一个坏点拉不动车），持续的真偏差也被当噪声慢慢消化
    # （10-07 上午 14–17 m 卫星和拟合差 1.1–1.6 cm 持续 3 m 不动）：卫星点和拟合连续 persist_m 都在同一边差超过 persist_e_m，
    # 增加位置修正量的不确定度让拟合跟上；不把一个位置台阶直接当成角度误差。
    # 角度仍由连续沿程观测学习，推算上按 fit_rate_m / 角度限速拉回。
    persist_m: float = rules.PERSIST_M
    persist_e_m: float = rules.PERSIST_E_M
    # 跳动过滤（11-28 用户「跳动也当真偏也要过滤」，user_rules.PERSIST_JUMP_*）：可信卫星横偏（扣 IMU 推算和已拟合角度）
    # 走 jump_filter_window_m 就变了超过 jump_filter_step_m，算卫星跳了一下（不到 jump_m 的小跳，跳点门挡不住）；
    # 跳动处前后 persist_m 内开始的同侧偏差，真偏和位置跟随都要走满 persist_after_jump_m 才认。慢慢偏过去的照常 persist_m。
    jump_filter_step_m: float = rules.PERSIST_JUMP_STEP_M
    jump_filter_window_m: float = rules.PERSIST_JUMP_WINDOW_M
    persist_after_jump_m: float = rules.PERSIST_AFTER_JUMP_M
    # 2a018383：角度拟合很稳，位置却落后可信卫星 1.6 cm；只放开一次位置协方差仍会再次落后。
    # 喷线后，可信观测连续同侧超过 1 cm 达 1 m，单独启用横偏跟随：IMU + 已学角度预测，卫星按
    # 距离平滑校正位置。角度/侧滑继续由原拟合学习，不把位置差当成转角；修正仍限 fit_rate_m。
    # 回到线附近后放慢位置跟随，避免追逐毫米级卫星往复噪声；卫星不可信时只预测，不撤销已确认的位置。
    position_follow_min_e_m: float = rules.PERSIST_E_M
    position_follow_confirm_m: float = rules.PERSIST_M
    position_follow_tau_m: float = 0.35
    position_follow_near_tau_m: float = 1.5
    # 偏得多就快追（user_rules.FAST_FOLLOW_*）：跟位置时卫星和推算差 > fast_follow_e_m，修正每米最多 fast_follow_rate_m
    fast_follow_e_m: float = rules.FAST_FOLLOW_E_M
    fast_follow_rate_m: float = rules.FAST_FOLLOW_RATE_M
    fit_min_baseline_m: float = rules.HEADING_BASELINE_M[0]
    fit_max_baseline_m: float = rules.HEADING_BASELINE_M[1]
    # 跳点只挡短暂的：跳开后 jump_accept_s 内没回来、但新位置自己稳定（扣掉直线趋势后散布 ≤ rejoin_m），就认卫星，照常慢慢纠
    # （傍晚回放：原来跳一次就一直只靠 IMU，推算和卫星越拉越远）
    # 固定解一下跳出很远（> jump_accept_max_m）多半是整周解错了，不认，按 IMU 走
    jump_accept_s: float = 3.0
    jump_accept_max_m: float = 0.10
    # 卫星位置可靠才拿来纠（用户 10-06 晚定「四道关」：走直靠 IMU，卫星只在可靠时慢慢纠）。傍晚 100 m 线中间那块和同一块的
    # 纯 IMU 直行：卫星横偏几米内来回 15–22 cm，车头（IMU、双天线）稳在零点几度——卫星在跳。那块 vs 正常路段：接收机
    # σ = hypot(σn, σe) > 2.5 cm 98% vs 0%；两天线位置距离误差 > 3 cm 48% vs 0%；卫星 < 18 颗 46% vs 0%。连续
    # fit_quality_frames 帧不合格就停用，之后连续合格 fit_settle_s 才再用
    fit_max_sigma_m: float = rules.FIT_MAX_SIGMA_M
    # 两天线距离误差 3 → 5 cm、超限后恢复 2 → 0.5 s（10-07 用户定）：10-07 上午 25 m 线 17.7–22.7 m 误差零星 3.3–3.9 cm，
    # σ 1.8–1.9 cm、22–23 颗、基线 0.41 都正常，3 cm 一超就停、再等 2 s，5 m 没用卫星，偏了 3 cm 没纠。
    # 10-06 那块坏区靠 σ > 2.5 cm（98%）照样挡住
    fit_max_pair_m: float = rules.FIT_MAX_PAIR_M
    fit_pair_settle_s: float = rules.FIT_PAIR_SETTLE_S
    # 精度 ≤ 这个值的固定解一定采用（user_rules.RTK_ACCEPT_SIGMA_M，PathTracker._rtk_precise）。11-22 185721：σ ≤ 1.24 cm、
    # 35 颗以上、两天线差 ≤ 1.9 cm，只因基线读 0.424（> 0.42）起步放行一直不过，整条喷线卫星一拍没用，草地上偏到 5.9 cm
    fit_accept_sigma_m: float = rules.RTK_ACCEPT_SIGMA_M
    # 卫星数（主天线）：用户 10-06 晚定 20；10-08 用户改：低于 17 才不信。17–19 颗只在 σ ≤ fit_low_sats_max_sigma_m、
    # 两天线距离误差 < fit_low_sats_max_pair_m、固定解时照常信（10-06 16:32 那趟靠楼一侧主天线掉到 17–19 颗，σ ≤ 2.0 cm、
    # 两天线误差 ≤ 2.9 cm、一直固定解，卫星本来是好的，被 20 颗挡掉 18–26 m 没纠，按 IMU 偏了 2.5 cm）
    fit_min_sats: int = rules.SATS_MIN
    fit_full_sats: int = rules.SATS_FULL
    fit_low_sats_max_sigma_m: float = rules.LOW_SATS_MAX_SIGMA_M  # 10-08 下午用户 2.0 → 2.7 cm：10-06 22:08 那条线 8–14 m 17–19 颗、σ 2.2–2.4 cm，
                                                # 卫星报的往右 2.7 cm 和地上实际一致，被 2.0 挡掉只按 IMU 走偏了；
                                                # 11-22 用户收到 2.5（星少不能比 ≥20 颗松），那条线 2.2–2.4 cm 照样能用；
                                                # 11-26 用户放宽到 3.0，和 fit_max_sigma_m 一起
    fit_low_sats_max_pair_m: float = rules.LOW_SATS_MAX_PAIR_M
    # 两根天线对不上（位置距离误差 ≥ antenna_pick_pair_m）时，用和 IMU 推算对得上的那根（10-08 用户）。10-06 22:08 那条线
    # 15–20 m 主天线被干扰往左 5–9 cm、两天线差到 9–10 cm，副天线和 IMU 都说车没偏（地上实际也没偏）。
    # 副天线横偏 − 主天线横偏 在两根对得上时慢慢学成固定差（antenna_offset_samples 帧以上才算学好），用副天线时扣掉；
    # 一根和推算差 ≤ antenna_agree_m、另一根差超过 antenna_agree_m + antenna_margin_m 才选，不然照旧（≥ 20 颗且误差
    # ≤ fit_max_pair_m 用主天线，否则不用卫星）
    antenna_pick_pair_m: float = rules.ANTENNA_PICK_PAIR_M
    antenna_agree_m: float = rules.ANTENNA_AGREE_M
    antenna_margin_m: float = rules.ANTENNA_MARGIN_M
    antenna_offset_samples: int = 10
    antenna_fresh_s: float = 0.5
    # 助跑段（线头之前，还没喷，10-08 用户）：线头偏 0.5–2.1 cm（助跑起点就偏 1–3 cm，锁车头 1 m 后只剩 ~1.7 m 往回拉，
    # 按 k_e 0.8 / 1° 每米只拉回 ~55%；推算还在「慢慢修」，16:29 线头车以为 0.8 cm、卫星 2.1 cm）。助跑段推算直接往卫星靠
    # （每走 runup_rtk_tau_m 靠拢 63%，卫星可用且没判跳才靠），往回拉按 runup_k_e / runup_max_bias_deg，目标车头最快
    # runup_rate_deg_s、角加速度 runup_target_accel_deg_s2；横偏收小车头偏置跟着收，线头处短距离交接后恢复喷线策略。
    runup_rtk_tau_m: float = rules.RUNUP_RTK_TAU_M
    runup_k_e: float = rules.RUNUP_K_E
    runup_max_bias_deg: float = rules.RUNUP_MAX_BIAS_DEG
    runup_rate_deg_s: float = rules.RUNUP_RATE_DEG_S
    runup_target_accel_deg_s2: float = 8.0
    # 到线头不能同时撤掉位置对齐和纠偏力度；在最初半米连续交给喷线控制。
    # 不改变路径、助跑长度或开关喷边界。
    runup_blend_m: float = 0.5
    fit_quality_frames: int = rules.FIT_QUALITY_FRAMES
    fit_settle_s: float = rules.FIT_SETTLE_S
    # 侧坡侧滑（2026-10-11 用户「加 2、3」）：车在侧坡上往坡下溜，轨迹方向 − 车头 ≈ crab × 横滚（10-11 下午 2° 侧坡 12 条
    # 线全部按方向翻号，西→东 +0.10..+0.57°、东→西 −0.14..−0.60°，拟合 −0.16）；IMU 管车头、看不到。原来全靠拟合的角度 b
    # 慢慢学（还把上一条线反方向的侧滑带到下一条线开头）。现在拟合多一个量 k（侧滑 / 横滚），卫星轨迹和 IMU 推算的差由 b 和
    # k × ∫横滚 一起解释（卫星实时量侧滑），目标车头再减 k × 此刻横滚（坡一变就补）；k 带到下一条线。
    # 横滚用扣掉水平零点的（平地 ≈ 0），低通 crab_roll_tau_s（颠簸不进转向），超过 crab_max_roll_deg 或断了不补
    # 走向滞后（user_rules.TRACK_LAG_*，11-28）：转弯后车走的方向按里程 track_lag_m 一阶跟上车头，最多差 track_lag_max_deg
    # （跟踪器全程跟踪，每拍给 guide.track_lag_in）。推算横偏按「车头 + 滞后角」平移（不进喷头杠杆项）；目标车头再超前
    # track_lag_lead ×（想要的走向 − 模型走向），最多 track_lag_lead_max_deg。track_lag_m = 0 关
    track_lag_m: float = rules.TRACK_LAG_M
    track_lag_max_deg: float = rules.TRACK_LAG_MAX_DEG
    track_lag_lead: float = rules.TRACK_LAG_LEAD
    track_lag_lead_max_deg: float = rules.TRACK_LAG_LEAD_MAX_DEG
    # 滞后强度每条线在线学（user_rules.TRACK_LAG_LEARN / TRACK_LAG_GAIN_*，只在 rtk_fit）：推算、超前用的滞后角 = g × 模型滞后角。
    # g 由单独的小卡尔曼（修正量、角度、g；先验 g = 1 ± track_lag_gain_sigma）按拟合同样采用的卫星点学，楼下模式不学；
    # 主拟合不动，g 的标准差到 track_lag_gain_use_sigma 以内才用，每米最多挪 track_lag_gain_rate_m，限在
    # track_lag_gain_min…track_lag_gain_max（user_rules.TRACK_LAG_LEARN_MIN_DEG / MAX_DEG：滞后 0.1…1°）。
    # 用上之前和固定模型一模一样。guide.reset() 回到 1（每条线自己学）
    track_lag_learn: bool = rules.TRACK_LAG_LEARN
    track_lag_gain_sigma: float = rules.TRACK_LAG_GAIN_SIGMA
    track_lag_gain_max: float = rules.TRACK_LAG_GAIN_MAX
    track_lag_gain_min: float = rules.TRACK_LAG_GAIN_MIN
    track_lag_gain_use_sigma: float = rules.TRACK_LAG_GAIN_USE_SIGMA
    track_lag_gain_rate_m: float = rules.TRACK_LAG_GAIN_RATE_M
    # 跨线带着（user_rules.TRACK_LAG_CARRY_*；带多久由任务层定，见 line_mission）：guide.lag_memory 有记下这条方向轴
    # （差 track_lag_carry_match_deg 以内）的 g 就从它起，不确定度加 track_lag_carry_sigma
    track_lag_carry_match_deg: float = rules.TRACK_LAG_CARRY_MATCH_DEG
    track_lag_carry_sigma: float = rules.TRACK_LAG_CARRY_SIGMA
    crab_enabled: bool = True
    crab_prior: float = rules.CRAB_PRIOR
    crab_prior_sigma: float = 0.10
    crab_walk: float = 0.002           # k 每米随机游走，/√m
    crab_max: float = 0.4
    crab_roll_tau_s: float = 1.0
    crab_max_roll_deg: float = 8.0
    crab_roll_fresh_s: float = 0.3
    # 画线时往回拉加强（2026-10-11 用户）：卫星可信时喷头横偏同一边持续超过 boost_e_m 走满 boost_persist_m，车头最多偏
    # max_bias_deg 放到 boost_max_bias_deg；回到 boost_release_e_m 以内或卫星不可信恢复
    boost_e_m: float = rules.PERSIST_E_M
    boost_release_e_m: float = 0.005
    boost_persist_m: float = rules.PERSIST_M
    boost_max_bias_deg: float = rules.BOOST_MAX_BIAS_DEG
    # 草地模式（2026-11-21 用户「做草地模式」）：草地上车会侧滑，「IMU 车头 → 实际走向」的角度几米就变 0.2° 左右；
    # 拟合按 fit_walk_b_deg（0.005°/√m，平地这个角几乎不变）学得太慢。直线上按走过的路取最近 grass_window_m 的两轮
    # 电机电流（|A| 平均）中位数，≥ grass_on_a 算草地、≤ grass_off_a 才回平地（11-21 实录喷线 2 m 中位：平地最高 4.3 A、
    # 一般 2.2–2.4 A；草地一般 8–12 A）；草地时线头段之后（同 paint_pull 过渡）角度游走用 grass_fit_walk_b_deg。
    # 仿真（车头扰动按 11-21 草地实录校准）：在 k_e 0.8 / 0.6° 之上草地平均 0.75 → 0.61 cm（0.5 m/s）、0.86 → 0.63 cm
    # （0.8 m/s），草地卫星读偏 1 cm 也更好；平地开它卫星读偏时最大 0.87 → 1.2–1.4 cm，所以只在草地开。
    # 只记喷线中、车速 ≥ grass_min_speed_mps 的电流（停车、原地转、倒车助跑和慢速起步不进窗口：11-21 11:17 平地那趟
    # 倒车助跑、0.35 m/s 起步时两轮电流一个 10 A 一个 1 A 来回跳，中位数到 6 A，按「直线在开就记」会把平地认成草地）；
    # 电流读数断了 grass_current_fresh_s 清空回平地。回放 11-21 六趟：草地线线头后 78–100% 认成草地，平地 0%
    grass_enabled: bool = True
    grass_window_m: float = 2.0
    grass_on_a: float = rules.GRASS_ON_A
    grass_off_a: float = rules.GRASS_OFF_A
    grass_min_speed_mps: float = rules.GRASS_MIN_SPEED_MPS
    grass_current_fresh_s: float = 0.5
    grass_fit_walk_b_deg: float = 0.1
    # 楼下模式（2026-11-24 用户「写补丁先仿真」，user_rules.POOR_SKY_*）：楼下卫星被楼面反射，用上的星从 40 掉到 24、σ 1.25 →
    # 1.6–1.9 cm，卫星位置连着几米偏 1–1.5 cm；车跟着拉，平地直线鼓 1.6–4.2 cm（IMU 本身是直的）。σ（poor_sky_sigma_tau_s
    # 低通）> poor_sky_sigma_m、不是草地：这条直线进楼下模式（一条线里进了就不退，除非下面的出口）——线头段之后不往回拉
    # （paint_pull 的线头后部分 × poor_sky_pull_scale，加强往回拉不开），开头 fit_start_m 以后拟合角度用到车头上每米最多改
    # poor_sky_beta_rate_deg（开头照常 fit_start_beta_rate_deg：开头的角度有错在这几米里按卫星对掉），真偏 / 位置跟随门槛
    # 放到 poor_sky_follow_e_m。线头段照旧。
    # 出口（这条线退回平常、不再进）：拟合角度和正在用的差 > max(poor_sky_exit_deg, poor_sky_exit_sigma × 拟合误差)；
    # 可信卫星说喷头同一边偏 > poor_sky_exit_e_m 走满 poor_sky_exit_m（车真偏了）；认出草地。
    # 回放 11-24 楼下 6 条 × 4（车端真实代码，带过来角度误差 ±0.08°，user_rules.POOR_SKY_*）：鼓包 3.28 → 1.72 cm，
    # 最大 2.43 → 2.50 cm，线头不变。开头也放慢（0.1°/m）鼓包 1.9、最差 6.6；出口 4 cm 楼下卫星自己偏就误退，鼓包 2.1–2.4。
    # 6 m 后的角度限速 0.02 → 0.08°/m（11-24 晚）：0.02 时开头角度错、侧滑时线斜着走，回放见 user_rules.POOR_SKY_BETA_RATE_DEG
    poor_sky_enabled: bool = True
    poor_sky_sigma_m: float = rules.POOR_SKY_SIGMA_M
    poor_sky_sigma_tau_s: float = 2.0
    poor_sky_pull_scale: float = rules.POOR_SKY_PULL_SCALE
    poor_sky_beta_rate_deg: float = rules.POOR_SKY_BETA_RATE_DEG
    poor_sky_follow_e_m: float = rules.POOR_SKY_EXIT_E_M
    poor_sky_exit_deg: float = rules.POOR_SKY_EXIT_DEG
    poor_sky_exit_sigma: float = 3.0
    poor_sky_exit_e_m: float = rules.POOR_SKY_EXIT_E_M
    # 卫星横偏是两根天线原始解（PathTracker 原始解模式）时的出口门槛（11-27 用户，user_rules.POOR_SKY_EXIT_RAW_E_M）
    poor_sky_exit_raw_e_m: float = rules.POOR_SKY_EXIT_RAW_E_M
    poor_sky_exit_m: float = rules.POOR_SKY_EXIT_M
    # 卫星横偏用原始双天线固定解（11-27 用户，user_rules.STRAIGHT_RAW_*，PathTracker._straight_raw_lateral）：
    # 两根天线各自按 IMU 参考航向换算到喷头，差 ≤ raw_pair_m 才用；对不上沿用上次的最多 raw_hold_s；
    # 一帧超过 raw_fresh_s 不新鲜。从没收到过两根天线原始解时照旧用融合位置。
    raw_lateral: bool = rules.STRAIGHT_RAW_LATERAL
    raw_pair_m: float = rules.STRAIGHT_RAW_PAIR_M
    raw_hold_s: float = rules.STRAIGHT_RAW_HOLD_S
    raw_fresh_s: float = rules.STRAIGHT_RAW_FRESH_S

    def __post_init__(self):
        for name in ('observer_m', 'fast_observer_m', 'max_heading_fix_deg', 'k_e', 'max_bias_deg', 'rate_deg_s', 'jump_m',
                     'rejoin_m', 'rejoin_s', 'offset_reject_deg', 'gyro_max_deg_s', 'fit_bin_m', 'fit_noise_m',
                     'fit_prior_m', 'fit_prior_deg', 'jump_window_m', 'jump_slope_deg', 'fit_rate_m', 'fit_beta_rate_deg', 'jump_accept_s', 'jump_accept_max_m',
                     'fit_max_sigma_m', 'fit_max_pair_m', 'fit_accept_sigma_m', 'fit_settle_s', 'fit_pair_settle_s',
                     'fit_low_sats_max_sigma_m', 'fit_low_sats_max_pair_m',
                     'antenna_pick_pair_m', 'antenna_agree_m', 'antenna_margin_m', 'antenna_fresh_s',
                     'runup_rtk_tau_m', 'runup_k_e', 'runup_max_bias_deg', 'runup_rate_deg_s', 'runup_target_accel_deg_s2', 'runup_blend_m',
                     'fit_prior_rate_deg', 'fit_walk_r_deg', 'fit_max_rate_deg', 'fit_start_beta_rate_deg', 'fit_runup_beta_rate_deg',
                     'persist_m', 'persist_e_m', 'position_follow_min_e_m', 'position_follow_confirm_m',
                     'jump_filter_step_m', 'jump_filter_window_m', 'persist_after_jump_m',
                     'position_follow_tau_m', 'position_follow_near_tau_m', 'fast_follow_e_m', 'fast_follow_rate_m', 'fit_anchor_sigma', 'target_accel_deg_s2',
                     'head_k_e', 'head_max_bias_deg', 'crab_prior_sigma', 'crab_max', 'crab_roll_tau_s',
                     'crab_max_roll_deg', 'crab_roll_fresh_s', 'boost_e_m', 'boost_release_e_m', 'boost_persist_m',
                     'boost_max_bias_deg', 'grass_window_m', 'grass_on_a', 'grass_off_a', 'grass_min_speed_mps',
                     'grass_current_fresh_s', 'grass_fit_walk_b_deg', 'poor_sky_sigma_m', 'poor_sky_sigma_tau_s',
                     'poor_sky_beta_rate_deg', 'poor_sky_follow_e_m', 'poor_sky_exit_deg',
                     'poor_sky_exit_sigma', 'poor_sky_exit_e_m', 'poor_sky_exit_raw_e_m', 'poor_sky_exit_m',
                     'raw_pair_m', 'raw_hold_s', 'raw_fresh_s'):
            value = getattr(self, name)
            if not math.isfinite(value) or value <= 0:
                raise ValueError(name + ' 必须是有限正数')
        if not (math.isfinite(self.track_lag_m) and self.track_lag_m >= 0.0):
            raise ValueError('track_lag_m 必须是有限非负数（0 = 关）')
        for name in ('track_lag_max_deg', 'track_lag_lead_max_deg'):
            if not (math.isfinite(getattr(self, name)) and getattr(self, name) > 0.0):
                raise ValueError(name + ' 必须是有限正数')
        if not (math.isfinite(self.track_lag_lead) and self.track_lag_lead >= 0.0):
            raise ValueError('track_lag_lead 必须是有限非负数')
        if type(self.track_lag_learn) is not bool:
            raise ValueError('track_lag_learn 必须是 True 或 False')
        for name in ('track_lag_gain_sigma', 'track_lag_gain_use_sigma', 'track_lag_gain_rate_m',
                     'track_lag_carry_match_deg', 'track_lag_carry_sigma'):
            if not (math.isfinite(getattr(self, name)) and getattr(self, name) > 0.0):
                raise ValueError(name + ' 必须是有限正数')
        if not (math.isfinite(self.track_lag_gain_max) and self.track_lag_gain_max >= 1.0):
            raise ValueError('track_lag_gain_max 必须是有限数且不小于 1（先验 1 要在范围里）')
        if not (math.isfinite(self.track_lag_gain_min) and 0.0 <= self.track_lag_gain_min <= 1.0):
            raise ValueError('track_lag_gain_min 必须在 0…1（先验 1 要在范围里）')
        if type(self.grass_enabled) is not bool:
            raise ValueError('grass_enabled 必须是 True 或 False')
        if type(self.raw_lateral) is not bool:
            raise ValueError('raw_lateral 必须是 True 或 False')
        if type(self.poor_sky_enabled) is not bool:
            raise ValueError('poor_sky_enabled 必须是 True 或 False')
        if not (math.isfinite(self.poor_sky_pull_scale) and 0.0 <= self.poor_sky_pull_scale <= 1.0):
            raise ValueError('poor_sky_pull_scale 必须在 0..1')
        if self.grass_off_a > self.grass_on_a:
            raise ValueError('grass_off_a 不能大于 grass_on_a')
        if not math.isfinite(self.crab_prior) or abs(self.crab_prior) > self.crab_max:
            raise ValueError('crab_prior 必须在 ±crab_max 内')
        if not math.isfinite(self.crab_walk) or self.crab_walk < 0:
            raise ValueError('crab_walk 必须是有限非负数')
        if type(self.crab_enabled) is not bool:
            raise ValueError('crab_enabled 必须是 True 或 False')
        if self.boost_release_e_m > self.boost_e_m:
            raise ValueError('boost_release_e_m 不能大于 boost_e_m')
        for name in ('deadband_m', 'paint_deadband_m', 'trust_from_m', 'fast_m', 'min_baseline_m', 'max_baseline_m', 'baseline_hold_s',
                     'fit_walk_c_m', 'fit_walk_b_deg', 'fit_min_baseline_m', 'fit_max_baseline_m', 'fit_start_m',
                     'fit_start_points_m', 'head_m', 'head_blend_m'):
            value = getattr(self, name)
            if not math.isfinite(value) or value < 0:
                raise ValueError(name + ' 必须是有限非负数')
        if self.min_baseline_m > self.max_baseline_m or self.fit_min_baseline_m > self.fit_max_baseline_m:
            raise ValueError('基线下限不能大于上限')
        if self.rejoin_m > self.jump_m:
            raise ValueError('rejoin_m 不能大于 jump_m')
        if type(self.rtk_trim) is not bool or type(self.rtk_fit) is not bool:
            raise ValueError('rtk_trim、rtk_fit 必须是 True 或 False')
        if self.rtk_trim and self.rtk_fit:
            raise ValueError('rtk_trim 和 rtk_fit 只能开一个')
        for name in ('offset_min_samples', 'lock_samples', 'offset_reject_lock', 'baseline_bad_frames', 'fit_min_sats', 'fit_full_sats',
                     'fit_quality_frames', 'antenna_offset_samples'):
            if type(getattr(self, name)) is not int or getattr(self, name) < 1:
                raise ValueError(name + ' 必须是正整数')
        if self.fit_min_sats > self.fit_full_sats:
            raise ValueError('fit_min_sats 不能大于 fit_full_sats')


class ImuFirstGuide:
    """一条直线（一个直线小段）的 IMU 偏移、喷头横偏推算和卫星跳点判断；纯计算。换线 / 暂停后 reset。"""

    def __init__(self, config=ImuFirstConfig()):
        self.cfg = config
        self.lag_memory = None       # 跨线带着的滞后强度（TrackLagMemory，任务层给；None = 每条线自己学）。reset 不清
        self.line_axis = None        # 这条直线的方向，rad（跟踪器每拍给，跨线记忆按它模 180° 找）。reset 不清
        self.reset()

    def reset(self):
        self.offset = None           # 融合航向 − IMU 偏航，rad
        self.offset_n = 0
        self.offset_rejected = 0
        self._reject_run = 0         # 连续丢了几个（彼此对得上的）
        self._reject_ref = None      # 这一串丢的第一个
        self.locked = False
        self.source = None           # learned 这段学的 / partial 基线坏了或融合车头跳了，用已攒的
        self.e = None                # 喷头横偏估计，m（线左为正）
        self.beta = 0.0              # 真实车头 − IMU 参考航向（偏航 + 偏移），rad
        self.mode = 'rtk'            # rtk：卫星在修正；imu：卫星和推算对不上，只按 IMU
        self.innovation = None       # 卫星横偏 − 推算，m
        self.jumps = 0
        self.imu_only_s = 0.0
        self._agree_s = 0.0
        self.fast = True
        self._runup = False          # 这一拍在助跑里（调用方给的 fast，不含推算开始 fast_m）
        self.runup_fit = False       # 助跑里按卫星轨迹尽快定角度（直线每条都开，调用方设，见 path_tracker._straight_first）
        self._rel = None
        self._travel = 0.0
        self.fit_points = 0          # rtk_fit：已拟合的点数
        self._fit_hist = deque()     # rtk_fit：最近用过的 (路程, 卫星横偏 − IMU 推算横移)，判跳点的参照
        self._jump_ref = None        # rtk_fit：跳开前的参照 (路程, 值, 当时拟合的角度)
        self._jump_after = []        # rtk_fit：跳开以后的 (路程, 值)，看新位置稳不稳
        self._jump_s = 0.0           # rtk_fit：跳开以后卫星可用的时间
        self._jump_step = 0.0        # rtk_fit：跳开那一下差了多少
        self.jumps_accepted = 0
        self._persist = None         # rtk_fit：最近同一边差超过 persist_e_m / 2 的连续点 (路程, 差)
        self._persist_start = 0.0    # rtk_fit：这一段同一边的差从哪儿（路程）开始
        self.persists = 0            # 认过几次真偏
        self._step_hist = deque()    # rtk_fit 跳动过滤：最近 jump_filter_window_m 的 (路程, 卫星横偏 − IMU 推算)
        self._step_u = None          # 上一次小跳动在哪儿（路程），没有为空
        self.small_jumps = 0         # 小跳动次数（遥测 first_small_jumps）
        self._position_start_u = 0.0 # 位置跟随：这一段同一边的偏差从哪儿（路程）开始
        self.rtk_accepted = False    # 当前观测实际通过质量及跳点门（遥测 straight.rtk_accepted）
        self.target_rate = 0.0       # 平滑目标的连续角速度，rad/s
        self._fit = None             # rtk_fit：(起点横偏, IMU 推算横移, [c, b, r, k], P, 当前这一格（见 _empty_cell）)
        self.track_lag_in = 0.0      # 跟踪器每拍给：模型走向 − IMU 车头，rad（ImuFirstConfig.track_lag_*）
        self.track_lag = 0.0         # 此刻推算、超前用的滞后角，rad（关掉时 0）= track_lag_gain × track_lag_in
        self.track_lag_gain = 1.0    # 这条线正在用的滞后强度（ImuFirstConfig.track_lag_learn；每条线从 1 起）
        self._lag_est = None         # 在线学滞后强度的小卡尔曼：x [修正量 a, 角度 b, 强度 g]、P、上一点路程 u、模型滞后横移 L
        self.rtk_verified = False    # 这拍 RTK 经载波相位核对过没跳（调用方给）：偏得多就快追只在这时开
        self.crab = 0.0              # 此刻补的侧滑角（k × 横滚），rad；目标车头再减它（见 ImuFirstConfig.crab_*）
        self.roll = None             # 此刻用的横滚（低通、扣掉水平零点），rad；没有为空
        self.fit_e = None            # 慢速角度拟合给出的位置，和实际控制横偏分开记录
        self._position_e = None      # 持续可信横偏确认后的独立位置估计
        self._position_rel = None
        self._position_heading = 0.0
        self._position_sign = 0
        self._position_confirmed_m = 0.0
        self._position_correction = 0.0
        self.grass_weight = 0.0      # 草地模式权重 0..1（跟踪器每拍给，见 ImuFirstConfig.grass_*）：拟合角度游走往 grass_fit_walk_b_deg 放
        self.poor_sky = False        # 楼下模式（ImuFirstConfig.poor_sky_*）：这条线进了就不退，除非出口
        self.poor_sky_exit = None    # 退出的原因：angle 角度对不上 / offset 车真偏了 / grass 草地；退了这条线不再进
        self.raw_measured = False    # 这拍卫星横偏是不是两根天线原始解（update 的 raw）
        self._poor_far = (0, 0.0)    # 楼下模式里可信卫星说喷头同一边偏超过 poor_sky_exit_e_m 的 (边, 走了多远)

    def set_poor_sky(self, poor, grass):
        """跟踪器每拍给：poor 卫星差（σ 低通超过 poor_sky_sigma_m），grass 认出草地。见 ImuFirstConfig.poor_sky_*。"""
        if not self.cfg.poor_sky_enabled or self.poor_sky_exit is not None:
            return
        if grass:
            if self.poor_sky:
                self._leave_poor_sky('grass')
            return
        if poor:
            self.poor_sky = True

    def _leave_poor_sky(self, reason):
        self.poor_sky = False
        self.poor_sky_exit = reason

    def _persist_e_m(self):
        """真偏（_persist_check）门槛：楼下模式放到 poor_sky_follow_e_m。"""
        cfg = self.cfg
        return max(cfg.persist_e_m, cfg.poor_sky_follow_e_m) if self.poor_sky else cfg.persist_e_m

    def _walk_b(self):
        """拟合角度 b 的随机游走，rad/√m：平地 fit_walk_b_deg，草地按 grass_weight 放到 grass_fit_walk_b_deg。"""
        cfg = self.cfg
        w = max(0.0, min(1.0, self.grass_weight))
        return (cfg.fit_walk_b_deg + w * (cfg.grass_fit_walk_b_deg - cfg.fit_walk_b_deg)) * DEG

    @property
    def travel(self):
        """推算开始后往前走了多远，m。"""
        return self._travel

    def learn_offset(self, difference, gyro):
        """接管前每拍一个样本：difference = 融合航向 − IMU 偏航（同一时刻），gyro 陀螺 z（rad/s）。返回是否用上。"""
        cfg = self.cfg
        if self.locked or not math.isfinite(difference) or not math.isfinite(gyro):
            return False
        if abs(gyro) > cfg.gyro_max_deg_s * DEG:
            return False
        if self.offset is None:
            self.offset, self.offset_n = wrap(difference), 1
        else:
            d = wrap(difference - self.offset)
            if self.offset_n >= cfg.offset_min_samples and abs(d) > cfg.offset_reject_deg * DEG:
                self.offset_rejected += 1
                # 丢的样本彼此也对得上（同一截跳变）才连着数；来回乱跳的从这一个重新数
                if self._reject_run and abs(wrap(difference - self._reject_ref)) <= cfg.offset_reject_deg * DEG:
                    self._reject_run += 1
                else:
                    self._reject_run, self._reject_ref = 1, wrap(difference)
                if self._reject_run >= cfg.offset_reject_lock:
                    # 融合车头整段跳了：用跳之前攒的锁住（见 ImuFirstConfig.offset_reject_lock）
                    self.locked, self.source = True, 'partial'
                return False
            self._reject_run = 0
            self.offset_n += 1
            self.offset = wrap(self.offset + d / self.offset_n)
        if self.offset_n >= cfg.lock_samples:
            self.locked, self.source = True, 'learned'
        return True

    def lock_without_baseline(self):
        """基线不对、偏移还没锁时调用：已攒够 offset_min_samples 个就用已攒的（不借别的线的，11-27 删跨线记忆）。返回是否锁上。"""
        if self.locked:
            return True
        if self.offset is not None and self.offset_n >= self.cfg.offset_min_samples:
            self.locked, self.source = True, 'partial'
            return True
        return False

    def fit_rate(self):
        """rtk_fit：拟合出的漂移速度 (rad/m, 误差 rad/m)，还没开始拟合为 None。"""
        return None if self._fit is None else (self._fit['x'][2], math.sqrt(max(0.0, self._fit['P'][2][2])))

    def fit_sigma(self):
        """rtk_fit：拟合出的角度差的误差（rad），还没开始拟合为 None。"""
        return None if self._fit is None else math.sqrt(max(0.0, self._fit['P'][1][1]))

    def update(self, measured, rel, distance, dt, nozzle, rtk_ok, fast=False, steering=False, roll=None, raw=False):
        """锁住偏移以后每拍一次。measured：卫星（融合位置，天线杠杆臂按 rel + β 改算）量的喷头横偏，m；
        rel：IMU 参考航向 − 线方向，rad；distance：这一拍往前走的路，m；nozzle：喷头（车体前, 左），m；
        rtk_ok：这一拍卫星位置可以用来修正；fast：对准阶段（调用方另判，推算开始 fast_m 内也算）；
        steering：IMU 内环已经在开（rtk_trim、rtk_fit 都关时，这以后卫星不再修正）；roll：此刻横滚（低通、扣零点，rad），
        没有为空（不补侧滑）。raw：measured 是两根天线原始解（两根对得上才给，楼下模式出口按 poor_sky_exit_raw_e_m）。
        返回喷头横偏估计。"""
        cfg = self.cfg
        self.raw_measured = bool(raw)
        self.fast = fast or self._travel < cfg.fast_m
        self._runup = bool(fast)
        if cfg.rtk_fit:
            return self._fit_update(measured, rel, distance, dt, nozzle, rtk_ok, roll)
        if not cfg.rtk_trim and steering:
            rtk_ok = False
        if self.e is None:
            self.e, self._rel, self._travel = measured, rel, 0.0
            self.innovation = 0.0
            return self.e
        nx, ny = nozzle
        h, hp = rel + self.beta, self._rel + self.beta
        # 后轴横移（按两拍的平均航向）+ 车头转动带着喷头横移；β 是认知修正、不是真转，不进杠杆项
        self.e += distance * math.sin(0.5 * (h + hp)) + nx * (math.sin(h) - math.sin(hp)) + ny * (math.cos(h) - math.cos(hp))
        self._rel = rel
        self._travel += abs(distance)
        r = measured - self.e
        self.innovation = r
        use = rtk_ok
        if rtk_ok and self._travel > cfg.trust_from_m:
            if self.mode == 'rtk' and abs(r) > cfg.jump_m:
                self.mode, self._agree_s = 'imu', 0.0
                self.jumps += 1
            elif self.mode == 'imu':
                self._agree_s = self._agree_s + dt if abs(r) <= cfg.rejoin_m else 0.0
                if self._agree_s >= cfg.rejoin_s:
                    self.mode = 'rtk'
            use = self.mode == 'rtk'
        if self.mode == 'imu':
            self.imu_only_s += dt
        if use:
            scale = cfg.fast_observer_m if self.fast else cfg.observer_m
            k = min(0.5, abs(distance) / scale)
            self.e += 2.0 * k * r
            if cfg.rtk_trim:
                lim = cfg.max_heading_fix_deg * DEG
                self.beta = max(-lim, min(lim, self.beta + k / scale * r))
        return self.e

    def _jump_check(self, r, dt, rtk_ok):
        """卫星横偏和推算差 r：判跳点 / 回来（同 update）。返回这拍卫星能不能用。"""
        cfg = self.cfg
        use = rtk_ok
        if rtk_ok and self._travel > cfg.trust_from_m:
            if self.mode == 'rtk' and abs(r) > cfg.jump_m:
                self.mode, self._agree_s = 'imu', 0.0
                self.jumps += 1
            elif self.mode == 'imu':
                self._agree_s = self._agree_s + dt if abs(r) <= cfg.rejoin_m else 0.0
                if self._agree_s >= cfg.rejoin_s:
                    self.mode = 'rtk'
            use = self.mode == 'rtk'
        if self.mode == 'imu':
            self.imu_only_s += dt
        return use

    def _fit_jump_check(self, z, u, dt, rtk_ok):
        """rtk_fit 的跳点（见 ImuFirstConfig.jump_window_m）。z = 卫星横偏 − IMU 推算横移，u = 路程。返回这拍卫星能不能用。
        跳开以后，回到跳开前那条趋势（参照点 + 当时的角度 × 距离）rejoin_m 内持续 rejoin_s 才再用；一直不回来就这条线按 IMU 走完。"""
        cfg, hist = self.cfg, self._fit_hist
        if not rtk_ok:
            # 恢复证据必须连续；质量中断前的稳定帧不能在恢复后接着计时。
            self._agree_s = self._jump_s = 0.0
            self._jump_after.clear()
            if self.mode == 'imu':
                self.imu_only_s += dt
            return False
        b = self._fit_now(u)[1]
        if self.mode == 'rtk':
            while len(hist) >= 2 and hist[1][0] <= u - cfg.jump_window_m:
                hist.popleft()
            if hist and self._travel > cfg.trust_from_m:
                ru, rz = hist[0]
                du = u - ru
                if abs(z - rz - b * du) > cfg.jump_m + math.tan(cfg.jump_slope_deg * DEG) * du:
                    self.mode, self._agree_s, self._jump_ref = 'imu', 0.0, (ru, rz, b)
                    self._jump_after, self._jump_s, self._jump_step = [], 0.0, z - rz - b * du
                    self.jumps += 1
        else:
            ru, rz, rb = self._jump_ref
            self._agree_s = self._agree_s + dt if abs(z - rz - rb * (u - ru)) <= cfg.rejoin_m else 0.0
            self._jump_s += dt
            self._jump_after.append((u, z))
            if self._agree_s >= cfg.rejoin_s:
                self.mode = 'rtk'
            elif self._jump_s >= cfg.jump_accept_s and abs(self._jump_step) <= cfg.jump_accept_max_m and self._settled():
                step = z - self._fit_now(u)[0]
                # 没回来但新位置稳定、跳开那一下不远：认卫星，让卡尔曼的修正量能挪过去（推算上仍按 fit_rate_m 慢慢挪）。
                # 只按 IMU 走的这段推算和卫星又差出去多少都一起认（傍晚回放：按累积差判就一直认不上）
                self._fit['P'][0][0] += step * step
                if self._lag_est is not None:
                    self._lag_est['P'][0][0] += step * step
                self.mode = 'rtk'
                self.jumps_accepted += 1
                hist.clear()
        if self.mode == 'imu':
            self.imu_only_s += dt
            return False
        hist.append((u, z))
        return True

    def pull_to(self, measured, fraction):
        """助跑段（还没喷）：推算横偏按 fraction（0–1）直接往卫星横偏 measured 靠；拟合的修正量一起挪，开喷时接着用。

        runup_fit 开着（直线）时卡尔曼状态 x 不挪，只按卫星点更新：2026-11-22 仿真，每拍把 x 的修正量 c 也往卫星拉，
        起步换算角度错 1.8° 时卫星和推算按距离拉开的差全被这里当位置吃掉，助跑 2 m 拟合角度只学到 0.6°（拉开 5.6 cm），
        线头 −3.3 cm 的那种就是这样；不挪以后走 1.2 m 就学到 1.6°（真值 1.8°）。"""
        if self.e is None or self._fit is None or not math.isfinite(measured):
            return
        d = max(0.0, min(1.0, fraction)) * (measured - self.e)
        self._fit['c'] += d
        if not self.runup_fit:
            self._fit['x'][0] += d
        self.e += d
        if self._position_e is not None:
            self._position_e += d
        if self.fit_e is not None:
            self.fit_e += d

    def source_changed(self):
        """卫星横偏换了来源（主 / 副天线）：跳点参照从这一拍重新攒，两根天线之间的差不算跳。"""
        self._fit_hist.clear()
        self._step_hist.clear()
        self._position_sign = 0
        self._position_confirmed_m = 0.0

    def _settled(self):
        """跳开以后最近 jump_accept_s 的卫星点自己稳定：扣掉直线趋势后散布 ≤ rejoin_m。"""
        pts = self._jump_after[-int(max(2, self.cfg.jump_accept_s * 50)):]
        if len(pts) < 10 or pts[-1][0] - pts[0][0] < 0.2:
            return False
        n = len(pts)
        mu = sum(p[0] for p in pts) / n
        mz = sum(p[1] for p in pts) / n
        suu = sum((p[0] - mu) ** 2 for p in pts)
        k = sum((p[0] - mu) * (p[1] - mz) for p in pts) / suu if suu > 0 else 0.0
        return max(abs(p[1] - mz - k * (p[0] - mu)) for p in pts) <= self.cfg.rejoin_m

    def _fit_update(self, measured, rel, distance, dt, nozzle, rtk_ok, roll=None):
        """rtk_fit（见 ImuFirstConfig）：喷头横偏 = IMU 推算 + 修正 c；卫星可用时每 fit_bin_m 平均成一个点，卡尔曼跟踪
        [c, 角度 b, 角度变化 r, 侧滑 k]（c 随路程按 b + k × 横滚 增长，都按距离随机游走）；用到推算和目标车头上的 c、b
        再按距离限速，侧滑按 k × 此刻横滚直接补（crab）。"""
        cfg = self.cfg
        use_roll = (cfg.crab_enabled and roll is not None and math.isfinite(roll)
                    and abs(roll) <= cfg.crab_max_roll_deg * DEG)
        phi = roll if use_roll else 0.0
        self.roll = roll if use_roll else None
        if self.e is None:
            self.rtk_accepted = rtk_ok
            sc, sb, sr = cfg.fit_prior_m, math.sin(cfg.fit_prior_deg * DEG), cfg.fit_prior_rate_deg * DEG
            k0, sk = (cfg.crab_prior, cfg.crab_prior_sigma) if cfg.crab_enabled else (0.0, 0.0)
            self._fit = dict(e0=measured, imu=0.0, x=[0.0, 0.0, 0.0, k0],
                             P=[[sc * sc, 0.0, 0.0, 0.0], [0.0, sb * sb, 0.0, 0.0], [0.0, 0.0, sr * sr, 0.0],
                                [0.0, 0.0, 0.0, sk * sk]],
                             u=0.0, Phi=0.0, phi_total=0.0, lam_total=0.0, used_total=0.0,
                             cell=self._empty_cell(), c=0.0, b=0.0, anchor=not rtk_ok)
            self.track_lag_gain = 1.0
            self._lag_est = None
            if cfg.track_lag_learn and cfg.track_lag_m > 0.0:
                g0, var0 = 1.0, cfg.track_lag_gain_sigma ** 2
                carried = self._lag_carried()
                if carried is not None:
                    # 前面同一方向轴的线学到的：从它起（助跑、线头就用上），不确定度加 track_lag_carry_sigma，不超过原先验
                    g0, var0 = carried[0], min(var0, carried[1] + cfg.track_lag_carry_sigma ** 2)
                    self.track_lag_gain = carried[2]
                sa = 0.05                   # 修正量不管：起点横偏 + 推算里已经用上的滞后横移都在这里
                self._lag_est = dict(x=[0.0, 0.0, g0], u=0.0, L=0.0,
                                     P=[[sa * sa, 0.0, 0.0], [0.0, sb * sb, 0.0], [0.0, 0.0, var0]])
            self.e, self._rel, self._travel, self.innovation = measured, rel, 0.0, 0.0
            self.fit_e = measured
            self.crab = k0 * phi
            return self.e
        nx, ny = nozzle
        h, hp = rel, self._rel
        f = self._fit
        f['imu'] += distance * math.sin(0.5 * (h + hp)) + nx * (math.sin(h) - math.sin(hp)) + ny * (math.cos(h) - math.cos(hp))
        lam_in = self.track_lag_in if cfg.track_lag_m > 0.0 else 0.0
        self.track_lag = self.track_lag_gain * lam_in
        if lam_in:
            # 走向滞后：车走的方向 = 车头 + 滞后角（只平移，不进喷头杠杆项）。推算按用上的 g × 模型滞后角走；另记模型原样
            # （g = 1）带来的横移 lam_total、推算里用上的 used_total，在线学强度用（_lag_learn）
            m = 0.5 * (h + hp)
            used = distance * (math.sin(m + self.track_lag) - math.sin(m))
            f['imu'] += used
            f['lam_total'] += distance * (math.sin(m + lam_in) - math.sin(m))
            f['used_total'] += used
        self._rel = rel
        self._travel += abs(distance)
        f['phi_total'] += phi * abs(distance)
        u, base = self._travel, f['e0'] + f['imu']
        x, cell = f['x'], f['cell']
        c_now, b_now = self._fit_now(u)
        self.innovation = measured - (base + c_now)
        self.rtk_accepted = self._fit_jump_check(measured - base, u, dt, rtk_ok)
        if self.rtk_accepted:
            self._note_step(u, measured - base, b_now)
            if cell[2] == 0:
                cell[3] = u
            cell[0] += u
            cell[1] += measured - base
            cell[2] += 1
            cell[4] += f['phi_total']
            cell[5] += f['lam_total']
            cell[6] += f['used_total']
            if u - cell[3] >= cfg.fit_bin_m:
                hu, z, ph = cell[0] / cell[2], cell[1] / cell[2], cell[4] / cell[2]
                if f['anchor'] and self._fit_start_wrong(hu, z, ph):
                    self._fit_anchor(hu, z, ph)
                else:
                    f['anchor'] = False
                    self._persist_check(hu, z, ph)
                    self._fit_step(hu, z, ph)
                if self._lag_est is not None and not self.poor_sky:
                    # 卫星横偏 − 不含滞后的 IMU 推算 = 修正量 + 角度 × 路程 + g × 模型滞后横移
                    self._lag_learn(hu, z + cell[6] / cell[2], cell[5] / cell[2])
                cell[:] = self._empty_cell()
                self.fit_points += 1
                c_now, b_now = self._fit_now(u)
        else:
            cell[:] = self._empty_cell()
            self._persist = None     # 没有可信观测的里程不能算成“持续偏差”
            self._step_hist.clear()  # 跳动只和连续可信的观测比
        lim = math.sin(cfg.max_heading_fix_deg * DEG)
        x[1] = max(-lim, min(lim, x[1]))
        b_now = max(-lim, min(lim, b_now))
        step = abs(distance)
        km = cfg.crab_max
        self.crab = max(-km, min(km, x[3])) * phi
        # 用到车头上的角度（β 和补的侧滑）带来的横移照常补（IMU 推算不含）；只有额外的纠正按 fit_rate_m 限速
        f['c'] += (f['b'] + self.crab) * step
        f['c'] += max(-cfg.fit_rate_m * step, min(cfg.fit_rate_m * step, c_now - f['c']))
        if self._lag_est is not None and not self.poor_sky:
            self._lag_gain_step(step)
        enough = self.fit_points * cfg.fit_bin_m >= cfg.fit_start_points_m - 1e-9
        start = u < cfg.fit_start_m and enough
        if self.poor_sky and enough:
            # 楼下模式出口：拟合出的角度和正在用的差太多（开头的角度错了），退回平常按 fit_*_beta_rate 跟
            sb = math.sqrt(max(0.0, f['P'][1][1]))
            if abs(b_now - f['b']) > max(math.sin(cfg.poor_sky_exit_deg * DEG), cfg.poor_sky_exit_sigma * sb):
                self._leave_poor_sky('angle')
        rate = cfg.fit_start_beta_rate_deg if start else cfg.fit_beta_rate_deg
        if self.poor_sky and not start and u >= cfg.fit_start_m:
            rate = cfg.poor_sky_beta_rate_deg
        if self._runup and enough and self.runup_fit:
            rate = max(rate, cfg.fit_runup_beta_rate_deg)   # 助跑里不喷，角度按卫星轨迹尽快用上
        db = rate * DEG * step
        f['b'] += max(-db, min(db, b_now - f['b']))
        self.beta = math.asin(max(-lim, min(lim, f['b'])))
        self.fit_e = base + f['c']
        self.e = self._follow_position(measured, rel, distance, nozzle)
        if self.poor_sky and self.rtk_accepted and not self.fast:
            # 楼下模式出口：可信卫星说喷头同一边偏超过门槛走满 poor_sky_exit_m（车真偏了，要往回拉）。门槛：两根天线原始解
            # poor_sky_exit_raw_e_m（两根对得上才给，楼下两根各偏几厘米的不进来），融合位置 poor_sky_exit_e_m
            limit = cfg.poor_sky_exit_raw_e_m if getattr(self, 'raw_measured', False) else cfg.poor_sky_exit_e_m
            side = 0 if abs(measured) <= limit else (1 if measured > 0 else -1)
            far = self._poor_far[1] + step if side and side == self._poor_far[0] else (step if side else 0.0)
            self._poor_far = (side, far)
            if side and far >= cfg.poor_sky_exit_m - 1e-9:
                self._leave_poor_sky('offset')
        return self.e

    def _follow_position(self, measured, rel, distance, nozzle):
        """可信的持续同侧偏差单独跟随位置；航向参数保留原来的慢拟合和跳点判断。

        确认必须连续且有实际轮程，助跑不累计；丢定位后保留已确认的位置，只按惯性预测。
        β/侧滑是模型修正，不是车头真的转动，不能进入喷头转动杠杆项。
        """
        cfg, step = self.cfg, abs(distance)
        sign = 1 if measured > 0.0 else -1
        min_e = max(cfg.position_follow_min_e_m, cfg.poor_sky_follow_e_m) if self.poor_sky else cfg.position_follow_min_e_m
        qualified = self.rtk_accepted and not self.fast and abs(measured) > min_e
        if qualified:
            if sign != self._position_sign:
                self._position_confirmed_m = 0.0
            if self._position_confirmed_m == 0.0:
                self._position_start_u = self._travel
            self._position_sign = sign
            self._position_confirmed_m += step
        else:
            self._position_sign = 0
            self._position_confirmed_m = 0.0
        self._position_correction = 0.0
        heading = self.beta + self.crab + self.track_lag
        if self._position_e is None:
            if self._position_confirmed_m >= self._confirm_m(self._position_start_u, cfg.position_follow_confirm_m):
                self._position_e = self.fit_e
                self._position_rel = rel
                self._position_heading = heading
            return self.fit_e
        previous = self._position_rel
        # 两拍间实际转动用 IMU 相对角；参考角修正只参与平移方向。
        nx, ny = nozzle
        h = 0.5 * (rel + previous + heading + self._position_heading)
        self._position_e += (distance * math.sin(h)
                             + nx * (math.sin(rel + self.beta) - math.sin(previous + self.beta))
                             + ny * (math.cos(rel + self.beta) - math.cos(previous + self.beta)))
        self._position_rel, self._position_heading = rel, heading
        if self.rtk_accepted:
            tau = cfg.position_follow_tau_m if qualified else cfg.position_follow_near_tau_m
            gap = measured - self._position_e
            correction = (1.0 - math.exp(-step / tau)) * gap
            limit = cfg.fit_rate_m * step
            if qualified and self.rtk_verified and abs(gap) > cfg.fast_follow_e_m:
                # 偏得多（卫星可用、同一边已确认、载波相位核对过 RTK 没跳）：快追，不等每米 1.9 cm（user_rules.FAST_FOLLOW_*）。
                # 没核对过（不确定 / 没有完好性）照旧 fit_rate_m：σ、卫星数看不出的坏卫星不能一下把车拽走
                limit = max(limit, cfg.fast_follow_rate_m * step)
            self._position_correction = max(-limit, min(limit, correction))
            self._position_e += self._position_correction
        return self._position_e

    def _fit_start_wrong(self, hu, z, ph=None):
        """拟合起点那拍不可信时，第一个可信点（路程 hu、值 z、∫横滚 ph）和预测差多少个标准差，超过 fit_anchor_sigma 为 True。"""
        cfg, f = self.cfg, self._fit
        x, P = f['x'], f['P']
        d = max(0.0, hu - f['u'])
        F0 = (1.0, d, d * d / 2, (f['Phi'] if ph is None else ph) - f['Phi'])
        var = sum(F0[i] * P[i][j] * F0[j] for i in range(4) for j in range(4))
        var += cfg.fit_walk_c_m ** 2 * d + cfg.fit_noise_m ** 2
        r = z - sum(F0[i] * x[i] for i in range(4))
        return r * r > cfg.fit_anchor_sigma ** 2 * var

    def _fit_anchor(self, hu, z, ph=None):
        """rtk_fit：拟合起点那拍卫星不可信，这是第一个可信点：修正量就取这一点、按 fit_prior_m 信（同正常起点）；
        角度、漂移速度、侧滑的估计和不确定度照旧推到这一点，不拿起点的错去改角度。"""
        cfg, f = self.cfg, self._fit
        x, P = f['x'], f['P']
        d = max(0.0, hu - f['u'])
        wb, wr = self._walk_b() ** 2 * d, (cfg.fit_walk_r_deg * DEG) ** 2 * d
        wk = (cfg.crab_walk ** 2 * d) if cfg.crab_enabled else 0.0
        pbb = P[1][1] + 2.0 * d * P[1][2] + d * d * P[2][2] + wb
        pbr = P[1][2] + d * P[2][2]
        prr = P[2][2] + wr
        pkk = P[3][3] + wk
        x[:] = [z, x[1] + x[2] * d, x[2], x[3]]
        f['P'] = [[cfg.fit_prior_m ** 2, 0.0, 0.0, 0.0], [0.0, pbb, pbr, 0.0], [0.0, pbr, prr, 0.0], [0.0, 0.0, 0.0, pkk]]
        f['u'], f['anchor'] = hu, False
        if ph is not None:
            f['Phi'] = ph

    def _note_step(self, u, z, b):
        """跳动过滤（见 ImuFirstConfig.jump_filter_*）：这拍可信观测 z（卫星横偏 − IMU 推算，路程 u）和 jump_filter_window_m
        以前那拍比，扣掉已拟合的角度 b，差超过 jump_filter_step_m 就记下这里跳了一下。"""
        cfg, h = self.cfg, self._step_hist
        while len(h) >= 2 and h[1][0] <= u - cfg.jump_filter_window_m:
            h.popleft()
        if h and abs(z - h[0][1] - b * (u - h[0][0])) > cfg.jump_filter_step_m:
            if self._step_u is None or u - self._step_u > cfg.jump_filter_window_m:
                self.small_jumps += 1                    # 同一下跳动连着几拍超门槛只算一次
            self._step_u = u
        h.append((u, z))

    def _confirm_m(self, start_u, normal_m):
        """从路程 start_u 开始的同一边偏差要走多远才认：跳动处前后 persist_m 内开始的按 persist_after_jump_m，否则 normal_m。"""
        if self._step_u is not None and self._step_u >= start_u - self.cfg.persist_m:
            return max(normal_m, self.cfg.persist_after_jump_m)
        return normal_m

    def _persist_check(self, hu, z, ph=None):
        """rtk_fit：这一点（路程 hu，卫星横偏 − IMU 推算 z）和拟合差多少。最近 persist_m 的点都在同一边差超过
        persist_e_m 的一半、平均超过 persist_e_m，放开位置修正量（差²）的不确定度。
        横向位置台阶不证明航向有误，不同时放大角度不确定度；角度由后续连续观测的斜率学习。
        这一点起拟合跟上（见 ImuFirstConfig.persist_m）。10-07 回放：残差在 1.0–1.5 cm 之间晃，逐点都要超 1 cm 会被
        0.99 断开，所以按平均。"""
        cfg, pe = self.cfg, self._persist_e_m()
        r = z - self._fit_now(hu, ph)[0]
        p = self._persist
        if abs(r) <= 0.5 * pe or p and (r > 0) != (p[-1][1] > 0):
            p = self._persist = None
        if abs(r) <= 0.5 * pe:
            return
        if p is None:
            p = self._persist = deque()
            self._persist_start = hu
        p.append((hu, r))
        need = self._confirm_m(self._persist_start, cfg.persist_m)
        while len(p) > 1 and hu - p[1][0] >= need - 1e-9:
            p.popleft()                                  # 只留最近 need 的点
        mean = sum(v for _, v in p) / len(p)
        if hu - p[0][0] >= need - 1e-9 and abs(mean) > pe:
            P = self._fit['P']
            P[0][0] += mean * mean
            if self._lag_est is not None:
                self._lag_est['P'][0][0] += mean * mean
            self.persists += 1
            self._persist = None

    @staticmethod
    def _empty_cell():
        """拟合攒点的一格：[Σ路程, Σ(卫星横偏 − 推算), 个数, 起点, Σ∫横滚, Σ模型滞后横移, Σ推算里用上的滞后横移]。"""
        return [0.0, 0.0, 0, 0.0, 0.0, 0.0, 0.0]

    def _lag_learn(self, hu, z, lam):
        """在线学滞后强度（ImuFirstConfig.track_lag_learn）：小卡尔曼 [修正量 a, 角度 b, 强度 g] 从上一点推到路程 hu
        （a += b·Δ + g·Δ模型滞后横移，a、b 按拟合同样的距离随机游走，g 一条线里不变），再用这一点 z（卫星横偏 −
        不含滞后的 IMU 推算，lam 这时的模型滞后横移）更新。只学不用：用不用、怎么用见 _lag_gain_step。"""
        cfg, est = self.cfg, self._lag_est
        x, P = est['x'], est['P']
        d = max(0.0, hu - est['u'])
        F = [[1.0, d, lam - est['L']], [0.0, 1.0, 0.0], [0.0, 0.0, 1.0]]
        q = [cfg.fit_walk_c_m ** 2 * d, self._walk_b() ** 2 * d, 0.0]
        x[:] = [sum(F[i][k] * x[k] for k in range(3)) for i in range(3)]
        FP = [[sum(F[i][k] * P[k][j] for k in range(3)) for j in range(3)] for i in range(3)]
        P = [[sum(FP[i][k] * F[j][k] for k in range(3)) + (q[i] if i == j else 0.0) for j in range(3)] for i in range(3)]
        s = P[0][0] + cfg.fit_noise_m ** 2
        k = [P[i][0] / s for i in range(3)]
        r = z - x[0]
        x[:] = [x[i] + k[i] * r for i in range(3)]
        x[2] = max(cfg.track_lag_gain_min, min(cfg.track_lag_gain_max, x[2]))
        est['P'] = [[P[i][j] - k[i] * P[0][j] for j in range(3)] for i in range(3)]
        est['u'], est['L'] = hu, lam
        self._lag_remember()

    def _lag_gain_step(self, step):
        """学到的 g 标准差到 track_lag_gain_use_sigma 以内才用，用上的 g 每走 1 m 最多挪 track_lag_gain_rate_m。"""
        cfg, est = self.cfg, self._lag_est
        if math.sqrt(max(0.0, est['P'][2][2])) > cfg.track_lag_gain_use_sigma:
            return
        dg = cfg.track_lag_gain_rate_m * step
        before = self.track_lag_gain
        self.track_lag_gain += max(-dg, min(dg, est['x'][2] - self.track_lag_gain))
        if self.track_lag_gain != before:
            self._lag_remember()

    def _lag_carried(self):
        """跨线记忆里这条方向轴的 (g, 方差, 用上的 g)，没有为 None。"""
        if self.lag_memory is None or self.line_axis is None:
            return None
        return self.lag_memory.lookup(self.line_axis, self.cfg.track_lag_carry_match_deg * DEG)

    def _lag_remember(self):
        if self.lag_memory is None or self.line_axis is None or self._lag_est is None:
            return
        est = self._lag_est
        self.lag_memory.store(self.line_axis, self.cfg.track_lag_carry_match_deg * DEG, est['x'][2], est['P'][2][2],
                              self.track_lag_gain)

    def _fit_now(self, u, ph=None):
        """卡尔曼状态（上一点）推到路程 u（这时 ∫横滚 ph，空 = 现在的）：(修正量 c, 角度 b)，含角度变化速度 r、侧滑 k。"""
        f = self._fit
        x, d = f['x'], u - f['u']
        dphi = (f['phi_total'] if ph is None else ph) - f['Phi']
        return x[0] + x[1] * d + x[2] * d * d / 2 + x[3] * dphi, x[1] + x[2] * d

    def _fit_step(self, hu, z, ph=None):
        """卡尔曼：状态 [c, b, r, k] 从上一点预测到路程 hu（c += b·Δ + r·Δ²/2 + k·Δ∫横滚，b += r·Δ，都按距离随机游走），
        再用这一点 z（卫星横偏 − IMU 推算）更新。"""
        cfg, f = self.cfg, self._fit
        x, P = f['x'], f['P']
        d = max(0.0, hu - f['u'])
        dphi = (f['Phi'] if ph is None else ph) - f['Phi']
        F = [[1.0, d, d * d / 2, dphi], [0.0, 1.0, d, 0.0], [0.0, 0.0, 1.0, 0.0], [0.0, 0.0, 0.0, 1.0]]
        q = [cfg.fit_walk_c_m ** 2 * d, self._walk_b() ** 2 * d, (cfg.fit_walk_r_deg * DEG) ** 2 * d,
             cfg.crab_walk ** 2 * d if cfg.crab_enabled else 0.0]
        n = 4
        x[:] = [sum(F[i][k] * x[k] for k in range(n)) for i in range(n)]
        FP = [[sum(F[i][k] * P[k][j] for k in range(n)) for j in range(n)] for i in range(n)]
        P = [[sum(FP[i][k] * F[j][k] for k in range(n)) + (q[i] if i == j else 0.0) for j in range(n)] for i in range(n)]
        s = P[0][0] + cfg.fit_noise_m ** 2
        k = [P[i][0] / s for i in range(n)]
        r = z - x[0]
        x[:] = [x[i] + k[i] * r for i in range(n)]
        rl = cfg.fit_max_rate_deg * DEG
        x[2] = max(-rl, min(rl, x[2]))
        x[3] = max(-cfg.crab_max, min(cfg.crab_max, x[3]))
        f['P'] = [[P[i][j] - k[i] * P[0][j] for j in range(n)] for i in range(n)]
        f['u'] = hu
        f['Phi'] = f['Phi'] if ph is None else ph

    def status(self):
        deg = lambda a: None if a is None else round(math.degrees(a), 3)  # noqa: E731
        return dict(first_mode=self.mode, first_rtk_trim=self.cfg.rtk_trim, first_fast=self.fast, first_locked=self.locked,
                    first_source=self.source, first_offset_deg=deg(self.offset),
                    first_offset_n=self.offset_n, first_offset_rejected=self.offset_rejected,
                    first_e=self.e, first_beta_deg=deg(self.beta), first_innovation=self.innovation,
                    first_jumps=self.jumps, first_jumps_accepted=self.jumps_accepted, first_small_jumps=self.small_jumps, first_imu_only_s=round(self.imu_only_s, 2),
                    first_rtk_fit=self.cfg.rtk_fit,
                    first_fit_points=self.fit_points, first_persists=self.persists,
                    first_rtk_accepted=self.rtk_accepted,
                    first_position_follow=self._position_e is not None,
                    first_position_fit_e=self.fit_e,
                    first_position_confirmed_m=round(self._position_confirmed_m, 4),
                    first_position_correction_m=self._position_correction,
                    first_fit_sigma_deg=None if self._fit is None else round(math.degrees(math.sqrt(max(0.0, self._fit['P'][1][1]))), 4),
                    first_fit_lag=None if self._fit is None else round(self._fit_now(self._travel)[0] - self._fit['c'], 4),
                    first_fit_rate_deg_m=None if self._fit is None else round(math.degrees(self._fit['x'][2]), 5),
                    first_crab_k=None if self._fit is None else round(self._fit['x'][3], 4),
                    first_crab_deg=round(math.degrees(self.crab), 4),
                    first_track_lag_deg=round(math.degrees(self.track_lag), 4),
                    first_track_lag_gain=round(self.track_lag_gain, 3),
                    first_track_lag_gain_fit=None if self._lag_est is None else round(self._lag_est['x'][2], 3),
                    first_track_lag_gain_sigma=None if self._lag_est is None else round(
                        math.sqrt(max(0.0, self._lag_est['P'][2][2])), 3),
                    first_roll_deg=None if self.roll is None else round(math.degrees(self.roll), 3),
                    first_poor_sky=self.poor_sky, first_poor_sky_exit=self.poor_sky_exit)


class TrackLagMemory:
    """跨线带着的滞后强度（user_rules.TRACK_LAG_CARRY_*）：按直线方向轴（模 180°）记 (g, 方差, 用上的 g)。纯数据，
    任务层建、按作业 / 开机清（line_mission），跟踪器每拍交给直线 guide。"""

    def __init__(self):
        self.entries = []            # [方向轴 rad（0…π）, g, 方差, 用上的 g]

    def clear(self):
        self.entries = []

    @staticmethod
    def _axis(yaw):
        return yaw % math.pi

    def _nearest(self, yaw, match):
        a = self._axis(yaw)
        best, gap = None, None
        for e in self.entries:
            d = abs(a - e[0])
            d = min(d, math.pi - d)
            if d <= match and (gap is None or d < gap):
                best, gap = e, d
        return best

    def lookup(self, yaw, match):
        e = self._nearest(yaw, match)
        return None if e is None else (e[1], e[2], e[3])

    def store(self, yaw, match, g, var, used):
        e = self._nearest(yaw, match)
        if e is None:
            self.entries.append([self._axis(yaw), g, var, used])
        else:
            e[1:] = [g, var, used]

    def status(self):
        return [dict(axis_deg=round(math.degrees(e[0]), 1), gain=round(e[1], 3), sigma=round(math.sqrt(max(0.0, e[2])), 3),
                     used=round(e[3], 3)) for e in self.entries]


class TrackLag:
    """走向滞后模型（ImuFirstConfig.track_lag_*，user_rules.TRACK_LAG_*）：模型走向按里程 track_lag_m 一阶跟上 IMU 车头，
    |走向 − 车头| ≤ track_lag_max_deg；原地转、倒车不放松（只有往前走才跟上）。纯计算，跟踪器每拍给 IMU 航向角和车速。
    lag = 模型走向 − IMU 车头，rad；track_lag_m = 0 时一直 0。倒车段（车头、走向都 +π）滞后角同号，直接用。"""

    def __init__(self):
        self.reset()

    def reset(self):
        self._track = None
        self.lag = 0.0

    def step(self, cfg, yaw, speed, dt):
        if cfg.track_lag_m <= 0.0:
            self.reset()
            return 0.0
        if yaw is None or not math.isfinite(yaw):
            return self.lag
        if self._track is None:
            self._track = yaw
        else:
            if speed > 0.02 and dt > 0.0:
                a = min(1.0, speed * dt / cfg.track_lag_m)
                self._track = wrap(self._track + a * wrap(yaw - self._track))
            lim = cfg.track_lag_max_deg * DEG
            self._track = wrap(yaw + max(-lim, min(lim, wrap(self._track - yaw))))
        self.lag = wrap(self._track - yaw)
        return self.lag


def paint_weight(cfg, along_m):
    """开喷处后 along_m 米时线头段之后那组参数（往回拉、死区、草地模式）的权重：head_m 内 0，再 head_blend_m 内线性到 1。"""
    if cfg.head_blend_m > 0:
        return max(0.0, min(1.0, (along_m - cfg.head_m) / cfg.head_blend_m))
    return 1.0 if along_m >= cfg.head_m else 0.0


def paint_pull(cfg, along_m, scale=1.0):
    """画线时往回拉的 (k_e, 车头最多偏几度)：开喷处后 along_m 米。head_m 内按 head_k_e / head_max_bias_deg，
    再 head_blend_m 内线性过渡到 k_e / max_bias_deg（ImuFirstConfig）。scale 只乘线头段之后那部分（楼下模式
    poor_sky_pull_scale），线头段照旧。"""
    w = paint_weight(cfg, along_m)
    return ((1.0 - w) * cfg.head_k_e + w * cfg.k_e * scale,
            (1.0 - w) * cfg.head_max_bias_deg + w * cfg.max_bias_deg * scale)


def paint_deadband(cfg, along_m):
    """画线时往回拉的死区，m：线头段（和不在喷时 along_m = 0）按 deadband_m，之后同 paint_pull 过渡到 paint_deadband_m。"""
    w = paint_weight(cfg, along_m)
    return (1.0 - w) * cfg.deadband_m + w * cfg.paint_deadband_m


class GroundLoad:
    """草地识别（ImuFirstConfig.grass_*，2026-11-21 用户）：按走过的路（喷线中、车速够才记）记两轮电机电流（|A| 平均），取最近 grass_window_m
    的中位数，≥ grass_on_a 算草地，≤ grass_off_a 回平地（中间保持）。窗口没走满不算草地；读数断了清空。纯计算。"""

    def __init__(self, cfg):
        self.cfg = cfg
        self.reset()

    def reset(self):
        self.grass = False
        self.median = None               # 最近 grass_window_m 电流中位数，A；窗口没走满为空
        self._dist = 0.0
        self._samples = deque()          # (走过的路 m, 电流 A)

    def update(self, step_m, current_a):
        """这一拍走了 step_m（只在车速够时给，停车、原地转给 0 不记）、两轮电流 |A| 平均（读数断了为 None：清空、
        回平地）。返回是不是草地。"""
        cfg = self.cfg
        if current_a is None or not math.isfinite(current_a):
            self.reset()
            return False
        if not step_m > 0.0:
            return self.grass
        self._dist += step_m
        self._samples.append((self._dist, abs(current_a)))
        while len(self._samples) > 1 and self._dist - self._samples[1][0] >= cfg.grass_window_m:
            self._samples.popleft()
        if self._dist - self._samples[0][0] < 0.95 * cfg.grass_window_m:
            self.median = None                           # 窗口还没走满
            return self.grass
        values = sorted(v for _, v in self._samples)
        n = len(values)
        self.median = values[n // 2] if n % 2 else 0.5 * (values[n // 2 - 1] + values[n // 2])
        if self.grass and self.median <= cfg.grass_off_a:
            self.grass = False
        elif not self.grass and self.median >= cfg.grass_on_a:
            self.grass = True
        return self.grass


class PullBoost:
    """画线时往回拉加强（ImuFirstConfig.boost_*，2026-10-11 用户）：卫星可信、喷头横偏同一边持续超过 boost_e_m 走满
    boost_persist_m 就打开，回到 boost_release_e_m 以内或卫星不可信就关。每条直线 reset。"""

    def __init__(self, cfg):
        self.cfg = cfg
        self.reset()

    def reset(self):
        self.on, self.sign, self.dist = False, 0, 0.0

    def update(self, e, rtk_good, step):
        cfg = self.cfg
        if e is None or not math.isfinite(e) or not rtk_good:
            self.reset()
            return False
        if abs(e) <= cfg.boost_release_e_m:
            self.reset()
        elif abs(e) > cfg.boost_e_m:
            sign = 1 if e > 0 else -1
            if sign != self.sign:
                self.on, self.sign, self.dist = False, sign, 0.0
            self.dist += max(0.0, step)
            if self.dist >= cfg.boost_persist_m - 1e-9:
                self.on = True
        return self.on

    def limit(self, pull):
        """paint_pull 给的 (k_e, 最多偏几度)：打开时上限放到 boost_max_bias_deg（线头段本来更大的照旧）。"""
        return (pull[0], max(pull[1], self.cfg.boost_max_bias_deg)) if self.on else pull


def runup_weight(cfg, along_m):
    """线头前保持助跑控制，线头后按距离连续退出；两端斜率为零。"""
    u=max(0.,min(1.,along_m/cfg.runup_blend_m))
    return 1.-u*u*(3.-2.*u)


def imu_first_target(cfg, guide, target, line_yaw, dt, align_rate_deg_s, align_deg, aligned, pull=None, entry_weight=0.,
                     deadband=None):
    """目标车头（IMU 系）：线方向 − 偏移 − β + 横偏往回拉（推算横偏 deadband 内不拉，None 用 cfg.deadband_m；画线时见
    paint_deadband）。还没对准过、或在对准阶段（guide.fast）按 align_rate_deg_s 转，上线以后每秒最多改 cfg.rate_deg_s。
    pull：(k_e, 车头最多偏几度)，None 用 cfg.k_e / cfg.max_bias_deg（画线时见 paint_pull）。entry_weight 是助跑控制权重 0..1。
    返回 (目标, 往回拉的偏置, 在对准, 对准过)。"""
    k_e, max_bias_deg = (cfg.k_e, cfg.max_bias_deg) if pull is None else pull
    k_e += entry_weight*(cfg.runup_k_e-k_e)
    max_bias_deg += entry_weight*(cfg.runup_max_bias_deg-max_bias_deg)
    e = guide.e
    excess = max(0.0, abs(e) - (cfg.deadband_m if deadband is None else deadband))
    lim = max_bias_deg * DEG
    bias = max(-lim, min(lim, -math.atan(k_e * math.copysign(excess, e))))
    desired = wrap(line_yaw - guide.offset - guide.beta - getattr(guide, 'crab', 0.0) + bias)
    lead = getattr(cfg, 'track_lag_lead', 0.0) if getattr(cfg, 'track_lag_m', 0.0) > 0.0 else 0.0
    if lead > 0.0:
        # 滞后角顶到上限时模型走向跟着车头一起转，超前就成了多出来的车头增益（11-28 实车助跑摆 3.7–3.9°）：
        # |滞后角| 从上限的 50% 到 100% 超前线性退到 0
        # 在线学强度时用上的滞后角是 g × 模型角，上限跟着乘 g（g = 1 和原来一样；g = 0 没有滞后，超前照旧不退）
        lag_max = cfg.track_lag_max_deg * DEG * getattr(guide, 'track_lag_gain', 1.0)
        if lag_max > 1e-12:
            lead *= max(0.0, min(1.0, (lag_max - abs(getattr(guide, 'track_lag', 0.0))) / (0.5 * lag_max)))
    if lead > 0.0 and getattr(guide, '_rel', None) is not None:
        # 走向超前（ImuFirstConfig.track_lag_*）：模型走向（相对线）= 车头 + β + 侧滑 + 滞后角，往想要的走向 bias 再多转
        # lead 倍差。滞后角跟着车头一起变，模型走向本身只随里程动，所以不是对此刻车头的正反馈
        track = guide._rel + guide.beta + getattr(guide, 'crab', 0.0) + getattr(guide, 'track_lag', 0.0)
        lim = cfg.track_lag_lead_max_deg * DEG
        desired = wrap(desired + max(-lim, min(lim, lead * (bias - track))))
    rate = cfg.rate_deg_s if aligned and not guide.fast else align_rate_deg_s
    rate += entry_weight*(max(align_rate_deg_s,cfg.runup_rate_deg_s)-rate)
    gap = wrap(desired - target)
    if cfg.rtk_fit and dt > 0:
        # 到目标前先减速；目标本身突变时允许有界过渡，不瞬间翻转角速度。
        accel = (cfg.target_accel_deg_s2+entry_weight*(cfg.runup_target_accel_deg_s2-cfg.target_accel_deg_s2))*DEG
        braking = max(0.0, (math.sqrt((accel * dt) ** 2 + 8.0 * accel * abs(gap)) - accel * dt) / 2.0)
        want = math.copysign(min(rate * DEG, braking), gap) if gap else 0.0
        guide.target_rate += max(-accel * dt, min(accel * dt, want - guide.target_rate))
        target = wrap(target + guide.target_rate * dt)
    else:
        step = rate * DEG * max(0.0, dt)
        target = wrap(target + max(-step, min(step, gap)))
    left = abs(wrap(desired - target))
    aligned = aligned or left <= 1e-6
    return target, bias, not aligned and left > align_deg * DEG, aligned
