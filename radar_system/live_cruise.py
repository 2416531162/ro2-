"""运行中只改划线巡航目标，不重建路径或控制器。"""
import copy
import math
import time
from motion_speeds import DEFAULT_TRANSIT_SPEED, MAX_SECTION_SPEED, PAINT_ARC_SPEED_MPS
from path_tracker import SectionTracker, DIFF_REVERSE_MPS
import route_plan as rp


def back_speed(cruise):
    """普通路线不画线的倒车段速度：差速车倒车速度 DIFF_REVERSE_MPS（11-29 用户「倒车都改成1m」），不跟画线速度；
    SectionTracker 再按 reverse_mps 封顶。"""
    return max(cruise, DIFF_REVERSE_MPS)


def entry_speed(cruise):
    """普通路线接入（不喷）的速度：同场地转场 DEFAULT_TRANSIT_SPEED（2026-10-07 用户：「离点很远也要提速到 1.5」）；
    离正式路线 3 m 内由 SectionTracker 按画线速度收（PathConfig.approach_zone_m）。"""
    return max(cruise, DEFAULT_TRANSIT_SPEED)


def label_sections(sections, entry_m, cruise):
    """为普通路线保留接入边界；前进的接入段按 entry_speed，倒车段按 back_speed（SectionTracker 再按倒车速度封顶）。"""
    remaining=entry_m
    for sec in sections:
        mark=min(sec.path.length,max(0.,remaining))
        remaining-=sec.path.length
        if getattr(sec,'field_role',None) is not None:
            if getattr(sec,'cruise_mps',None) is None:
                sec.cruise_mps=(entry_speed(cruise) if sec.field_role=='transit' and sec.direction>0
                                else back_speed(cruise) if sec.field_role=='transit' else cruise)
            # 规划已按 paint_spans 标好的喷线段（route_plan._planned_sections）：线头前那截接入照样按接入速度。原来这里直接跳过，
            # 普通路线开始作业的接入一直按画线速度走（11-28 实车接入直线最快 0.50 m/s，19 m 走 42 s；用户「离起点比较远，
            # 应该提速到 1.5 赶路」——10-07 就定过，没生效）。离正式路线 approach_zone_m 内照旧由 SectionTracker 按画线速度收
            if (sec.field_role=='paint' and sec.direction>0 and getattr(sec,'entry_speed_mps',None) is None
                    and (getattr(sec,'paint_from_m',0.) or 0.)>0.):
                sec.entry_speed_mps=entry_speed(cruise)
            continue
        sec.field_role='transit' if mark>=sec.path.length-1e-8 else 'paint'
        sec.paint_from_m=mark
        if getattr(sec,'cruise_mps',None) is None:
            sec.cruise_mps=(entry_speed(cruise) if sec.field_role=='transit' and sec.direction>0
                            else back_speed(cruise) if sec.field_role=='transit' else cruise)
        if sec.field_role=='paint' and mark>0 and sec.direction>0:
            sec.entry_speed_mps=entry_speed(cruise)


def speed_for(sec,record,cruise,reverse_limit=DIFF_REVERSE_MPS,yaw_rate=None,lateral_accel=None):
    """场地刷线段与 field_planner.speed_for(paint=True) 同一公式：喷头按 cruise 走，再按转向角速度、弯道加速度封顶
    （角球弧 0.8 m/s 时规划 0.52，只换算不封顶会写成 1.16）。刷线部分只有一种曲率，助跑和绕圈不算；画圆/画弧线最终采用固定 0.5 m/s。"""
    role=getattr(sec,'field_role',None)
    if role=='transit':return None
    if role!='paint':raise ValueError('当前作业缺少速度分段信息，请重新开始作业')
    value=cruise
    if record.get('field_plan'):
        context=record.get('field_context') or {}
        f,l=context.get('forward'),context.get('right')
        if any(type(x) not in (int,float) or not math.isfinite(x) for x in (f,l)):
            raise ValueError('任务缺少喷头参数，不能在线调速')
        if any(type(x) not in (int,float) or not math.isfinite(x) or x<=0 for x in (yaw_rate,lateral_accel)):
            raise ValueError('缺少底盘弯道限速参数，不能在线调速')
        l=-l
        mark=min(sec.path.length,max(0.,getattr(sec,'paint_from_m',0.)))
        k=sec.path.kappa(mark+1e-6)
        value=cruise/max(1e-9,math.hypot(1-sec.direction*k*l,sec.direction*k*f))
        k=sec.path.kappa_ahead(mark,sec.path.length-mark)
        if k>1e-9:value=max(.02,min(value,yaw_rate/k,math.sqrt(lateral_accel/k)))
    mark=getattr(sec,'paint_from_m',0.)
    end=sec.path.length if sec.paint_to_m is None else sec.paint_to_m
    if sec.direction>0 and any(not p.straight and p.s0<end-1e-8 and p.s0+p.length>mark+1e-8 for p in sec.path.pieces):
        value=PAINT_ARC_SPEED_MPS
    value=min(MAX_SECTION_SPEED,value)
    return min(value,reverse_limit) if sec.direction<0 else value


def change(operations,cmd,now):
    m=operations.m;operations.check_identity(cmd)
    cruise=rp._number(cmd.get('cruise'),'划线巡航速度',.1,1.)
    if (m.task!='route' or m.phase!='RUNNING' or m.last_motion_mode!='NAVIGATION'
            or not isinstance(m.tracker,SectionTracker) or m.tracker.st.state!='RUNNING'
            or not operations.record or operations.record.get('state')!='RUNNING'):
        raise ValueError('只可在正在执行的作业中切换速度')
    if m.pose is None or not m.pose.usable_for_control:
        raise ValueError('定位不可用，不能切换巡航速度')
    if operations.record.get('field_plan') and not operations.field_source_usable(operations.record):
        raise ValueError('场地参数已改变，不能在线调速')
    # 先校验并保存目标；磁盘错误时控制器和旧目标完全不动。
    old=operations.record;updated=copy.deepcopy(old)
    sections=operations.decode(updated)
    # 与开始作业、续画（route_operations.prepare）的规划参数同源
    limits=dict(reverse_limit=m.section_options().get('reverse_mps',.3),
                yaw_rate=m.geo.pivot_rate_rad_s,lateral_accel=m.path_cfg.lat_accel_mps2)
    for raw,sec in zip(updated['plan'],sections):
        value=speed_for(sec,updated,cruise,**limits)
        if value is not None:raw['speed']=value
    changes=[(sec,tr,speed_for(sec,updated,cruise,**limits)) for sec,tr in zip(m.tracker.sections,m.tracker.trackers)]
    updated.update(cruise=cruise,updated_at=time.time())
    if updated.get('field_plan'):updated['field_profile']=operations.field_profile(updated)
    operations.record=updated
    try:operations.save()
    except (ValueError,OSError):
        operations.record=old
        raise
    for sec,tr,value in changes:
        if value is not None:
            sec.cruise_mps=value
            tr.set_cruise(value)
    m.cruise=cruise
    operations.preview=None
    return '划线巡航目标已设为 %.2f m/s，正在平滑变速（喷线中也立即开始）' % cruise
