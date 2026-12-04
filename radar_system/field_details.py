"""实测球场的门柱保护缺口和接入路径检查。"""
import copy
import math
import heapq


def obstacles(job,cfg):
    from field_planner import number
    raw=job.get('survey_points',[])
    if not isinstance(raw,list) or len(raw)>128:raise ValueError('测量点过多或格式错误')
    result=[]
    # An enclosing disk covers the whole vehicle, nozzle and stationary turns.
    body_radius=max(math.hypot(max(cfg.body[:2]),cfg.body[2]),math.hypot(cfg.forward,cfg.right))
    for p in raw:
        if not isinstance(p,dict):raise ValueError('测量点格式无效')
        if p.get('type') not in ('FIELD_CORNER','CORNER_SOCKET','GOAL_POST_FIXED','REFERENCE','OBSTACLE'):raise ValueError('测量点类型无效')
        x=number(p.get('x'),'测量点 X',-1000,1000);y=number(p.get('y'),'测量点 Y',-1000,1000)
        radius=number(p.get('radius'),'障碍半径',.02,20)
        if p['type'] in ('GOAL_POST_FIXED','OBSTACLE'):
            result.append(dict(x=x,y=y,r=radius+body_radius+.2,name=str(p.get('name','障碍'))[:80],post=p['type']=='GOAL_POST_FIXED'))
    if len(result)>32:raise ValueError('一次规划最多支持 32 个门柱或障碍点')
    return result


def distance_segment(p,a,b):
    dx,dy=b[0]-a[0],b[1]-a[1];n=dx*dx+dy*dy
    t=max(0.,min(1.,((p[0]-a[0])*dx+(p[1]-a[1])*dy)/n)) if n else 0.
    return math.hypot(p[0]-a[0]-t*dx,p[1]-a[1]-t*dy)


def clear_segment(a,b,items):
    return all(distance_segment((p['x'],p['y']),a,b)>p['r']+.06 for p in items)


def sections_clear(sections,items):
    """后轴轨迹到障碍圆心的最短距离，按真实直线/圆弧计算。保护圆已含整车外廓。"""
    for sec in sections:
        for piece in sec.path.pieces:
            if not items:continue
            start=piece.pose(0);end=piece.pose(piece.length)
            if piece.straight:
                if not clear_segment(start,end,items):return False
                continue
            radius=1/piece.kappa
            cx=start[0]-radius*math.sin(start[2]);cy=start[1]+radius*math.cos(start[2])
            begin=math.atan2(start[1]-cy,start[0]-cx)
            for item in items:
                pt=(item['x'],item['y'])
                closest=min(math.dist(pt,start[:2]),math.dist(pt,end[:2]))
                angle=math.atan2(pt[1]-cy,pt[0]-cx)
                sweep=((angle-begin)*math.copysign(1,radius))%math.tau
                if sweep<=abs(piece.kappa)*piece.length+1e-9:
                    closest=min(closest,abs(math.hypot(pt[0]-cx,pt[1]-cy)-abs(radius)))
                if closest<=item['r']+.06:return False
    return True


class NoClearPath(ValueError):
    pass


def connector(start,goal,planes,cfg,items):
    from field_planner import transit,duration,path_score,speed_for,add_scores,pivot_violation
    from path_tracker import Path,Section
    import route_plan as rp
    direct = transit(start,goal,planes,cfg)
    if not items or sections_clear(direct[0],items) and all(clear_segment(p[:2],p[:2],items) for p,_ in direct[2]):return direct
    if any(math.dist(q[:2],(p['x'],p['y']))<=p['r'] for q in (start,goal) for p in items):
        raise NoClearPath('车辆或划线起点过于接近门柱/障碍，请移到安全位置或选择其他边')
    if cfg.turn == 'arc':
        from field_planner import dubins_paths, score_key
        def clear_arc(a,b):
            choices=[]
            for path in dubins_paths(a,b,cfg.turn_radius):
                sec=Section(1,Path(a,[(length,k) for _,length,k in path]))
                if sections_clear([sec],items):
                    choices.append(([sec],path_score(sec,planes,cfg,speed_for(sec,cfg)),[]))
            return min(choices,key=lambda item:score_key(item[1])) if choices else None
        arc=clear_arc(start,goal)
        if arc:return arc
    # Visibility graph outside conservative obstacle disks; all rotations are inside the same envelope.
    nodes=[start[:2],goal[:2]]
    for p in items:
        r=(p['r']+.15+(2*cfg.turn_radius if cfg.turn=='arc' else 0.))/math.cos(math.pi/8)
        nodes.extend((p['x']+r*math.cos(i*math.pi/4),p['y']+r*math.sin(i*math.pi/4)) for i in range(8))
    best={0:0.};parent={};queue=[(0.,0)];done=set()
    while queue:
        cost,i=heapq.heappop(queue)
        if i in done:continue
        done.add(i)
        if i==1:break
        for j,q in enumerate(nodes):
            if j in done or j==i or not clear_segment(nodes[i],q,items):continue
            value=cost+math.dist(nodes[i],q)
            if value<best.get(j,float('inf')):best[j]=value;parent[j]=i;heapq.heappush(queue,(value,j))
    if 1 not in done:raise NoClearPath('门柱/障碍之间没有足够的通道，请调整作业范围')
    route=[];i=1
    while i:route.append(nodes[i]);i=parent[i]
    route.reverse();pose=start;sections=[];pivots=[];score=(0.,0.,0.)
    if cfg.turn=='arc':
        for i,q in enumerate(route):
            if i==len(route)-1:
                target=goal
            else:
                nxt=route[i+1]
                target=(*q,math.atan2(nxt[1]-q[1],nxt[0]-q[0]))
            part=clear_arc(pose,target)
            if part is None:raise NoClearPath('所选圆弧转场无法绕开门柱或障碍，请调整车位或掉头方式')
            sections+=part[0];score=add_scores(score,part[1]);pose=target
        return sections,score,[]
    for q in route:
        d=math.dist(pose[:2],q)
        if d<1e-6:continue
        h=math.atan2(q[1]-pose[1],q[0]-pose[0]);delta=abs(rp.wrap(h-pose[2]))
        if delta>1e-6:
            peak=pivot_violation(pose,h,planes,cfg);t=duration(delta,cfg.yaw_rate,cfg.yaw_accel)+cfg.settle
            score=add_scores(score,(t*peak,peak,t));pivots.append((pose,h))
        sec=Section(1,Path((*pose[:2],h),[(d,0.)]));sections.append(sec)
        score=add_scores(score,path_score(sec,planes,cfg,speed_for(sec,cfg)));pose=(*q,h)
    delta=abs(rp.wrap(goal[2]-pose[2]))
    if delta>1e-6:
        peak=pivot_violation(pose,goal[2],planes,cfg);t=duration(delta,cfg.yaw_rate,cfg.yaw_accel)+cfg.settle
        score=add_scores(score,(t*peak,peak,t));pivots.append((pose,goal[2]))
    return sections,score,pivots


def guarded_strokes(strokes,items,cfg):
    """Split straight goal lines before post exclusion zones. Those short gaps are manual marks."""
    result=[];manual=[]
    for stroke in strokes:
        if stroke['kind']!='line':result.append(stroke);continue
        a,b=stroke['a'],stroke['b'];length=math.dist(a,b);ux,uy=(b[0]-a[0])/length,(b[1]-a[1])/length
        cuts=[]
        for p in items:
            if not p['post']:continue
            along=(p['x']-a[0])*ux+(p['y']-a[1])*uy
            across=abs((p['x']-a[0])*uy-(p['y']-a[1])*ux)
            radius=p['r']+math.hypot(cfg.forward,cfg.right)+.15
            if cfg.turn=='arc':
                # 门柱前沿须留得下向前圆弧驶离，外廓离柱心至少 r。
                radius+=math.sqrt(p['r']**2+2*p['r']*cfg.turn_radius)-p['r']
            if across<radius:
                reach=math.sqrt(radius*radius-across*across);lo=max(0.,along-reach);hi=min(length,along+reach)
                if hi>lo:cuts.append((lo,hi,p['name']))
        if not cuts:result.append(stroke);continue
        cuts.sort();cursor=0.;spans=[]
        for lo,hi,name in cuts:
            if lo-cursor>=.2:spans.append((cursor,lo))
            cursor=max(cursor,hi)
            manual.append(dict(id=stroke['id'],name=name,point=[a[0]+ux*(lo+hi)/2,a[1]+uy*(lo+hi)/2],reason='门柱保护缺口需人工补线'))
        if length-cursor>=.2:spans.append((cursor,length))
        if not spans:raise ValueError('门柱保护区覆盖了整条线，请取消选择该线并人工处理')
        for i,(lo,hi) in enumerate(spans):
            s=copy.deepcopy(stroke);s.update(id=stroke['id']+'~'+str(i),key=(stroke['id']+'~'+str(i),None),
                a=(a[0]+ux*lo,a[1]+uy*lo),b=(a[0]+ux*hi,a[1]+uy*hi),post_guard=True,
                dash_offset=stroke.get('dash_offset',0.)+lo,dash_total=stroke.get('dash_total',length))
            if 'paint_ranges' in stroke:
                s['paint_ranges']=[(max(a,lo)-lo,min(b,hi)-lo) for a,b in stroke['paint_ranges']
                                   if min(b,hi)-max(a,lo)>1e-8]
                if not s['paint_ranges']:continue
            result.append(s)
    return result,manual
