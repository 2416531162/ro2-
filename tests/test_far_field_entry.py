"""足球场实测门柱，选中一边后从场外接入；预览和开始共用原来的令牌。"""
from dataclasses import replace
import json
from pathlib import Path
from types import SimpleNamespace
import tempfile
import unittest
import sys

ROOT = Path(__file__).resolve().parents[1]
sys.path[:0] = [str(ROOT/'radar_system'), str(ROOT)]
from field_details import obstacles, sections_clear
from field_plan_service import FieldPlanService
from field_planner import Settings, check_field_entry, polygon
from line_mission import LineMission, IdleTracker
from path_tracker import differential_config, PathConfig
from test_offline_reentry import Car, GEO, NOZZLE


class FarFieldEntry(unittest.TestCase):
    def setUp(self):
        self.tmp = tempfile.TemporaryDirectory()
        self.addCleanup(self.tmp.cleanup)
        self.car = Car(-150.,34.,0.)
        self.m = LineMission(self.car, SimpleNamespace(), IdleTracker(GEO),
                             route_path=str(Path(self.tmp.name)/'route.json'),
                             path_config=replace(differential_config(PathConfig()),straight_imu_enabled=False),
                             nozzle_x=NOZZLE)
        self.m.last_motion_mode = 'IDLE'
        self.job = json.loads((ROOT/'tests/fixtures/football_continuous.json').read_text())
        self.job['survey_points'] = [dict(id=str(i),name='门柱',type='GOAL_POST_FIXED',x=.06,y=y,radius=.15)
                                     for i,y in enumerate((30.34,37.66))]
        outline=self.job['elements'][0]['points']
        ok,why=self.m.command(dict(cmd='route_set',route=dict(kind='path',points=outline,
                             closed=True,cruise=.5,turn='pivot',turn_radius=1.5)),0.)
        self.assertTrue(ok,why)
        self.cache = FieldPlanService()

    def preview(self,edge,turn='arc'):
        self.job['selected_strokes'] = [dict(element_id='boundary',edge_index=edge)]
        line = dict(phase='IDLE',motion_mode='IDLE',pose=dict(x=self.car.x,y=self.car.y,yaw_deg=0.,speed=0.,usable=True),
                    route_limits=dict(body=list(self.m.body),min_radius=self.m.min_route_radius),
                    origin=self.m._origin(),route=dict(rev=self.m.route_rev),_rx_monotonic=0.)
        request = dict(job=self.job, origin=line['origin'], nozzle=[NOZZLE[0],-NOZZLE[1]],turn=turn,turn_radius=1.5)
        report = self.cache.prepare(request,line,0.)
        self.assertEqual(report['selection_mode'],'selected')
        self.assertEqual({item['selection']['edge_index'] for item in report['order']},{edge})
        self.assertTrue(all(item['selection']['element_id']=='boundary' for item in report['order']))
        self.assertEqual(report['field_details_version'],1)
        self.assertFalse(report['inside'])
        return self.cache.get(report['token'],.1)

    def test_limit_uses_nearest_boundary_segment_including_corners(self):
        outline,planes=polygon([[0,0],[500,0],[500,400],[0,400]])
        for car,want in [((250.,200.),0.),((0.,0.),0.),((-149.99,40.),149.99),
                         ((-150.,40.),150.),((-90.,-120.),150.)]:
            self.assertAlmostEqual(check_field_entry(car,outline,planes),want)
        for car in [(-150.01,40.),(-90.01,-120.)]:
            with self.assertRaisesRegex(ValueError,'最近边界超过 150 米'):
                check_field_entry(car,outline,planes)
        self.car.x=-150.01
        with self.assertRaisesRegex(ValueError,'最近边界超过 150 米'):self.preview(0)

    def test_confirm_rechecks_limit_even_within_start_pose_tolerance(self):
        value=self.preview(1)
        self.car.x-=.01
        ok,why=self.m.command(dict(cmd='route_field_start',field_plan=value,allow_outside=True),.1)
        self.assertFalse(ok)
        self.assertIn('最近边界超过 150 米',why)
        self.assertEqual(self.m.phase,'IDLE')

    def test_long_approach_to_selected_opposite_edge(self):
        value = self.preview(1)
        # 车辆距外框 150 m，离对面球门线约 255 m。
        self.assertTrue(all(abs(x-104.94)<1e-5 for path in value['target'] for x,y in path))
        self.assertAlmostEqual(value['field_boundary_distance_m'],150.)
        self.assertEqual(value['field_entry_limit_m'],150.)
        self.assertGreater(value['approach_m'], 250.)
        self.assertEqual(value['approach'][0][0],[-150.,34.])
        self.assertAlmostEqual(value['approach'][-1][-1][0],104.94,delta=1.)
        cmd = dict(cmd='route_field_start',field_plan=value)
        ok,why=self.m.command(cmd,.1)
        self.assertFalse(ok,why)
        ok,why=self.m.command(dict(cmd,allow_outside=True),.1)
        self.assertTrue(ok,why)
        sections=self.m.tracker.sections
        self.assertGreater(sum(s.path.length if s.field_role=='transit' else s.paint_from_m for s in sections),250.)
        self.assertTrue(sections_clear(sections,obstacles(self.job,Settings(NOZZLE[0],-NOZZLE[1],self.m.body,self.m.min_route_radius+.001))))
        active_samples=0
        for i in range(30000):
            now=.1+i*.02
            v,w,_=self.m.tick(now,'NAVIGATION')
            if self.m.operations.paint_status()['painting']:
                active_samples+=1
                self.assertLess(abs(self.car.x-104.94),1.0)
            self.car.step(v,w)
            if self.m.phase=='IDLE':break
        self.assertGreater(active_samples,100)
        self.assertEqual(self.m.operations.record['state'],'DONE',self.m.message)
        self.assertLess(abs(self.car.x-104.94),2.0)

    def test_goal_line_pause_and_far_resume(self):
        plan=self.preview(3)
        ok,why=self.m.command(dict(cmd='route_field_start',field_plan=plan,allow_outside=True),.1)
        self.assertTrue(ok,why)
        for i in range(30000):
            now=.1+i*.02
            v,w,_=self.m.tick(now,'NAVIGATION')
            self.car.step(v,w)
            if self.m.phase=='PAUSED':break
        record=self.m.operations.record
        self.assertEqual(('PAUSED','goal_post'),(self.m.phase,record['reason']),self.m.message)
        # 手动挪远后，从原断点接回；不替换用户选的边，也不重新触发已确认的同一暂停。
        self.car.x,self.car.y,self.car.h=-150.,40.,0.
        self.car.v=self.car.w=0.
        self.m.last_motion_mode='IDLE'
        cmd=dict(cmd='route_preview',operation='resume',job_id=record['id'],route_rev=self.m.route_rev)
        self.car.x=-150.01
        ok,why=self.m.command(cmd,now+.9)
        self.assertFalse(ok);self.assertIn('最近边界超过 150 米',why)
        self.car.x=-150.
        ok,why=self.m.command(cmd,now+1.)
        self.assertTrue(ok,why)
        preview=self.m.operations.preview
        self.assertGreater(preview['entry_m'],30.)
        self.assertTrue(all(ref['edge_index']==3 for ref in record['selected_strokes']))
        self.car.x=-150.01
        resume=dict(cmd,cmd='route_resume',preview_token=preview['token'],allow_outside=True)
        ok,why=self.m.command(resume,now+1.05)
        self.assertFalse(ok);self.assertIn('最近边界超过 150 米',why)
        self.car.x=-150.
        ok,why=self.m.command(resume,now+1.1)
        self.assertTrue(ok,why)

    def test_far_rework_of_selected_interval(self):
        from field_rework import prepare
        plan=self.preview(1)
        ok,why=self.m.command(dict(cmd='route_field_start',field_plan=plan,allow_outside=True),.1)
        self.assertTrue(ok,why)
        _,entry,meters,_,target,_=prepare(self.m.operations.record,self.m,
            dict(element_id='boundary',edge_index=1,from_m=4.,to_m=12.),(-150.,34.,0.))
        with self.assertRaisesRegex(ValueError,'最近边界超过 150 米'):
            prepare(self.m.operations.record,self.m,dict(element_id='boundary',edge_index=1,from_m=4.,to_m=12.),(-150.01,34.,0.))
        self.assertGreater(meters,250.)
        self.assertTrue(all(s.field_role=='transit' for s in entry))
        self.assertTrue(all(abs(x-104.94)<1e-5 for line in target for x,y in line['points']))

    def test_all_four_edges_and_post_pause_on_both_turn_modes(self):
        for turn in ('pivot','arc'):
            for edge in range(4):
                with self.subTest(turn=turn,edge=edge):
                    value=self.preview(edge,turn)
                    if edge==3:
                        self.assertGreaterEqual(value['post_pause_count'],1)
                        self.assertTrue(any('缺口' in x['reason'] for x in value['manual']))
