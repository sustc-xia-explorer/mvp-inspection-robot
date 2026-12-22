"""Additional encounter timing for V11, without changing the retained corpus.

All clocks are fixed before running a trial. Nothing in here is sent to the
planner. Only the pre-existing reactive model can observe simulated ego motion.
"""
from copy import deepcopy
from pathlib import Path
import json
from validate_traffic_matrix import World, phase_advance, stationary
from dynamic_obstacles import DynamicObstacles, TriggeredDisc

# Never reschedule an actor to compensate for a candidate's avoidance manoeuvre.
FOLLOW = dict(ref_speed=.74, robot=dict(max_acce=[1.30]),
              dual_ackermann=dict(reaction_time=.12))
class MatchedWorld(World):
    def __init__(self, fixture, planner):
        super().__init__(fixture, planner)
        s=self.config
        data=s['test_metadata']
        kind=data['kind']
        source=deepcopy(s['dynamic_obstacles'])
        self.clocks=[]
        self.offset=phase_advance(s,self.planner)
        for spec in source['objects']:
            advance=0. if stationary(spec) else phase_advance(s,FOLLOW)
            if kind=='square' and not stationary(spec):
                # All three actors have distinct crossing stations. Centre
                # each encounter on that station with the original lead.
                frames=spec['keyframes']
                x=frames[0][1]
                assert all(x==k[1] for k in frames)
                mid=(frames[1][0]+frames[2][0])*.5
                assert len(frames)==4 and abs(frames[1][2]+frames[2][2])<1e-6
                lead=x-s['initial_pose'][0]-mid*data['nominal_speed_mps']
                m=dict(data,station_x=x,meeting_lead_m=lead)
                advance=phase_advance(dict(s,test_metadata=m),FOLLOW)
            if kind=='v5_pass_yield' and 'trigger' in spec:
                # Extra simultaneous-passage challenge. Double the incoming
                # walking speed with the original approach and trigger.
                assert spec['trigger']['mode']=='yield_on_approach'
                spec['max_speed']=.8
            self.clocks.append(advance)
        self.dynamic=DynamicObstacles(source)
        self.plan=dict(mode='matched',rules=FOLLOW,clocks=self.clocks,world_offset=self.offset,
                       dynamic_obstacles=source)
    def set_dynamic_time(self, elapsed, vehicle=None):
        now=max(0.,elapsed-self.offset)
        for disc,offset in zip(self.dynamic.discs,self.clocks):
            if isinstance(disc,TriggeredDisc):
                disc.update(now+offset,vehicle)
            else:
                disc.update(now+offset)
        self.dynamic.time=now

def matched_world_to(folder):
    class SavedWorld(MatchedWorld):
        def __init__(self, *args):
            super().__init__(*args)
            # traffic.run creates its own folder after World is constructed.
            self.saved=False
        def set_dynamic_time(self, elapsed, vehicle=None):
            if not self.saved:
                (Path(folder)/'clocks.json').write_text(json.dumps(self.plan,indent=2))
                self.saved=True
            super().set_dynamic_time(elapsed, vehicle)
    return SavedWorld
