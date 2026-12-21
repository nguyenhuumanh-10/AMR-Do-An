"""robot_nav navigation behavior implementation (one canonical source).

Mixed into the existing RobotTaskManager node during the structural phase.
No additional node or independent /cmd_vel publisher is created.
"""

from robot_nav.frontier import goal_directed_frontier
from robot_warehouse.virtual_warehouse import WarehouseMapError
import math
import time

class ExplorationBehaviorMixin:

    def map_coverage_signature(self):
        """Progress must reveal more known space, not merely republish a map."""
        msg=self.latest_map
        if msg is None:
            return None
        info=msg.info
        return (int(info.width),int(info.height),
                round(float(info.origin.position.x),3),
                round(float(info.origin.position.y),3),
                sum(v>=0 for v in msg.data))


    def start_warehouse_explore(self, reason):
        """Use existing Nav2 NavigateToPose for OBSERVED-FREE frontier hops."""
        max_steps=int(self.params('warehouse_explore_max_steps'))
        if not 1<=max_steps<=20 or self.explore_steps>=max_steps:
            self.fail('WAREHOUSE_EXPLORE_STEP_LIMIT: '+reason)
            return
        if (self.latest_map is None or self.home_map is None or
                time.monotonic()-self.map_last_seen>self.map_stale_limit_s):
            self.fail('WAREHOUSE_EXPLORE_MAP_STALE')
            return
        current=self.current_map_pose()
        slot=self.virtual_slots.get(self.slot)
        if current is None or not slot:
            self.fail('WAREHOUSE_EXPLORE_POSE_OR_SLOT_MISSING')
            return
        drop=slot['map_pose']
        standoff=float(self.warehouse.get('storage_standoff_m',0.40))
        target=(drop[0]-standoff*math.cos(drop[2]),
                drop[1]-standoff*math.sin(drop[2]))
        radius=(math.hypot(float(self.virtual_settings['robot_length_m'])/2,
                           float(self.virtual_settings['robot_width_m'])/2)+
                float(self.virtual_settings['wall_gap_m']))
        try:
            frontier=goal_directed_frontier(
                self.grid_snapshot(),current,target,radius,
                self.explore_frontier_history)
        except (WarehouseMapError, ValueError,TypeError,KeyError) as exc:
            self.fail('WAREHOUSE_EXPLORE_NO_CLEAR_SPACE: '+str(exc))
            return
        if frontier is None:
            # No observed-free waypoint yet: rotate the sensors in place and
            # try again. LiDAR+SLAM remain subscribed throughout. This is not
            # a blind translation into unknown space.
            self.emit('WAREHOUSE_EXPLORE_REOBSERVE: no reachable waypoint yet; '
                      'IEKF-controlled +45deg observation; source='+reason)
            if self.begin_precision_spin(math.radians(45.0), 'AFTER_PICK_LEFT',
                                          'EXPLORE_SCAN', max_rate=0.20):
                self.explore_steps += 1
            else:
                # No busy retry or false progress when IEKF odom has not yet
                # arrived. The map still updates independently.
                self.transition('WAIT_EXPLORE_IEKF_ODOM',
                                'Await fresh IEKF before exploratory pivot')
            return
        self.explore_steps+=1
        self.explore_frontier_history.append(frontier[:2])
        self.explore_map_coverage_before=self.map_coverage_signature()
        self.explore_map_wait_started=0.0
        self.transition('NAV_EXPLORE_SLOT',
                        'SLAM map expansion toward '+str(self.slot)+
                        ' via observed-free waypoint '+str(self.explore_steps))
        self.send_action('nav',self.make_goal(frontier),'WAIT_EXPLORE_MAP_SLOT')

