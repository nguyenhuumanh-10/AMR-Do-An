"""Preview and verified virtual warehouse as ROS2 MarkerArray in MAP frame.

All geometry uses the configured pallet size and the session HOME transform.
Preview markers are NOT navigable goals and are clearly labeled as such.
"""
import math


def _corners(cx, cy, yaw, length, width):
    c, s = math.cos(yaw), math.sin(yaw)
    return [(cx + c*dx - s*dy, cy + s*dx + c*dy)
            for dx,dy in ((-length/2,-width/2),(-length/2,width/2),
                          (length/2,width/2),(length/2,-width/2),
                          (-length/2,-width/2))]


def describe_layout(home, proposed, verified, ready, settings):
    """Pure geometry for 2 zones + 4 exact pallet footprints, no ROS import."""
    if home is None:
        return {'verified': False, 'zones': [], 'slots': []}
    active = verified if ready and len(verified)==4 else proposed
    if not all(k in active for k in ('A11','A21','B11','B21')):
        return {'verified': False, 'zones': [], 'slots': []}
    zone_data=[]
    slot_data=[]
    pitch=float(settings['slot_pitch_m'])
    pallet_depth=float(settings['pallet_depth_m'])
    pallet_width=float(settings['pallet_width_m'])
    gap=float(settings['warehouse_x_gap_m'])
    for code in ('A','B'):
        inner=active[code+'11']['map_pose']
        outer=active[code+'21']['map_pose']
        cx=(inner[0]+outer[0])/2
        cy=(inner[1]+outer[1])/2
        yaw=inner[2]
        actual_pitch=math.hypot(inner[0]-outer[0],inner[1]-outer[1])
        zone_length=actual_pitch+pallet_depth
        zone_data.append({'name':code,'center':(cx,cy),'yaw':yaw,
            'size':(zone_length,pallet_width),
            'corners':_corners(cx,cy,yaw,zone_length,pallet_width)})
        for suffix in ('11','21'):
            x,y,theta=active[code+suffix]['map_pose']
            slot_data.append({'name':code+suffix,'center':(x,y),'yaw':theta,
                'size':(pallet_depth,pallet_width),
                'corners':_corners(x,y,theta,pallet_depth,pallet_width)})
    # Compare A/B in HOME coordinates, not fixed map X/Y.
    a_home = (sum(active['A'+k]['home_pose']['x'] for k in ('11','21'))/2,
              sum(active['A'+k]['home_pose']['y'] for k in ('11','21'))/2)
    b_home = (sum(active['B'+k]['home_pose']['x'] for k in ('11','21'))/2,
              sum(active['B'+k]['home_pose']['y'] for k in ('11','21'))/2)
    # A is shifted by warehouse_x_offset_m along HOME X+; B is offset
    # another pallet_width + warehouse_x_gap_m along that SAME HOME axis.
    lateral = b_home[0]-a_home[0]
    expected_a_x = float(settings.get('warehouse_x_offset_m', 0.0))
    if (abs((lateral-pallet_width)-gap)>1e-6 or
            abs(a_home[0]-expected_a_x)>1e-6 or
            a_home[1]>float(settings['preferred_y_m'])+1e-6 or
            b_home[1]>float(settings['preferred_y_m'])+1e-6):
        raise ValueError('VIRTUAL_ZONES_HOME_Y_ALIGNMENT_WRONG')
    return {'verified':bool(ready and len(verified)==4),
            'zones':zone_data,'slots':slot_data,'gap_m':gap,
            'pallet_size_m':(pallet_width,pallet_depth),
            'zone_spacing_m':lateral,
            'zone_center_distance_m':lateral,
            'zone_b_x_offset_m':lateral,
            'zone_b_y_offset_m':b_home[1]-a_home[1]}


def to_ros_markers(layout, home, frame_id, stamp, clear_previous=False):
    """Create full MarkerArray. On reset, DELETEALL clears stale coordinates."""
    from visualization_msgs.msg import Marker, MarkerArray
    from geometry_msgs.msg import Point
    array=MarkerArray()

    def marker(ns, idx, typ, name, center, yaw=0.):
        m=Marker()
        m.header.frame_id=frame_id
        m.header.stamp=stamp
        m.ns=ns
        m.id=idx
        m.type=typ
        m.action=Marker.ADD
        m.pose.position.x=float(center[0])
        m.pose.position.y=float(center[1])
        m.pose.position.z=0.0
        m.pose.orientation.z=math.sin(yaw/2)
        m.pose.orientation.w=math.cos(yaw/2)
        m.color.r=1.;m.color.g=1.;m.color.b=1.;m.color.a=1.
        m.scale.x=0.01;m.scale.y=0.01;m.scale.z=0.01
        return m

    if clear_previous or home is None or not layout['zones']:
        clear=Marker()
        clear.action=Marker.DELETEALL
        array.markers.append(clear)
    if home is None or not layout['zones']:
        return array

    ready=layout['verified']
    theme={'A':(.1,.72,.24),'B':(.12,.42,.94)}
    for j,region in enumerate(layout['zones']):
        name=region['name']; c=theme[name]
        zone=marker('warehouse_zone',100+j,Marker.CUBE,name,
                    region['center'],region['yaw'])
        zone.scale.x,zone.scale.y,zone.scale.z=(*region['size'],0.008)
        if ready:
            zone.color.r,zone.color.g,zone.color.b=(*c,)
            zone.color.a=0.13
        else:
            zone.color.r,zone.color.g,zone.color.b=(1.,.58,.08)
            zone.color.a=0.10
        array.markers.append(zone)
        outline=marker('warehouse_outline',110+j,Marker.LINE_STRIP,name,
                       (0,0),0.)
        outline.scale.x=0.026
        outline.color.r,outline.color.g,outline.color.b=(c if ready else (1.,.48,.02))
        outline.color.a=0.95
        outline.points=[]
        for x,y in region['corners']:
            point=Point();point.x=x;point.y=y;point.z=.06
            outline.points.append(point)
        array.markers.append(outline)
        text=marker('warehouse_label',120+j,Marker.TEXT_VIEW_FACING,name,
                    region['center'])
        text.pose.position.z=.38
        text.scale.z=.17
        text.text=f'KHO {name} - '+('READY' if ready else 'PREVIEW ONLY')
        text.color.r,text.color.g,text.color.b= c if ready else (1.,.56,.05)
        array.markers.append(text)

    for i,slot in enumerate(layout['slots']):
        p=marker('pallet_slot',200+i,Marker.CUBE,slot['name'],
                 slot['center'],slot['yaw'])
        p.scale.x,p.scale.y,p.scale.z=(*slot['size'],.03)
        p.color.r,p.color.g,p.color.b=(theme[slot['name'][0]] if ready else (1.,.60,.09))
        p.color.a=.45 if ready else .22
        array.markers.append(p)
        label=marker('pallet_slot_name',210+i,Marker.TEXT_VIEW_FACING,
                     slot['name'],slot['center'])
        label.pose.position.z=.19
        label.scale.z=.12
        label.text=slot['name']
        label.color.r,label.color.g,label.color.b=(.98,.98,.98)
        array.markers.append(label)
    h=marker('warehouse_home',300,Marker.SPHERE,'HOME',home[:2])
    h.scale.x=.13;h.scale.y=.13;h.scale.z=.025
    h.color.r=.95;h.color.g=.90;h.color.b=.10
    array.markers.append(h)
    htxt=marker('warehouse_home_label',301,Marker.TEXT_VIEW_FACING,'HOME',home[:2])
    htxt.pose.position.z=.23
    htxt.scale.z=.13
    htxt.text='SESSION HOME'
    array.markers.append(htxt)
    return array
