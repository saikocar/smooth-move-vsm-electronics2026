#!/usr/bin/env python
# -*- coding: utf-8 -*-
"""Node that provides the surroundings of the Smooth Move SIL (everything outside the vehicle code).

The nodes that ran on the vehicle (Smooth Move, localization source selection, correction, lateral offset from the route, MPC, command chain) run unchanged;
this node only replaces the following:
  - publishes the route (Tokoname use1.csv) as /base_waypoints, /final_waypoints, /closest_waypoint, /waypoint_param
    (in place of waypoint_loader / lane_select / velocity_set / waypoint_param_sender on the vehicle;
     the default values of WaypointParam are read from waypoint_param_init.h of the vehicle software)
  - creates the "uncorrected" GNSS and NDT positions from the true position of the simulator; the difference (lateral dd, heading dpsi) is added to NDT only
  - configuration topics (values of the Tokoname start-up script)
  - recording (CSV at 100 Hz)
"""
import csv, math, os, re, sys, threading
import rospy
from std_msgs.msg import Int32, Header
from geometry_msgs.msg import PoseStamped, TwistStamped, PoseWithCovarianceStamped, Quaternion
from autoware_msgs.msg import (Lane, Waypoint, WaypointParam, GnssStandardDeviation, ControlCommandStamped,
                               VehicleCmd, VehicleStatus, DifferenceToWaypointDistance, LocalizerCorrect)
from autoware_config_msgs.msg import (ConfigLocalizerSwitch, ConfigCmdSelector, ConfigTwistFilter,
                                      ConfigLookAheadRatioMagn)


def yaw_q(yaw):
    return Quaternion(0.0, 0.0, math.sin(yaw / 2.0), math.cos(yaw / 2.0))


def q_yaw(q):
    return math.atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z))


def load_param_defaults(path):
    """Reads {field: (csv column name, default value string)} from waypoint_param_init.h."""
    pat = re.compile(r'^\s*wp->waypoint_param\.(\w+)\s*=.*?map\.find\("(\w+)"\)')
    out = {}
    for line in open(path):
        line = line.split('//')[0]
        m = pat.search(line)
        if m and '?' in line and ' : ' in line:
            dflt = line.split('?', 1)[1].rsplit(' : ', 1)[1].strip().rstrip(';').strip()
            while dflt.endswith(')') and dflt.count(')') > dflt.count('('):
                dflt = dflt[:-1].strip()
            out[m.group(1)] = (m.group(2), dflt)
    return out


def old_waypoint_param_class(msg_path):
    """Builds a Python message type from the old definition of WaypointParam used by the vehicle executables (built 2023-01)."""
    import genmsg, genmsg.msg_loader, genmsg.gentools, genpy.dynamic
    sp = {'std_msgs': ['/opt/ros/melodic/share/std_msgs/msg'], 'geometry_msgs': ['/opt/ros/melodic/share/geometry_msgs/msg'],
          'autoware_msgs': ['/src_ros1/autoware/messages/autoware_msgs/msg']}  # nested types (md5 checked to match the vehicle)
    ctx = genmsg.MsgContext.create_default()
    spec = genmsg.msg_loader.load_msg_from_file(ctx, msg_path, 'autoware_msgs/WaypointParam')
    genmsg.msg_loader.load_depends(ctx, spec, sp)
    full = genmsg.gentools.compute_full_text(ctx, spec)
    cls = genpy.dynamic.generate_dynamic('autoware_msgs/WaypointParam', full)['autoware_msgs/WaypointParam']
    rospy.loginfo('old WaypointParam md5 %s', cls._md5sum)
    return cls


def to_old(cls, wp):
    o = cls()
    for f in o.__slots__:
        if hasattr(wp, f):
            setattr(o, f, getattr(wp, f))
    return o


def set_field(msg, name, text):
    text = text.replace('DBL_MAX', '1.7976931348623157e308')
    cur = getattr(msg, name)
    try:
        if isinstance(cur, str):
            setattr(msg, name, text.strip('"'))
        elif isinstance(cur, float):
            v = float(text)
            typ = dict(zip(msg.__slots__, msg._slot_types)).get(name, '')
            if typ == 'float32' and abs(v) > 3.4e38:
                v = math.copysign(float('inf'), v)    # as when C++ stores DBL_MAX in a float
            setattr(msg, name, v)
        else:
            v = int(float(text))
            typ = dict(zip(msg.__slots__, msg._slot_types)).get(name, '')
            bits = {'uint8': 8, 'uint16': 16, 'uint32': 32, 'uint64': 64, 'int8': 8, 'int16': 16, 'int32': 32,
                    'int64': 64, 'char': 8, 'byte': 8}.get(typ, 32)
            if typ.startswith('uint') or typ == 'char':
                v %= (1 << bits)                      # wrap around as when C++ stores a negative value in an unsigned type
            else:
                v = (v + (1 << (bits - 1))) % (1 << bits) - (1 << (bits - 1))
            setattr(msg, name, v)
    except ValueError:
        pass


class Driver(object):
    def __init__(self):
        p = rospy.get_param
        self.dd = p('~dd', 0.0)                      # lateral difference added to NDT [m] (left of the vehicle positive)
        self.dpsi = math.radians(p('~dpsi_deg', 0.0))  # heading difference added to NDT [rad]
        self.start_wp = p('~start_wp', 1300)
        self.end_wp = p('~end_wp', 1650)
        self.out_csv = p('~out_csv', '/tmp/sil.csv')
        self.gnss_hz = p('~gnss_hz', 20.0)
        self.ndt_hz = p('~ndt_hz', 10.0)
        self.n_final = p('~final_waypoints_size', 100)
        self.yaw_corr2 = p('~gnss_yaw_correction_deg', 0.1)
        # 'smooth': Smooth Move performs the handover on localizer_change_trigger in the route (Tokoname configuration)
        # 'route_direct': handover used before Smooth Move. The source-selection node switches directly on the per-point fusion_select of the route (no command to Smooth Move)
        self.switch_mode = p('~switch_mode', 'smooth')
        self.speed_kmh = p('~speed_kmh', 0.0)   # if >0, set the route speed to this value (for estimating a planned test)
        # True: as gnss_matching on the vehicle, apply the GNSS correction inside this node and publish the 4 topics at once with the same time stamp
        self.gnss_inline = p('~gnss_inline_correct', False)
        self.g_y = 0.0; self.g_yaw = 0.0   # Tokoname: the selection node rotates the GNSS heading by 0.1 deg
        defaults = load_param_defaults(p('~param_init_h'))
        rospy.loginfo('waypoint_param defaults: %d fields', len(defaults))

        self.wps = []
        with open(p('~route_csv')) as f:
            for r in csv.DictReader(f):
                w = Waypoint()
                w.gid = w.lid = int(r['id'])
                w.pose.header.frame_id = 'map'
                w.pose.pose.position.x = float(r['x']); w.pose.pose.position.y = float(r['y'])
                w.pose.pose.position.z = float(r['z'])
                w.pose.pose.orientation = yaw_q(float(r['yaw']))
                w.twist.twist.linear.x = (self.speed_kmh if self.speed_kmh > 0 and float(r['velocity']) > 0 else float(r['velocity'])) / 3.6
                w.change_flag = int(r.get('change_flag', 0))
                wp = WaypointParam()
                for field, (col, dflt) in defaults.items():
                    if hasattr(wp, field):
                        set_field(wp, field, r[col] if col in r and r[col] != '' else dflt)
                wp.id = w.gid
                if self.switch_mode == 'route_direct' and wp.localizer_change_trigger in (0, 1):
                    wp.fusion_select = wp.localizer_change_trigger   # 0 = NDT only, 1 = GNSS only (case 0 / 1 of localizer_switch)
                    wp.localizer_change_trigger = -1                 # Smooth Move does nothing
                w.waypoint_param = wp
                self.wps.append(w)
        self.xy = [(w.pose.pose.position.x, w.pose.pose.position.y) for w in self.wps]
        self.old_cls = None
        if p('~old_wparam_msg', ''):
            self.old_cls = old_waypoint_param_class(p('~old_wparam_msg'))
            self.old_wps = [to_old(self.old_cls, w.waypoint_param) for w in self.wps]

        latch = dict(queue_size=1, latch=True)
        self.pub_base = rospy.Publisher('/base_waypoints', Lane, **latch)
        self.pub_final = rospy.Publisher('/final_waypoints', Lane, queue_size=1)
        self.pub_closest = rospy.Publisher('/closest_waypoint', Int32, queue_size=1)
        self.pub_wparam = rospy.Publisher('/waypoint_param', WaypointParam, queue_size=1)
        if self.old_cls is not None:  # for the vehicle executables (old definition)
            self.pub_wparam_old = rospy.Publisher('/waypoint_param_202301', self.old_cls, queue_size=1)
        self.pub_gnss = rospy.Publisher('/RTK_gnss_pose' if self.gnss_inline else '/RTK_gnss_pose_orig', PoseStamped, queue_size=10)
        if self.gnss_inline:
            self.pub_gnss_corr = rospy.Publisher('/gnss_localizer_correct', LocalizerCorrect, queue_size=10, latch=True)
            rospy.Subscriber('/smooth_transition_correct_gnss', LocalizerCorrect, self.cb_gnss_correct, queue_size=1)
        self.pub_gnss_loc = rospy.Publisher('/gnss_localizer_pose', PoseStamped, queue_size=10)
        self.pub_gnss_tw = rospy.Publisher('/gnss_estimate_twist', TwistStamped, queue_size=10)
        self.pub_gnss_sd = rospy.Publisher('/gnss_standard_deviation', GnssStandardDeviation, queue_size=10)
        self.pub_ndt = rospy.Publisher('/ndt_pose_orig', PoseStamped, queue_size=10)
        self.pub_ndt_tw = rospy.Publisher('/ndt_estimate_twist', TwistStamped, queue_size=10)
        self.pub_init = rospy.Publisher('/initialpose', PoseWithCovarianceStamped, **latch)
        self.pub_cfg_ls = rospy.Publisher('/config/localizer_switch', ConfigLocalizerSwitch, **latch)
        self.pub_cfg_cs = rospy.Publisher('/config/cmd_selector', ConfigCmdSelector, **latch)
        self.pub_cfg_tf = rospy.Publisher('/config/twist_filter', ConfigTwistFilter, **latch)
        self.pub_cfg_lr = rospy.Publisher('/config/lookahead_ratio_magn', ConfigLookAheadRatioMagn, **latch)

        self.lock = threading.Lock()
        self.true_pose = None; self.true_twist = None; self.cur_pose = None
        self.closest = self.start_wp
        self.rec = {}
        self.rows = []
        self.done = False

        sub = rospy.Subscriber
        sub('/sim/true_pose', PoseStamped, self.cb_true_pose, queue_size=1)
        sub('/sim/true_twist', TwistStamped, self.cb_true_twist, queue_size=1)
        sub('/current_pose', PoseStamped, self.cb_cur_pose, queue_size=1)
        sub('/localizer_select_num', Int32, lambda m: self.rec.__setitem__('sel', m.data))
        sub('/difference_to_waypoint_distance_gnss', DifferenceToWaypointDistance,
            lambda m: self.rec.update(dG=m.baselink_distance, psiG=m.baselink_angular))
        sub('/difference_to_waypoint_distance_ndt', DifferenceToWaypointDistance,
            lambda m: self.rec.update(dL=m.baselink_distance, psiL=m.baselink_angular))
        sub('/ndt_localizer_correct', LocalizerCorrect,
            lambda m: self.rec.update(cL_d=m.distance_correct, cL_psi=m.angle_correct_deg))
        sub('/gnss_localizer_correct', LocalizerCorrect,
            lambda m: self.rec.update(cG_d=m.distance_correct, cG_psi=m.angle_correct_deg))
        sub('/smooth_transition_correct_diff', LocalizerCorrect,
            lambda m: self.rec.update(rejected=self.rec.get('rejected', 0) + 1))
        sub('/ctrl_raw_mpc', ControlCommandStamped, lambda m: self.rec.__setitem__('steer_mpc', m.cmd.steering_angle))
        sub('/ctrl_cmd', ControlCommandStamped, lambda m: self.rec.__setitem__('steer_cmd', m.cmd.steering_angle))
        sub('/vehicle_cmd', VehicleCmd, lambda m: self.rec.__setitem__('steer_vcmd', m.ctrl_cmd.steering_angle))
        sub('/vehicle_status', VehicleStatus, lambda m: self.rec.__setitem__('steer_act', m.angle))

        self.publish_configs()
        self.publish_initial()
        rospy.Timer(rospy.Duration(1.0 / self.gnss_hz), self.tick_gnss)
        rospy.Timer(rospy.Duration(1.0 / self.ndt_hz), self.tick_ndt)
        rospy.Timer(rospy.Duration(0.1), self.tick_route)
        rospy.Timer(rospy.Duration(0.01), self.tick_log)

    # ---- setup ----
    def publish_configs(self):
        h = Header(stamp=rospy.Time.now())
        self.pub_cfg_ls.publish(ConfigLocalizerSwitch(header=h, fusion_select=1, localizer_check=1,
                                                      yaw_correction1=0.0, yaw_correction2=self.yaw_corr2))
        self.pub_cfg_cs.publish(ConfigCmdSelector(header=h, cmd_select='1'))
        self.pub_cfg_tf.publish(ConfigTwistFilter(header=h, use_decision_maker=False, lateral_accel_limit=5.0,
                                                  lateral_jerk_limit=5.0, lowpass_gain_linear_x=0.0,
                                                  lowpass_gain_angular_z=0.0, lowpass_gain_steering_angle=0.0))
        lr = rospy.get_param('~lookahead_cfg', [1.0, 1.0, 0.0, 0.0])  # value of the Tokoname start-up script
        self.pub_cfg_lr.publish(ConfigLookAheadRatioMagn(header=h, max_magn=lr[0], min_magn=lr[1],
                                                         max_distance=lr[2], min_distance=lr[3]))
        lane = Lane(); lane.header = Header(frame_id='map', stamp=rospy.Time.now()); lane.waypoints = self.wps
        self.pub_base.publish(lane)

    def publish_initial(self):
        w = self.wps[self.start_wp].pose.pose
        m = PoseWithCovarianceStamped(); m.header = Header(frame_id='map', stamp=rospy.Time.now())
        m.pose.pose = w
        self.pub_init.publish(m)

    # ---- callbacks ----
    def cb_true_pose(self, m):
        self.true_pose = m

    def cb_true_twist(self, m):
        self.true_twist = m

    def cb_cur_pose(self, m):
        self.cur_pose = m

    # ---- fake localizers ----
    def shifted(self, pose, dd, dpsi):
        yaw = q_yaw(pose.orientation)
        out = PoseStamped()
        out.header = Header(frame_id='map', stamp=rospy.Time.now())
        out.pose.position.x = pose.position.x - dd * math.sin(yaw)
        out.pose.position.y = pose.position.y + dd * math.cos(yaw)
        out.pose.position.z = pose.position.z
        out.pose.orientation = yaw_q(yaw + dpsi)
        return out

    def twist_now(self):
        t = TwistStamped(); t.header = Header(frame_id='map', stamp=rospy.Time.now())
        if self.true_twist is not None:
            t.twist = self.true_twist.twist
        return t

    def cb_gnss_correct(self, m):
        # same as callbackLocalizerCorrect of gnss_matching (values beyond the limit are ignored and the previous value is kept)
        if abs(m.angle_correct_deg) <= LocalizerCorrect.ANGLE_CORRECT_DEG_TH:
            self.g_yaw = m.angle_correct_deg
        if abs(m.distance_correct) <= LocalizerCorrect.DISTANCE_CORRECT_TH:
            self.g_y = m.distance_correct
        self.pub_gnss_corr.publish(LocalizerCorrect(header=Header(stamp=rospy.Time.now()),
                                                    distance_correct=self.g_y, angle_correct_deg=self.g_yaw))

    def tick_gnss(self, _):
        if self.true_pose is None:
            return
        g = self.shifted(self.true_pose.pose, 0.0, 0.0)
        tw = self.twist_now(); tw.header.stamp = g.header.stamp
        sd = GnssStandardDeviation(); sd.header = g.header
        if self.gnss_inline:
            # same as gnss_matching: -y laterally (left of the vehicle positive), -yaw in heading. Publishes localizer_pose -> corrected position -> twist in this order with the same time stamp
            c = self.shifted(g.pose, -self.g_y, -math.radians(self.g_yaw)); c.header.stamp = g.header.stamp
            self.pub_gnss_sd.publish(sd); self.pub_gnss_loc.publish(g); self.pub_gnss.publish(c); self.pub_gnss_tw.publish(tw)
            return
        self.pub_gnss_tw.publish(tw); self.pub_gnss_loc.publish(g); self.pub_gnss_sd.publish(sd)
        self.pub_gnss.publish(g)

    def tick_ndt(self, _):
        if self.true_pose is None:
            return
        n = self.shifted(self.true_pose.pose, self.dd, self.dpsi)
        tw = self.twist_now(); tw.header.stamp = n.header.stamp
        self.pub_ndt_tw.publish(tw)
        self.pub_ndt.publish(n)

    # ---- route ----
    def find_closest(self, x, y):
        lo, hi = max(0, self.closest - 30), min(len(self.xy), self.closest + 60)
        best = min(range(lo, hi), key=lambda i: (self.xy[i][0] - x) ** 2 + (self.xy[i][1] - y) ** 2)
        return best

    def tick_route(self, _):
        src = self.cur_pose if self.cur_pose is not None else self.true_pose
        if src is None:
            return
        self.closest = self.find_closest(src.pose.position.x, src.pose.position.y)
        lane = Lane(); lane.header = Header(frame_id='map', stamp=rospy.Time.now())
        lane.waypoints = self.wps[self.closest:self.closest + self.n_final]
        self.pub_closest.publish(Int32(self.closest))
        self.pub_final.publish(lane)
        if len(lane.waypoints) > 1:
            self.pub_wparam.publish(lane.waypoints[1].waypoint_param)  # same as waypoint_param_sender: final_waypoints[1]
            if self.old_cls is not None:
                self.pub_wparam_old.publish(self.old_wps[self.closest + 1])
        if self.closest >= self.end_wp and not self.done:
            self.done = True
            self.write_csv()
            rospy.signal_shutdown('end_wp reached')

    # ---- log ----
    def path_lateral(self, x, y):
        i = self.find_closest(x, y)
        j = min(i + 1, len(self.xy) - 1)
        if j == i:
            i -= 1
        (x1, y1), (x2, y2) = self.xy[i], self.xy[j]
        dx, dy = x2 - x1, y2 - y1
        return ((x - x1) * (-dy) + (y - y1) * dx) / math.hypot(dx, dy) * -1.0  # right positive (same direction as lookahead_ratio_magn)

    def tick_log(self, _):
        if self.true_pose is None:
            return
        tp = self.true_pose.pose
        r = dict(self.rec)
        r['t'] = rospy.Time.now().to_sec()
        r['wp'] = self.closest
        r['true_x'] = tp.position.x; r['true_y'] = tp.position.y; r['true_yaw'] = q_yaw(tp.orientation)
        r['true_lat'] = self.path_lateral(tp.position.x, tp.position.y)
        r['v'] = self.true_twist.twist.linear.x if self.true_twist else float('nan')
        if self.cur_pose is not None:
            cp = self.cur_pose.pose
            r['cur_lat'] = self.path_lateral(cp.position.x, cp.position.y)
            r['cur_yaw'] = q_yaw(cp.orientation)
        self.rows.append(r)

    def write_csv(self):
        keys = ['t', 'wp', 'v', 'sel', 'true_x', 'true_y', 'true_yaw', 'true_lat', 'cur_lat', 'cur_yaw',
                'dG', 'dL', 'psiG', 'psiL', 'cL_d', 'cL_psi', 'cG_d', 'cG_psi', 'rejected',
                'steer_mpc', 'steer_cmd', 'steer_vcmd', 'steer_act']
        d = os.path.dirname(self.out_csv)
        if d and not os.path.isdir(d):
            os.makedirs(d)
        with open(self.out_csv, 'w') as f:
            w = csv.DictWriter(f, keys, extrasaction='ignore')
            w.writeheader()
            for r in self.rows:
                w.writerow(r)
        rospy.loginfo('wrote %s (%d rows)', self.out_csv, len(self.rows))


if __name__ == '__main__':
    rospy.init_node('sil_driver')
    Driver()
    rospy.spin()
