"""PLC bridge: the ONLY component on Linux that talks to the PLC.

Every cycle (default 20 Hz = 50 ms):
  1. WRITE the Linux block (heartbeat++, safety state, state_inv, diagnostics) with ONE FC16 request
  2. READ  the PLC block (PLC heartbeat, applied state, speed, status bits, J1..J4)
  3. Publish /plc/status and, if the PLC data is alive, /joint_states (the REAL robot position)

Fail-safe rules implemented here (the PLC watchdog is the second, independent layer):
  * No /safety/state received for `safety_timeout_s`  -> write FAULT
  * SafetyState with health flags                      -> its state is already FAULT; forwarded as is
  * PLC unreachable                                    -> stop writing; the PLC sees a frozen heartbeat
                                                          and must go to its fault reaction by itself
  * PLC heartbeat frozen                               -> stop publishing /joint_states (RViz/twin freeze,
                                                          zone monitor flags JOINTS_STALE)
This node never writes speed, position or motion commands.

register_layout:=cell reads the EXISTING cell PLC program instead (see cell_layout.py): tool pose
X/Y/Z/U floats in D102..D109, converted to joints by inverse kinematics. That layout has no PLC
heartbeat, so "alive" means "the last read succeeded". Writing is always disabled in this mode.
"""
import math
import time

import rclpy
from rclpy.duration import Duration
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy
from geometry_msgs.msg import PoseStamped
from sensor_msgs.msg import JointState

from scara_safety_msgs.msg import SafetyState, PlcStatus
from . import cell_layout as cl
from . import register_map as rm
from .modbus_lite import ModbusTcpClient, ModbusError

JOINT_NAMES = ['joint1', 'joint2', 'joint3', 'joint4']


class PlcBridge(Node):
    def __init__(self):
        super().__init__('plc_bridge')
        p = self.declare_parameters('', [
            ('plc_host', '192.168.1.5'), ('plc_port', 502), ('unit_id', 1),
            ('rate_hz', 20.0), ('io_timeout_s', 0.10), ('reconnect_period_s', 1.0),
            ('safety_timeout_s', 0.30), ('plc_heartbeat_timeout_s', 0.50),
            ('publish_joint_states', True), ('write_enabled', True),
            ('register_layout', 'contract'),      # contract = register_map.py, cell = existing cell PLC
            ('arm_L1', 0.325), ('arm_L2', 0.275), ('elbow_hand', 1), ('tool_offset_mm', [0.0, 0.0]),
            ('cell_safety_block_start', -1)])     # cell layout: D-register of the Linux block, -1 = never write
        self.P = {x.name: x.value for x in p}
        self.cell = self.P['register_layout'] == 'cell'
        self.write_start = rm.LINUX_BLOCK_START
        if self.cell:
            self.write_start = self.P['cell_safety_block_start']
            if self.P['write_enabled'] and not cl.is_free_block(self.write_start, rm.LINUX_BLOCK_LEN):
                if self.write_start != -1:
                    self.get_logger().warn(f'register_layout=cell: cell_safety_block_start={self.write_start} is '
                                           'not a confirmed-free block - staying read-only')
                self.P['write_enabled'] = False
        self.cli = ModbusTcpClient(self.P['plc_host'], self.P['plc_port'], self.P['unit_id'], self.P['io_timeout_s'])
        self.hb = 0
        self.last_state = None
        self.last_state_rx = None
        self.last_connect_try = 0.0
        self.plc_hb = None
        self.plc_hb_changed = None
        self.create_subscription(SafetyState, '/safety/state', self.on_state,
                                 QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE))
        self.pub_js = self.create_publisher(JointState, '/joint_states', 10)
        self.pub_status = self.create_publisher(PlcStatus, '/plc/status', 10)
        self.pub_tcp = self.create_publisher(PoseStamped, '/robot/tcp_pose', 10) if self.cell else None
        self.warned_unreachable = False
        self.create_timer(1.0 / self.P['rate_hz'], self.cycle)
        mode = (f'WRITE D{self.write_start}..D{self.write_start + rm.LINUX_BLOCK_LEN - 1} + READ'
                if self.P['write_enabled'] else 'READ-ONLY (shadow mode)')
        self.get_logger().info(f"PLC bridge -> {self.P['plc_host']}:{self.P['plc_port']} unit {self.P['unit_id']} "
                               f"[{mode}, layout={self.P['register_layout']}]")

    def on_state(self, msg):
        self.last_state, self.last_state_rx = msg, time.monotonic()

    def _state_to_send(self, now):
        s = self.last_state
        if s is None or now - self.last_state_rx > self.P['safety_timeout_s']:
            return rm.encode_linux_block(self.hb, rm.FAULT, -1, 0, SafetyState.HEALTH_PERCEPTION_STALE, -1, 0, 0)
        return rm.encode_linux_block(self.hb, s.state, s.min_distance_m, s.num_persons, s.health_flags,
                                     s.detection_age_s, s.raw_state, s.num_objects)

    def cycle(self):
        now = time.monotonic()
        status = PlcStatus()
        status.header.stamp = self.get_clock().now().to_msg()
        if not self.cli.connected:
            if now - self.last_connect_try < self.P['reconnect_period_s']:
                return self._publish_disconnected(status)
            self.last_connect_try = now
            try:
                self.cli.connect()
                self.get_logger().info('connected to PLC')
            except OSError as e:
                self.get_logger().warn(f'PLC connect failed: {e}', throttle_duration_sec=5.0)
                return self._publish_disconnected(status)

        try:
            t0 = time.monotonic()
            if self.P['write_enabled']:
                self.hb = (self.hb + 1) & 0xFFFF
                regs = self._state_to_send(now)
                assert len(regs) == rm.LINUX_BLOCK_LEN       # never write outside the Linux-owned block
                self.cli.write_registers(self.write_start, regs)
            if self.cell:
                plc = self._read_cell()
            else:
                plc = rm.decode_plc_block(self.cli.read_holding_registers(rm.PLC_BLOCK_START, rm.PLC_BLOCK_LEN))
            rtt = time.monotonic() - t0
        except (ModbusError, OSError) as e:
            self.get_logger().error(f'PLC I/O error, reconnecting: {e}')
            self.cli.close()
            return self._publish_disconnected(status)

        if plc['heartbeat'] is None:                          # cell layout: no heartbeat available
            plc_alive = True
        else:
            if plc['heartbeat'] != self.plc_hb:
                self.plc_hb, self.plc_hb_changed = plc['heartbeat'], now
            plc_alive = now - self.plc_hb_changed <= self.P['plc_heartbeat_timeout_s']

        status.connected = plc_alive
        status.plc_heartbeat = plc['heartbeat'] or 0
        status.safety_state_applied = plc['state_applied']
        status.speed_override_pct = plc['speed_pct']
        status.robot_running, status.robot_paused = plc['running'], plc['paused']
        status.safeguard_open, status.estop_active = plc['safeguard_open'], plc['estop']
        status.ros_link_ok_in_plc, status.fault_latched = plc['ros_link_ok'], plc['fault_latched']
        status.plc_mode = plc['mode']
        status.joints = [float(v) for v in plc['joints']]
        status.position_seq = plc['pos_seq']
        status.round_trip_ms = float(rtt * 1000.0)
        self.pub_status.publish(status)
        if self.cell:
            self._publish_tcp(plc['tcp'])

        if plc_alive and self.P['publish_joint_states']:
            js = JointState()
            # The PLC sampled the position roughly half a round-trip ago; this is the best
            # available estimate without a shared clock (see doc: time synchronisation).
            js.header.stamp = (self.get_clock().now() - Duration(seconds=rtt / 2)).to_msg()
            js.name = JOINT_NAMES
            js.position = [float(v) for v in plc['joints']]
            self.pub_js.publish(js)
        elif not plc_alive:
            self.get_logger().warn('PLC heartbeat frozen - not publishing joint_states', throttle_duration_sec=2.0)

    def _read_cell(self):
        c = cl.decode_cell_block(self.cli.read_holding_registers(cl.BLOCK_START, cl.BLOCK_LEN))
        q, ok = cl.ik_xyzu(c['x_mm'], c['y_mm'], c['z_mm'], c['u_deg'],
                           self.P['arm_L1'], self.P['arm_L2'], self.P['elbow_hand'],
                           tuple(self.P['tool_offset_mm']))
        if not ok and not self.warned_unreachable:
            self.get_logger().warn(f"pose X={c['x_mm']:.1f} Y={c['y_mm']:.1f} outside the arm_L1/arm_L2 reach - "
                                   'check the arm lengths (joints clamped)')
        self.warned_unreachable = not ok
        return {'heartbeat': None, 'state_applied': 0, 'speed_pct': 0, 'running': False, 'paused': False,
                'safeguard_open': False, 'estop': False, 'ros_link_ok': False, 'fault_latched': False,
                'mode': c['status'], 'joints': q, 'pos_seq': 0, 'tcp': c}

    def _publish_tcp(self, c):
        msg = PoseStamped()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = 'base_link'                     # XY = Epson robot XY; z = Epson Z (J3 stroke)
        msg.pose.position.x, msg.pose.position.y, msg.pose.position.z = \
            c['x_mm'] / 1000.0, c['y_mm'] / 1000.0, c['z_mm'] / 1000.0
        yaw = math.radians(c['u_deg'])
        msg.pose.orientation.z, msg.pose.orientation.w = math.sin(yaw / 2), math.cos(yaw / 2)
        self.pub_tcp.publish(msg)

    def _publish_disconnected(self, status):
        status.connected = False
        self.pub_status.publish(status)


def main():
    rclpy.init()
    node = PlcBridge()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.cli.close()
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
