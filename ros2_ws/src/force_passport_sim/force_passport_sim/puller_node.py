import csv
import os
import numpy as np
import rclpy
from rclpy.node import Node
from geometry_msgs.msg import Wrench
from sensor_msgs.msg import JointState
from gazebo_msgs.srv import SpawnEntity, DeleteEntity
from force_passport_sim import core

SDF = """<?xml version="1.0"?>
<sdf version="1.6"><model name="{name}">
  <link name="housing"><gravity>false</gravity><pose>0 0 0.3 0 0 0</pose>
    <inertial><mass>5</mass><inertia><ixx>0.05</ixx><iyy>0.05</iyy><izz>0.05</izz></inertia></inertial>
    <visual name="v"><geometry><box><size>0.05 0.08 0.08</size></box></geometry>
      <material><ambient>0.4 0.4 0.5 1</ambient></material></visual></link>
  <link name="peg"><gravity>false</gravity><pose>0.0 0 0.3 0 0 0</pose>
    <inertial><mass>{mass}</mass><inertia><ixx>0.001</ixx><iyy>0.001</iyy><izz>0.001</izz></inertia></inertial>
    <collision name="c"><geometry><cylinder><radius>0.01</radius><length>0.10</length></cylinder></geometry></collision>
    <visual name="v"><geometry><cylinder><radius>0.01</radius><length>0.10</length></cylinder></geometry>
      <material><ambient>{color}</ambient></material></visual></link>
  <joint name="anchor" type="fixed"><parent>world</parent><child>housing</child></joint>
  <joint name="slide" type="prismatic"><parent>housing</parent><child>peg</child>
    <axis><xyz>1 0 0</xyz><limit><lower>0</lower><upper>0.05</upper></limit>
      <dynamics><friction>{friction}</friction><damping>0.5</damping></dynamics></axis></joint>
  <plugin name="pull_force" filename="libgazebo_ros_force.so">
    <ros><namespace>/{name}</namespace><remapping>gazebo_ros_force:=force</remapping></ros>
    <link_name>peg</link_name><force_frame>world</force_frame></plugin>
  <plugin name="joint_pub" filename="libgazebo_ros_joint_state_publisher.so">
    <ros><namespace>/{name}</namespace><remapping>joint_states:=joint_states</remapping></ros>
    <update_rate>50</update_rate><joint_name>slide</joint_name></plugin>
</model></sdf>
"""


class Puller(Node):
    def __init__(self):
        super().__init__('puller')
        self.declare_parameter('limit_mode', 'passport')
        self.declare_parameter('trials', 40)
        self.declare_parameter('seed0', 40000)
        self.declare_parameter('out_csv', os.path.expanduser('~/results_p2.csv'))
        g = self.get_parameter
        self.mode = g('limit_mode').value
        self.trials = int(g('trials').value)
        self.seed0 = int(g('seed0').value)
        self.out_csv = g('out_csv').value
        self.spawn = self.create_client(SpawnEntity, '/spawn_entity')
        self.delete = self.create_client(DeleteEntity, '/delete_entity')
        self.x = 0.0
        self.have_state = False

    def call(self, client, req):
        fut = client.call_async(req)
        rclpy.spin_until_future_complete(self, fut, timeout_sec=20.0)
        return fut.result()

    def now(self):
        return self.get_clock().now().nanoseconds * 1e-9

    def run_trial(self, k):
        rng = np.random.default_rng(self.seed0 + k)
        joint = core.sample_joint(rng)
        limit = core.force_limit(joint, self.mode)
        name = 'joint%d' % k
        req = SpawnEntity.Request()
        req.name = name
        req.xml = SDF.format(name=name, mass=core.MASS, friction=joint['rem'],
                             color='0.8 0.2 0.2 1' if joint['seized'] else '0.2 0.7 0.3 1')
        if self.call(self.spawn, req) is None:
            raise RuntimeError('spawn failed')
        self.x = 0.0
        self.have_state = False

        def on_js(m):
            if m.position:
                self.x = float(m.position[0])
                self.have_state = True

        sub = self.create_subscription(JointState, '/%s/joint_states' % name, on_js, 10)
        pub = self.create_publisher(Wrench, '/%s/force' % name, 10)
        t_end = self.now() + 5.0
        while not self.have_state and self.now() < t_end:
            rclpy.spin_once(self, timeout_sec=0.05)
        ctl = core.RampController(limit)
        Fa = 0.0
        peak = 0.0
        aborted = False
        removed = False
        t_last = self.now()
        t_start = t_last
        steps = 0
        while steps < 160:
            rclpy.spin_once(self, timeout_sec=0.01)
            t = self.now()
            if t - t_last < core.DT:
                continue
            t_last = t
            steps += 1
            meas = Fa + rng.normal(0, core.NOISE)
            Fc, aborted = ctl.act(meas, self.x)
            if aborted:
                Fc = 0.0
            Fa += 0.5 * (Fc - Fa)
            peak = max(peak, Fa)
            w = Wrench()
            w.force.x = float(Fa)
            pub.publish(w)
            if aborted:
                break
            if self.x >= core.TRAVEL:
                removed = True
                break
            if peak > limit or peak > core.DAMAGE_FACTOR * joint['tight']:
                break
        pub.publish(Wrench())
        res = core.classify(peak, limit, joint, removed, aborted, steps >= 160 and not removed)
        res.update(trial=k, mode=self.mode, rem_N=round(joint['rem'], 2), tight_N=round(joint['tight'], 2),
                   asm_N=round(joint['asm'], 2), time_s=round(self.now() - t_start, 2), x_mm=round(self.x * 1000, 2))
        self.destroy_subscription(sub)
        self.destroy_publisher(pub)
        d = DeleteEntity.Request()
        d.name = name
        self.call(self.delete, d)
        return res

    def run(self):
        while not (self.spawn.wait_for_service(timeout_sec=2.0) and self.delete.wait_for_service(timeout_sec=2.0)):
            self.get_logger().info('waiting for Gazebo services')
        rows = []
        for k in range(self.trials):
            r = self.run_trial(k)
            rows.append(r)
            self.get_logger().info(str(r))
        new = not os.path.exists(self.out_csv)
        with open(self.out_csv, 'a', newline='') as f:
            w = csv.DictWriter(f, fieldnames=list(rows[0].keys()))
            if new:
                w.writeheader()
            w.writerows(rows)
        H = [r for r in rows if not r['seized']]
        S = [r for r in rows if r['seized']]
        pc = lambda L, key: 100.0 * np.mean([r[key] for r in L]) if L else float('nan')
        self.get_logger().info('SUMMARY %s | healthy n=%d removed %.1f%% over-limit %.1f%% damaged %.1f%% | seized n=%d damaged %.1f%% aborted %.1f%% removed %.1f%%' % (
            self.mode, len(H), pc(H, 'success'), pc(H, 'violate'), pc(H, 'damage'),
            len(S), pc(S, 'damage'), pc(S, 'abort'), pc(S, 'success')))


def main():
    rclpy.init()
    node = Puller()
    try:
        node.run()
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
