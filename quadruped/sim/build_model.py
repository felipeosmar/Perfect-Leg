"""Gera os MJCF (plano e obstáculos) e o URDF a partir de config.py."""
import os
from .config import (L1, L2, LEG_MASS, BODY_LENGTH, BODY_WIDTH, BODY_HEIGHT,
                     BODY_MASS, HIP_X, HIP_Y, HIP_LATERAL_OFFSET,
                     TORQUE_STALL, LEGS)

HERE = os.path.dirname(os.path.abspath(__file__))

# repartição da massa da perna (154 g): housing roll / coxa / canela
M_ROLL, M_THIGH, M_SHIN = 0.040, 0.060, LEG_MASS - 0.100


def _leg_xml(name, side, hip_x):
    s = side
    return f"""
    <body name="{name}_roll" pos="{hip_x} {s*HIP_Y} 0">
      <joint name="{name}_roll" type="hinge" axis="1 0 0" range="-0.9 0.9" damping="0.02" armature="0.0002"/>
      <geom name="{name}_roll_geom" type="cylinder" size="0.016 0.014" pos="0 {s*0.008} 0"
            euler="90 0 0" mass="{M_ROLL}" rgba="0.25 0.25 0.3 1"/>
      <body name="{name}_thigh" pos="0 {s*HIP_LATERAL_OFFSET} 0">
        <joint name="{name}_pitch" type="hinge" axis="0 1 0" range="-1.9 1.9" damping="0.02" armature="0.0002"/>
        <geom name="{name}_thigh_geom" type="capsule" fromto="0 0 0 0 0 {-L1}" size="0.013"
              mass="{M_THIGH}" rgba="0.85 0.75 0.55 1"/>
        <body name="{name}_shin" pos="0 0 {-L1}">
          <joint name="{name}_knee" type="hinge" axis="0 1 0" range="-0.2 2.2" damping="0.02" armature="0.0002"/>
          <geom name="{name}_shin_geom" type="capsule" fromto="0 0 0 0 0 {-L2}" size="0.008"
                mass="{M_SHIN}" rgba="0.7 0.6 0.45 1"/>
          <geom name="{name}_foot" type="sphere" size="0.012" pos="0 0 {-L2}"
                mass="0.001" friction="1.4 0.05 0.01" rgba="0.1 0.1 0.1 1"/>
          <site name="{name}_foot_site" pos="0 0 {-L2}"/>
        </body>
      </body>
    </body>"""


def mjcf(obstacles=False):
    legs = "".join(_leg_xml(n, s, x) for n, s, x in LEGS)
    actuators = "".join(
        f'<motor name="{n}_{j}" joint="{n}_{j}" gear="1" '
        f'forcerange="{-TORQUE_STALL:.4f} {TORQUE_STALL:.4f}"/>'
        for n, _, _ in LEGS for j in ("roll", "pitch", "knee"))
    sensors = "".join(
        f'<jointpos name="{n}_{j}_pos" joint="{n}_{j}"/>'
        f'<jointvel name="{n}_{j}_vel" joint="{n}_{j}"/>'
        for n, _, _ in LEGS for j in ("roll", "pitch", "knee"))
    obs = ""
    if obstacles:
        obs = """
    <geom name="bump1" type="box" size="0.06 0.35 0.006" pos="0.55 0 0.006" rgba="0.5 0.3 0.2 1"/>
    <geom name="bump2" type="box" size="0.06 0.35 0.010" pos="1.05 0 0.010" rgba="0.5 0.3 0.2 1"/>
    <geom name="step" type="box" size="0.15 0.35 0.015" pos="1.65 0 0.015" rgba="0.4 0.35 0.3 1"/>"""
    return f"""<mujoco model="perfect_leg_quadruped{'_obstacles' if obstacles else ''}">
  <compiler angle="radian"/>
  <option timestep="0.002" gravity="0 0 -9.81" integrator="implicitfast"/>
  <default>
    <geom contype="1" conaffinity="1" friction="1.2 0.05 0.01" solref="0.01 1"/>
    <joint limited="true"/>
  </default>
  <worldbody>
    <light pos="0.5 0 1.5" dir="-0.3 0 -1"/>
    <geom name="floor" type="plane" size="5 5 0.1" rgba="0.75 0.78 0.8 1"/>{obs}
    <body name="body" pos="0 0 0.185">
      <freejoint name="root"/>
      <geom name="chassis" type="box" size="{BODY_LENGTH/2} {BODY_WIDTH/2} {BODY_HEIGHT/2}"
            mass="{BODY_MASS}" rgba="0.2 0.35 0.55 1"/>
      <site name="imu" pos="0 0 0.01"/>{legs}
    </body>
  </worldbody>
  <actuator>{actuators}</actuator>
  <sensor>
    <accelerometer name="imu_acc" site="imu"/>
    <gyro name="imu_gyro" site="imu"/>
    <framequat name="body_quat" objtype="body" objname="body"/>
    {sensors}
  </sensor>
</mujoco>
"""


def urdf():
    links = [f"""  <link name="body">
    <inertial><mass value="{BODY_MASS}"/>
      <inertia ixx="0.0006" ixy="0" ixz="0" iyy="0.0012" iyz="0" izz="0.0016"/></inertial>
    <visual><geometry><box size="{BODY_LENGTH} {BODY_WIDTH} {BODY_HEIGHT}"/></geometry></visual>
    <collision><geometry><box size="{BODY_LENGTH} {BODY_WIDTH} {BODY_HEIGHT}"/></geometry></collision>
  </link>"""]
    joints = []
    for name, side, hip_x in LEGS:
        for link, mass, length, radius in [
                ("roll", M_ROLL, 0.03, 0.016), ("thigh", M_THIGH, L1, 0.013),
                ("shin", M_SHIN, L2, 0.008)]:
            i = mass * length ** 2 / 12
            links.append(f"""  <link name="{name}_{link}">
    <inertial><origin xyz="0 0 {-length/2}"/><mass value="{mass}"/>
      <inertia ixx="{i:.6f}" ixy="0" ixz="0" iyy="{i:.6f}" iyz="0" izz="{mass*radius**2/2:.6f}"/></inertial>
    <visual><origin xyz="0 0 {-length/2}"/><geometry>
      <cylinder radius="{radius}" length="{length}"/></geometry></visual>
    <collision><origin xyz="0 0 {-length/2}"/><geometry>
      <cylinder radius="{radius}" length="{length}"/></geometry></collision>
  </link>""")
        joints += [
            (f"{name}_roll", "body", f"{name}_roll", f"{hip_x} {side*HIP_Y} 0", "1 0 0", -0.9, 0.9),
            (f"{name}_pitch", f"{name}_roll", f"{name}_thigh", f"0 {side*HIP_LATERAL_OFFSET} 0", "0 1 0", -1.9, 1.9),
            (f"{name}_knee", f"{name}_thigh", f"{name}_shin", f"0 0 {-L1}", "0 1 0", -0.2, 2.2),
        ]
    jxml = "".join(f"""
  <joint name="{n}" type="revolute">
    <parent link="{p}"/><child link="{c}"/><origin xyz="{o}"/>
    <axis xyz="{a}"/><limit lower="{lo}" upper="{hi}" effort="{TORQUE_STALL:.4f}" velocity="6.0"/>
    <dynamics damping="0.02"/>
  </joint>""" for n, p, c, o, a, lo, hi in joints)
    return ('<?xml version="1.0"?>\n<robot name="perfect_leg_quadruped">\n'
            + "\n".join(links) + jxml + "\n</robot>\n")


def main():
    with open(os.path.join(HERE, "quadruped.xml"), "w") as f:
        f.write(mjcf(False))
    with open(os.path.join(HERE, "quadruped_obstacles.xml"), "w") as f:
        f.write(mjcf(True))
    os.makedirs(os.path.join(HERE, "urdf"), exist_ok=True)
    with open(os.path.join(HERE, "urdf", "perfect_leg_quadruped.urdf"), "w") as f:
        f.write(urdf())
    print("MJCF + URDF gerados em", HERE)


if __name__ == "__main__":
    main()
