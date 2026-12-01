#!/usr/bin/env python3
"""Generate 50-drone X500+LED models and twilight Gazebo world (and sync to DroneHITL)."""

from pathlib import Path
import shutil

ROOT = Path(__file__).resolve().parent.parent
MODELS_DIR = ROOT / "simulation" / "models"
WORLDS_DIR = ROOT / "simulation" / "worlds"
HITL_MODELS_DIR = ROOT / "DroneHITL" / "simulation" / "models"
HITL_WORLDS_DIR = ROOT / "DroneHITL" / "simulation" / "worlds"


def model_config_xml(name: str, desc: str) -> str:
    return f"""<?xml version="1.0"?>
<model>
  <name>{name}</name>
  <version>1.0</version>
  <sdf version="1.9">model.sdf</sdf>
  <author><name>Drone-PID- Swarm 50</name></author>
  <description>{desc}</description>
</model>
"""


def swarm_led_model_sdf(model_name: str, rgb: tuple[float, float, float]) -> str:
    r, g, b = rgb
    return f"""<?xml version="1.0" encoding="UTF-8"?>
<sdf version="1.9">
  <model name="{model_name}">
    <pose>0 0 0.24 0 0 0</pose>
    <static>false</static>
    <self_collide>false</self_collide>
    <link name="base_link">
      <gravity>false</gravity>
      <kinematic>true</kinematic>
      <inertial>
        <mass>2.064</mass>
        <inertia>
          <ixx>0.02167</ixx><ixy>0</ixy><ixz>0</ixz>
          <iyy>0.02167</iyy><iyz>0</iyz><izz>0.040</izz>
        </inertia>
      </inertial>

      <!-- Khung X500 nguyên bản (GPU instancing dùng chung mesh toàn đàn) -->
      <visual name="base_link_visual">
        <pose>0 0 0.025 0 0 3.141592654</pose>
        <cast_shadows>false</cast_shadows>
        <geometry><mesh><scale>1 1 1</scale><uri>model://x500_base/meshes/NXP-HGD-CF.dae</uri></mesh></geometry>
      </visual>
      <visual name="motor_base_0">
        <pose>0.174 0.174 0.032 0 0 -0.45</pose>
        <cast_shadows>false</cast_shadows>
        <geometry><mesh><scale>1 1 1</scale><uri>model://x500_base/meshes/5010Base.dae</uri></mesh></geometry>
      </visual>
      <visual name="motor_base_1">
        <pose>-0.174 0.174 0.032 0 0 -0.45</pose>
        <cast_shadows>false</cast_shadows>
        <geometry><mesh><scale>1 1 1</scale><uri>model://x500_base/meshes/5010Base.dae</uri></mesh></geometry>
      </visual>
      <visual name="motor_base_2">
        <pose>0.174 -0.174 0.032 0 0 -0.45</pose>
        <cast_shadows>false</cast_shadows>
        <geometry><mesh><scale>1 1 1</scale><uri>model://x500_base/meshes/5010Base.dae</uri></mesh></geometry>
      </visual>
      <visual name="motor_base_3">
        <pose>-0.174 -0.174 0.032 0 0 -0.45</pose>
        <cast_shadows>false</cast_shadows>
        <geometry><mesh><scale>1 1 1</scale><uri>model://x500_base/meshes/5010Base.dae</uri></mesh></geometry>
      </visual>
      <visual name="rotor_0_prop">
        <pose>0.152 -0.3203846 0.044 0 0 0</pose>
        <cast_shadows>false</cast_shadows>
        <geometry><mesh><scale>0.8461538 0.8461538 0.8461538</scale><uri>model://x500_base/meshes/1345_prop_ccw.stl</uri></mesh></geometry>
        <material><ambient>0.18 0.18 0.20 1</ambient><diffuse>0.25 0.25 0.28 1</diffuse></material>
      </visual>
      <visual name="rotor_1_prop">
        <pose>-0.196 0.0276154 0.044 0 0 0</pose>
        <cast_shadows>false</cast_shadows>
        <geometry><mesh><scale>0.8461538 0.8461538 0.8461538</scale><uri>model://x500_base/meshes/1345_prop_ccw.stl</uri></mesh></geometry>
        <material><ambient>0.18 0.18 0.20 1</ambient><diffuse>0.25 0.25 0.28 1</diffuse></material>
      </visual>
      <visual name="rotor_2_prop">
        <pose>0.152 0.0276154 0.044 0 0 0</pose>
        <cast_shadows>false</cast_shadows>
        <geometry><mesh><scale>0.8461538 0.8461538 0.8461538</scale><uri>model://x500_base/meshes/1345_prop_cw.stl</uri></mesh></geometry>
        <material><ambient>0.18 0.18 0.20 1</ambient><diffuse>0.25 0.25 0.28 1</diffuse></material>
      </visual>
      <visual name="rotor_3_prop">
        <pose>-0.196 -0.3203846 0.044 0 0 0</pose>
        <cast_shadows>false</cast_shadows>
        <geometry><mesh><scale>0.8461538 0.8461538 0.8461538</scale><uri>model://x500_base/meshes/1345_prop_cw.stl</uri></mesh></geometry>
        <material><ambient>0.18 0.18 0.20 1</ambient><diffuse>0.25 0.25 0.28 1</diffuse></material>
      </visual>

      <!-- Đèn LED Light-Show phát sáng rực rỡ trên nền trời chạng vạng -->
      <visual name="led_beacon_top">
        <pose>0 0 0.095 0 0 0</pose>
        <cast_shadows>false</cast_shadows>
        <geometry><sphere><radius>0.13</radius></sphere></geometry>
        <material>
          <ambient>{r:.2f} {g:.2f} {b:.2f} 1</ambient>
          <diffuse>{r:.2f} {g:.2f} {b:.2f} 1</diffuse>
          <emissive>{r:.2f} {g:.2f} {b:.2f} 1</emissive>
        </material>
      </visual>
      <visual name="led_beacon_bottom">
        <pose>0 0 -0.045 0 0 0</pose>
        <cast_shadows>false</cast_shadows>
        <geometry><sphere><radius>0.09</radius></sphere></geometry>
        <material>
          <ambient>{r:.2f} {g:.2f} {b:.2f} 1</ambient>
          <diffuse>{r:.2f} {g:.2f} {b:.2f} 1</diffuse>
          <emissive>{r:.2f} {g:.2f} {b:.2f} 1</emissive>
        </material>
      </visual>
    </link>
  </model>
</sdf>
"""


def leader_led_model_sdf() -> str:
    return """<?xml version="1.0" encoding="UTF-8"?>
<sdf version="1.9">
  <model name="x500_leader_led">
    <include merge="true">
      <uri>model://x500_base</uri>
    </include>
    <link name="led_beacon_link">
      <pose>0 0 0.095 0 0 0</pose>
      <inertial>
        <mass>0.0001</mass>
        <inertia><ixx>1e-7</ixx><iyy>1e-7</iyy><izz>1e-7</izz></inertia>
      </inertial>
      <visual name="leader_led_orb">
        <cast_shadows>false</cast_shadows>
        <geometry><sphere><radius>0.13</radius></sphere></geometry>
        <material>
          <ambient>1.0 0.35 0.08 1</ambient>
          <diffuse>1.0 0.35 0.08 1</diffuse>
          <emissive>1.0 0.40 0.08 1</emissive>
        </material>
      </visual>
    </link>
    <joint name="led_beacon_joint" type="fixed">
      <parent>base_link</parent>
      <child>led_beacon_link</child>
    </joint>
    <plugin filename="gz-sim-multicopter-motor-model-system" name="gz::sim::systems::MulticopterMotorModel">
      <jointName>rotor_0_joint</jointName><linkName>rotor_0</linkName><turningDirection>ccw</turningDirection>
      <timeConstantUp>0.0125</timeConstantUp><timeConstantDown>0.025</timeConstantDown>
      <maxRotVelocity>1000.0</maxRotVelocity><motorConstant>8.54858e-06</motorConstant><momentConstant>0.016</momentConstant>
      <commandSubTopic>command/motor_speed</commandSubTopic><motorNumber>0</motorNumber>
      <rotorDragCoefficient>8.06428e-05</rotorDragCoefficient><rollingMomentCoefficient>1e-06</rollingMomentCoefficient>
      <rotorVelocitySlowdownSim>40</rotorVelocitySlowdownSim><motorType>velocity</motorType>
    </plugin>
    <plugin filename="gz-sim-multicopter-motor-model-system" name="gz::sim::systems::MulticopterMotorModel">
      <jointName>rotor_1_joint</jointName><linkName>rotor_1</linkName><turningDirection>ccw</turningDirection>
      <timeConstantUp>0.0125</timeConstantUp><timeConstantDown>0.025</timeConstantDown>
      <maxRotVelocity>1000.0</maxRotVelocity><motorConstant>8.54858e-06</motorConstant><momentConstant>0.016</momentConstant>
      <commandSubTopic>command/motor_speed</commandSubTopic><motorNumber>1</motorNumber>
      <rotorDragCoefficient>8.06428e-05</rotorDragCoefficient><rollingMomentCoefficient>1e-06</rollingMomentCoefficient>
      <rotorVelocitySlowdownSim>40</rotorVelocitySlowdownSim><motorType>velocity</motorType>
    </plugin>
    <plugin filename="gz-sim-multicopter-motor-model-system" name="gz::sim::systems::MulticopterMotorModel">
      <jointName>rotor_2_joint</jointName><linkName>rotor_2</linkName><turningDirection>cw</turningDirection>
      <timeConstantUp>0.0125</timeConstantUp><timeConstantDown>0.025</timeConstantDown>
      <maxRotVelocity>1000.0</maxRotVelocity><motorConstant>8.54858e-06</motorConstant><momentConstant>0.016</momentConstant>
      <commandSubTopic>command/motor_speed</commandSubTopic><motorNumber>2</motorNumber>
      <rotorDragCoefficient>8.06428e-05</rotorDragCoefficient><rollingMomentCoefficient>1e-06</rollingMomentCoefficient>
      <rotorVelocitySlowdownSim>40</rotorVelocitySlowdownSim><motorType>velocity</motorType>
    </plugin>
    <plugin filename="gz-sim-multicopter-motor-model-system" name="gz::sim::systems::MulticopterMotorModel">
      <jointName>rotor_3_joint</jointName><linkName>rotor_3</linkName><turningDirection>cw</turningDirection>
      <timeConstantUp>0.0125</timeConstantUp><timeConstantDown>0.025</timeConstantDown>
      <maxRotVelocity>1000.0</maxRotVelocity><motorConstant>8.54858e-06</motorConstant><momentConstant>0.016</momentConstant>
      <commandSubTopic>command/motor_speed</commandSubTopic><motorNumber>3</motorNumber>
      <rotorDragCoefficient>8.06428e-05</rotorDragCoefficient><rollingMomentCoefficient>1e-06</rollingMomentCoefficient>
      <rotorVelocitySlowdownSim>40</rotorVelocitySlowdownSim><motorType>velocity</motorType>
    </plugin>
    <plugin filename="gz-sim-odometry-publisher-system" name="gz::sim::systems::OdometryPublisher">
      <dimensions>3</dimensions>
      <odom_publish_frequency>100</odom_publish_frequency>
    </plugin>
  </model>
</sdf>
"""


def swarm50_world_sdf() -> str:
    includes = []
    # Lưới xuất phát 5 x 10 = 50 Drone quanh gốc (0, 0)
    # Drone 0 (x500_1) đặt tại (0.0, -1.0, 0.12) dùng model://x500_leader_led (chạy ESP32 HITL)
    # Drone 1..11 (x500_2..12): Đỏ rực (Đầu/Sừng/Râu Rồng)
    # Drone 12..37 (x500_13..38): Vàng kim (Thân Rồng / Kim cương / Ngôi sao)
    # Drone 38..49 (x500_39..50): Xanh ngọc Cyan (Vây/Đuôi Rồng / Tầng dưới)
    idx_slots = []
    for row in range(5):
        for col in range(10):
            x = (row - 2) * 2.0
            y = (col - 4.5) * 2.0
            idx_slots.append((x, y))
    # Đổi vị trí slot giữa (row=2, col=4 -> x=0, y=-1) lên đầu danh sách cho x500_1
    center_i = 2 * 10 + 4
    idx_slots[0], idx_slots[center_i] = idx_slots[center_i], idx_slots[0]

    for k, (x, y) in enumerate(idx_slots):
        if k == 0:
            uri = "model://x500_leader_led"
        elif k <= 11:
            uri = "model://x500_swarm_red"
        elif k <= 37:
            uri = "model://x500_swarm_gold"
        else:
            uri = "model://x500_swarm_cyan"
        includes.append(
            f"""    <include>
      <name>x500_{k + 1}</name>
      <uri>{uri}</uri>
      <pose>{x:.2f} {y:.2f} 0.12 0 0 0</pose>
    </include>"""
        )

    drones_xml = "\n".join(includes)
    return f"""<?xml version="1.0" encoding="UTF-8"?>
<sdf version="1.9">
  <world name="default">
    <physics type="ode">
      <max_step_size>0.004</max_step_size>
      <real_time_factor>1.0</real_time_factor>
      <real_time_update_rate>250</real_time_update_rate>
      <ode>
        <solver><type>quick</type><iters>25</iters><sor>1.3</sor></solver>
        <constraints><cfm>0.00001</cfm><erp>0.2</erp><contact_max_correcting_vel>100.0</contact_max_correcting_vel><contact_surface_layer>0.001</contact_surface_layer></constraints>
      </ode>
    </physics>
    <gravity>0 0 -9.8</gravity>
    <magnetic_field>6e-06 2.3e-05 -4.2e-05</magnetic_field>
    <atmosphere type="adiabatic"/>

    <plugin filename="gz-sim-physics-system" name="gz::sim::systems::Physics"/>
    <plugin filename="gz-sim-scene-broadcaster-system" name="gz::sim::systems::SceneBroadcaster">
      <state_hertz>30</state_hertz>
    </plugin>
    <plugin filename="gz-sim-user-commands-system" name="gz::sim::systems::UserCommands"/>
    <plugin filename="gz-sim-imu-system" name="gz::sim::systems::Imu"/>
    <plugin filename="gz-sim-navsat-system" name="gz::sim::systems::NavSat"/>
    <plugin filename="gz-sim-air-pressure-system" name="gz::sim::systems::AirPressure"/>
    <plugin filename="gz-sim-magnetometer-system" name="gz::sim::systems::Magnetometer"/>

    <wind><linear_velocity>1.2 0.4 0</linear_velocity></wind>
    <plugin filename="gz-sim-wind-effects-system" name="gz::sim::systems::WindEffects">
      <force_approximation_scaling_factor>0.004</force_approximation_scaling_factor>
      <horizontal>
        <magnitude><time_for_rise>4.0</time_for_rise><sin><amplitude_percent>0.25</amplitude_percent><period>6.0</period></sin></magnitude>
        <direction><time_for_rise>8.0</time_for_rise><sin><amplitude>0.25</amplitude><period>10.0</period></sin></direction>
      </horizontal>
    </plugin>

    <!-- Camera góc rộng nhìn trọn cả Show 50 Drone -->
    <gui fullscreen="0">
      <camera name="user_camera">
        <pose>-28.0 0.0 16.0 0 0.30 0</pose>
        <clip><near>0.2</near><far>800.0</far></clip>
      </camera>
    </gui>

    <!-- Bầu trời chạng vạng tối dịu để 50 đèn LED nổi bật rực rỡ -->
    <scene>
      <grid>false</grid>
      <ambient>0.24 0.26 0.34 1</ambient>
      <background>0.05 0.07 0.15 1</background>
      <shadows>false</shadows>
    </scene>

    <light name="twilight_sun" type="directional">
      <pose>0 0 400 0 0 0</pose>
      <cast_shadows>false</cast_shadows>
      <intensity>0.48</intensity>
      <direction>0.4 0.3 -0.8</direction>
      <diffuse>0.92 0.72 0.56 1</diffuse>
      <specular>0.2 0.2 0.25 1</specular>
    </light>

    <!-- Mặt đất & đường băng tối dịu -->
    <model name="ground_plane">
      <static>true</static>
      <link name="link">
        <collision name="collision">
          <geometry><plane><normal>0 0 1</normal><size>600 600</size></plane></geometry>
          <surface><friction><ode/></friction></surface>
        </collision>
        <visual name="visual">
          <geometry><plane><normal>0 0 1</normal><size>600 600</size></plane></geometry>
          <material>
            <ambient>0.09 0.14 0.09 1</ambient>
            <diffuse>0.12 0.18 0.12 1</diffuse>
            <specular>0.02 0.02 0.02 1</specular>
          </material>
        </visual>
      </link>
      <pose>0 0 0 0 0 0</pose>
    </model>

    <!-- Đường nhựa -->
    <model name="asphalt_road">
      <static>true</static>
      <link name="link">
        <visual name="main_road">
          <pose>20.0 0 0.015 0 0 0</pose>
          <geometry><box><size>8.0 200.0 0.03</size></box></geometry>
          <material><ambient>0.10 0.10 0.12 1</ambient><diffuse>0.14 0.14 0.16 1</diffuse></material>
        </visual>
        <visual name="road_stripes">
          <pose>20.0 0 0.033 0 0 0</pose>
          <geometry><box><size>0.2 190.0 0.005</size></box></geometry>
          <material><ambient>0.85 0.70 0.1 1</ambient><diffuse>0.85 0.70 0.1 1</diffuse></material>
        </visual>
      </link>
    </model>

    <!-- Bãi đáp ISILAB trung tâm -->
    <include>
      <name>isilab_central_launchpad</name>
      <uri>model://isilab_launchpad</uri>
      <pose>0 0 0 0 0 0</pose>
    </include>
    <include>
      <name>isilab_main_billboard</name>
      <uri>model://isilab_billboard</uri>
      <pose>16.0 -12.0 0 0 0 -0.45</pose>
    </include>

    <spherical_coordinates>
      <surface_model>EARTH_WGS84</surface_model>
      <world_frame_orientation>ENU</world_frame_orientation>
      <latitude_deg>47.397971057728974</latitude_deg>
      <longitude_deg>8.546163739800146</longitude_deg>
      <elevation>0</elevation>
    </spherical_coordinates>

    <!-- 50 DRONE X500 + LED LIGHT SHOW -->
{drones_xml}
  </world>
</sdf>
"""


def write_model(base_dir: Path, name: str, desc: str, sdf_text: str) -> None:
    mdir = base_dir / name
    mdir.mkdir(parents=True, exist_ok=True)
    (mdir / "model.config").write_text(model_config_xml(name, desc), encoding="utf-8")
    (mdir / "model.sdf").write_text(sdf_text, encoding="utf-8")


def main() -> None:
    specs = [
        ("x500_swarm_red", (1.0, 0.18, 0.05), "X500 swarm kinematic drone with glowing red-orange LED"),
        ("x500_swarm_gold", (1.0, 0.80, 0.10), "X500 swarm kinematic drone with glowing gold LED"),
        ("x500_swarm_cyan", (0.08, 0.90, 1.00), "X500 swarm kinematic drone with glowing cyan LED"),
    ]
    for target_models in (MODELS_DIR, HITL_MODELS_DIR):
        for mname, rgb, desc in specs:
            write_model(target_models, mname, desc, swarm_led_model_sdf(mname, rgb))
        write_model(
            target_models,
            "x500_leader_led",
            "Full X500 physics + HITL leader drone with glowing LED orb",
            leader_led_model_sdf(),
        )

    world_text = swarm50_world_sdf()
    WORLDS_DIR.mkdir(parents=True, exist_ok=True)
    HITL_WORLDS_DIR.mkdir(parents=True, exist_ok=True)
    (WORLDS_DIR / "drone_swarm50_world.sdf").write_text(world_text, encoding="utf-8")
    (HITL_WORLDS_DIR / "drone_swarm50_world.sdf").write_text(world_text, encoding="utf-8")
    print("Generated 4 X500+LED models and drone_swarm50_world.sdf (synced to DroneHITL).")


if __name__ == "__main__":
    main()
