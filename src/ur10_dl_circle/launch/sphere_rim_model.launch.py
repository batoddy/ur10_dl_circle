"""Spawns the rim of the sphere_trajectory circle in Gazebo as a visual-only model.

The model has no collision and no inertial, so nothing in the simulation can touch it. The ring
is built from many short thin cylinders (SDF has no torus primitive) in one static model, placed
exactly where the tip of the L travels. The sphere itself can be added as a translucent visual.

An existing model with the same name is removed first, so running it again with other values
replaces the old rim. ur10_gazebo_moveit.launch.py includes this file, so the rim is there as soon
as the simulation is up. The spawn waits for the Gazebo world, so the order of starting does not
matter.
"""
import math

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, ExecuteProcess, OpaqueFunction, RegisterEventHandler
from launch.event_handlers import OnProcessExit
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

RIM_COLOR = "0.1 1.0 0.3 1"
SPHERE_COLOR = "0.2 0.6 1.0 1"


def _material(color, emissive=True):
    return (
        f"<material><ambient>{color}</ambient><diffuse>{color}</diffuse>"
        + (f"<emissive>{color}</emissive>" if emissive else "")
        + "</material>"
    )


def rim_sdf(name, center, radius, tilt_deg, segments=96, tube_radius=0.004, show_sphere=False):
    """SDF text of a static, visual-only model: a ring of the given radius around `center`.

    The ring lies in the plane through the centre that is tilted by `tilt_deg` about the world X
    axis (0 is horizontal), the same plane the sphere_trajectory node uses. In the model frame the
    ring is in the XY plane, so the model has to be spawned at the sphere centre with roll = tilt
    (see rim_pose). The pose is not in the SDF because ros_gz_sim create overrides it.
    """
    step = 2.0 * math.pi / segments
    chord = 2.0 * radius * math.sin(step / 2.0)
    mid_radius = radius * math.cos(step / 2.0)  # the chord's midpoint is slightly inside the circle
    visuals = []
    for i in range(segments):
        phi = (i + 0.5) * step  # angle of the segment's midpoint
        x, y = mid_radius * math.cos(phi), mid_radius * math.sin(phi)
        # a cylinder lies along z, pitch 90 deg turns it along x, yaw then aligns it with the tangent
        pose = f"{x:.6f} {y:.6f} 0 0 {math.pi / 2:.6f} {phi + math.pi / 2:.6f}"
        visuals.append(
            f'<visual name="rim_{i:03d}"><pose>{pose}</pose><cast_shadows>false</cast_shadows>'
            f"<geometry><cylinder><radius>{tube_radius}</radius><length>{chord * 1.02:.6f}</length>"
            f"</cylinder></geometry>{_material(RIM_COLOR)}</visual>"
        )
    if show_sphere:
        visuals.append(
            '<visual name="sphere"><cast_shadows>false</cast_shadows><transparency>0.85</transparency>'
            f"<geometry><sphere><radius>{radius}</radius></sphere></geometry>"
            f"{_material(SPHERE_COLOR, emissive=False)}</visual>"
        )
    return (
        '<?xml version="1.0"?><sdf version="1.9">'
        f'<model name="{name}"><static>true</static>'
        f'<link name="rim">{"".join(visuals)}</link></model></sdf>'
    )


def rim_pose(center, tilt_deg):
    """(x, y, z, roll) the rim model is spawned at, in the world frame."""
    return (*center, math.radians(tilt_deg))


def _launch_setup(context):
    value = lambda n: LaunchConfiguration(n).perform(context)
    name = value("model_name")
    world = value("world_name")
    center = (float(value("center_x")), float(value("center_y")), float(value("center_z")))
    tilt_deg = float(value("tilt_deg"))
    sdf = rim_sdf(
        name,
        center,
        float(value("radius")),
        tilt_deg,
        segments=int(value("rim_segments")),
        tube_radius=float(value("rim_tube_radius")),
        show_sphere=value("show_sphere").lower() in ("true", "1"),
    )
    # Remove a model left by an earlier run (does nothing if there is none), then spawn the new one.
    replace = value("replace_existing").lower() in ("true", "1")
    remove = ExecuteProcess(
        cmd=[
            "gz", "service", "-s", f"/world/{world}/remove",
            "--reqtype", "gz.msgs.Entity", "--reptype", "gz.msgs.Boolean",
            "--timeout", "2000", "--req", f'name: "{name}" type: MODEL',
        ],
        output="log",
    )
    create = Node(
        package="ros_gz_sim",
        executable="create",
        output="screen",
        # -allow_renaming=false, not "-allow_renaming false": it is a gflags boolean, and the
        # separate "false" would be ignored, leaving renaming on (a repeated request then spawns
        # sphere_rim_0 next to sphere_rim).
        arguments=[
            "-world", world, "-string", sdf, "-name", name, "-allow_renaming=false",
            *[arg for flag, v in zip(["-x", "-y", "-z", "-R"], rim_pose(center, tilt_deg)) for arg in (flag, f"{v:.6f}")],
        ],
    )
    if not replace:
        return [create]
    return [remove, RegisterEventHandler(OnProcessExit(target_action=remove, on_exit=[create]))]


def generate_launch_description():
    arguments = [
        ("center_x", "0.6", "Sphere centre x in the world frame (m)."),
        ("center_y", "0.0", "Sphere centre y in the world frame (m)."),
        ("center_z", "0.5", "Sphere centre z in the world frame (m)."),
        ("radius", "0.25", "Sphere radius (m)."),
        ("tilt_deg", "45.0", "Tilt of the circle plane about world X, 0 is horizontal (deg)."),
        ("world_name", "empty", "Name of the running Gazebo world."),
        ("model_name", "sphere_rim", "Name of the spawned model."),
        ("rim_segments", "96", "Cylinder segments the ring is built from."),
        ("rim_tube_radius", "0.004", "Radius of the ring's tube (m)."),
        ("show_sphere", "false", "Also show the sphere as a translucent visual."),
        ("replace_existing", "true", "Remove a model of the same name first (not needed right after the simulation starts)."),
    ]
    return LaunchDescription(
        [DeclareLaunchArgument(n, default_value=d, description=desc) for n, d, desc in arguments]
        + [OpaqueFunction(function=_launch_setup)]
    )
