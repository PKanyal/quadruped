from glob import glob

from setuptools import find_packages, setup

package_name = 'QuadPkg'

setup(
    name=package_name,
    version='0.3.0',
    packages=find_packages(exclude=['test', 'legacy', 'tools', 'isaac']),
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        # robot models (CAD with knee linkage + generated sim copy) + meshes  ->  share/QuadPkg/urdf/
        ('share/' + package_name + '/urdf', glob('urdf/*.urdf')),
        ('share/' + package_name + '/urdf/meshes/visual', glob('urdf/meshes/visual/*')),
        ('share/' + package_name + '/urdf/meshes/collision', glob('urdf/meshes/collision/*')),
        # start-up recipes and parameter files
        ('share/' + package_name + '/launch', glob('launch/*.launch.py')),
        ('share/' + package_name + '/config', glob('config/*.yaml')),
        # documentation (handy on the Jetson: ~/quadruped_ws/install/QuadPkg/share/QuadPkg/docs)
        ('share/' + package_name + '/docs', glob('docs/*.md') + glob('docs/*.pdf') + glob('docs/*.svg')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='nikunj',
    maintainer_email='183414930+iota-nik@users.noreply.github.com',
    description='8-servo linkage-knee quadruped: trot controller for Isaac Sim and the real robot '
                '(Jetson + ESP32 PWM, open-loop hobby servos)',
    license='Apache-2.0',
    tests_require=['pytest'],
    entry_points={
        'console_scripts': [
            # ---- run the robot ----
            'controller = QuadPkg.gait.gait:main',            # gait brain (sim AND real)
            'mujoco_sim = QuadPkg.sim.mujoco_sim:main',       # MuJoCo stand-in for bridge + servos
            'gait = QuadPkg.gait.gait:main',                  # old name, same node
            'teleop = QuadPkg.teleop.keyboard_teleop:main',   # keyboard driving
            'joy_teleop = QuadPkg.teleop.joy_teleop:main',    # Xbox gamepad driving (needs joy_node)
            'hardware_bridge = QuadPkg.hardware.bridge:main',  # Jetson -> ESP32 -> 8 PWM servos
            # ---- setup ----
            'servo_tool = QuadPkg.hardware.servo_tool:main',  # ping|center|travel|calib|jog|ref|start|pulse|limp
            'export_urdf = QuadPkg.description.export_urdf:main',    # sim URDF + payload for Isaac
            'make_sim_urdf = QuadPkg.description.sim_urdf:main',     # CAD URDF -> urdf/quadruped_sim.urdf
            # ---- debugging ----
            'diagnose = QuadPkg.debug.diagnose:main',          # publishers, clock, tracking error
            'servo_monitor = QuadPkg.debug.servo_monitor:main',  # live table: wanted -> servo angle -> pulse
            'check_robot = QuadPkg.debug.check_robot:main',    # mass / COM / servo torque / gait range (no ROS)
        ],
    },
)
