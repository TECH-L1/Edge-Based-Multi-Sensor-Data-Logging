import os
from glob import glob
from setuptools import find_packages, setup

# ── setuptools 79+ compatibility shim ───────────────────────────────────────
# colcon calls `python setup.py develop --editable/--uninstall` which was
# removed in setuptools 79. Add these back as no-ops so colcon build works.
try:
    from setuptools.command.develop import develop as _Develop
    _opts = [o[0].rstrip('=') for o in _Develop.user_options]
    _compat_opts = [
        ('editable',          None, 'compat'),
        ('uninstall',         None, 'compat'),
        ('no-deps',           None, 'compat'),
        ('build-directory=',  None, 'compat'),
    ]
    _extra = [(k, s, d) for k, s, d in _compat_opts if k.rstrip('=') not in _opts]
    if _extra:
        _Develop.user_options = list(_Develop.user_options) + _extra
        _orig_init = _Develop.initialize_options

        def _init(self):
            _orig_init(self)
            self.editable = self.uninstall = self.no_deps = False
            self.build_directory = None
        _Develop.initialize_options = _init
except Exception:
    pass
# ────────────────────────────────────────────────────────────────────────────

package_name = 'multi_sensor_logging'

setup(
    name=package_name,
    version='0.1.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages',
            ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        (os.path.join('share', package_name, 'launch'),
            glob('launch/*.py')),
        (os.path.join('share', package_name, 'config'),
            glob('config/*.yaml')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='asecorin',
    maintainer_email='asecorin@local',
    description='Multi-sensor logging: IMU + GPS + Camera for Jetson Orin',
    license='MIT',
    entry_points={
        'console_scripts': [
            'imu_node     = multi_sensor_logging.imu_node:main',
            'gps_node     = multi_sensor_logging.gps_node:main',
            'camera_node  = multi_sensor_logging.camera_node:main',
            'monitor_node = multi_sensor_logging.monitor_node:main',
            'scout_node   = multi_sensor_logging.scout_node:main',
        ],
    },
)
