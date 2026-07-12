from setuptools import setup
import os
from glob import glob

package_name = 'yahboomcar_nav'

param_files = [
    'dwa_nav_params.yaml',
    'dwa_nav_params_fast.yaml',
    'dwa_nav_params_candidate.yaml',
    'teb_nav_params.yaml',
    'rtabmap_nav_params.yaml',
    'slam_gmapping.yaml',
    'lds_2d.lua',
]

setup(
    name=package_name,
    version='0.0.0',
    packages=[package_name],
    data_files=[
        ('share/ament_index/resource_index/packages',
            ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        (os.path.join('share',package_name,'launch'),glob(os.path.join('launch','*launch.py'))),
        (os.path.join('share',package_name,'rviz'),glob(os.path.join('rviz','*.rviz*'))),
        (os.path.join('share', package_name, 'params'),
            [os.path.join('params', name) for name in param_files]),
        (os.path.join('share', package_name, 'maps'), glob(os.path.join('maps', '*.*'))),
        (os.path.join('share', package_name, 'docs'), glob(os.path.join('docs', '*.md'))),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='root',
    maintainer_email='1461190907@qq.com',
    description='TODO: Package description',
    license='TODO: License declaration',
    tests_require=['pytest'],
    entry_points={
        'console_scripts': [
            'accept_dwa_candidate = yahboomcar_nav.accept_dwa_candidate:main',
            'analyze_nav_metrics = yahboomcar_nav.analyze_nav_metrics:main',
            'nav_test_monitor = yahboomcar_nav.nav_test_monitor:main',
            'promote_dwa_candidate = yahboomcar_nav.promote_dwa_candidate:main',
            'scan_filter = yahboomcar_nav.scan_filter:main',
            'summarize_nav_metrics = yahboomcar_nav.summarize_nav_metrics:main',
            'tune_dwa_profile = yahboomcar_nav.tune_dwa_profile:main',
            'validate_nav_profiles = yahboomcar_nav.validate_nav_profiles:main',
        ],
    },
)
